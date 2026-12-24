// SPDX-License-Identifier: Apache-2.0
// Thin C++ bridge for QTI IDisplayConfig (V7 AIDL) and Gralloc IAllocator V2 / IMapper@4.0.
// Allocates and CPU-maps 2 independent RGB_888 (format=3) buffers so in-flight handles are
// never reused (mitigates Q-04), and reconnects on composer death with bounded exponential
// backoff (100 ms .. 5000 ms, fixes F7).

#include "cit_bridge.h"

#include <atomic>
#include <cstdint>
#include <mutex>

#if defined(__ANDROID__)

#define LOG_TAG "CitSensorService"

#include <aidl/android/hardware/common/NativeHandle.h>
#include <aidl/android/hardware/graphics/allocator/AllocationResult.h>
#include <aidl/android/hardware/graphics/allocator/IAllocator.h>
#include <aidl/vendor/qti/hardware/display/config/BnDisplayConfigCallback.h>
#include <aidl/vendor/qti/hardware/display/config/IDisplayConfig.h>
#include <aidl/vendor/qti/hardware/display/config/Rect.h>
#include <android/binder_ibinder.h>
#include <android/binder_manager.h>
#include <android/hardware/graphics/common/1.2/types.h>
#include <android/hardware/graphics/mapper/4.0/IMapper.h>
#include <cutils/native_handle.h>
#include <fcntl.h>
#include <hidl/HidlSupport.h>
#include <log/log.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <deque>
#include <fstream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace {

using aidl::android::hardware::common::NativeHandle;
using aidl::android::hardware::graphics::allocator::AllocationResult;
using aidl::android::hardware::graphics::allocator::IAllocator;
using aidl::vendor::qti::hardware::display::config::Attributes;
using aidl::vendor::qti::hardware::display::config::BnDisplayConfigCallback;
using aidl::vendor::qti::hardware::display::config::CameraSmoothOp;
using aidl::vendor::qti::hardware::display::config::DisplayType;
using aidl::vendor::qti::hardware::display::config::IDisplayConfig;
using aidl::vendor::qti::hardware::display::config::IDisplayConfigCallback;
using aidl::vendor::qti::hardware::display::config::Rect;
using aidl::vendor::qti::hardware::display::config::TUIEventType;
using android::hardware::hidl_handle;
using android::hardware::hidl_vec;

template <typename T>
struct MemberArg3;

template <typename C, typename R, typename A1, typename A2, typename A3>
struct MemberArg3<R (C::*)(A1, A2, A3)> {
    using type = A3;
};

using FpsMitigationArg3 =
    typename MemberArg3<decltype(&IDisplayConfigCallback::notifyFpsMitigation)>::type;
using android::hardware::graphics::common::V1_2::BufferUsage;
using android::hardware::graphics::common::V1_2::PixelFormat;
using android::hardware::graphics::mapper::V4_0::Error;
using android::hardware::graphics::mapper::V4_0::IMapper;
using ndk::ScopedAStatus;

constexpr size_t kCwbSlotCount = 2;
constexpr uint32_t kDefaultPanelWidth = 1280;
constexpr uint32_t kDefaultPanelHeight = 2712;
constexpr int32_t kPrimaryQtiDisplayId = 1;  // `04` §8: mRequestDisplayId 0 -> IDisplayConfig disp 1
constexpr uint64_t kBackoffMinMs = 100;
constexpr uint64_t kBackoffMaxMs = 5000;

uint64_t boot_time_ns() {
    struct timespec ts {};
    if (clock_gettime(CLOCK_BOOTTIME, &ts) != 0) {
        clock_gettime(CLOCK_MONOTONIC, &ts);
    }
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL +
           static_cast<uint64_t>(ts.tv_nsec);
}

struct CwbBufferSlot {
    uint64_t handle_id = 0;
    const native_handle_t* raw_handle = nullptr;
    void* imported_buffer = nullptr;
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t stride_pixels = 0;
    bool allocated = false;
};

class DisplayCwbManager;

class CwbConfigCallback final : public BnDisplayConfigCallback {
  public:
    explicit CwbConfigCallback(DisplayCwbManager* owner) : owner_(owner) {}

    ScopedAStatus notifyCWBBufferDone(int32_t error, const NativeHandle& buffer) override;
    ScopedAStatus notifyQsyncChange(bool, int32_t, int32_t) override {
        return ScopedAStatus::ok();
    }
    ScopedAStatus notifyIdleStatus(bool) override { return ScopedAStatus::ok(); }
    ScopedAStatus notifyCameraSmoothInfo(CameraSmoothOp, int32_t) override {
        return ScopedAStatus::ok();
    }
    ScopedAStatus notifyResolutionChange(int32_t, const Attributes&) override {
        return ScopedAStatus::ok();
    }
    ScopedAStatus notifyFpsMitigation(int32_t, const Attributes&, FpsMitigationArg3) override {
        return ScopedAStatus::ok();
    }
    ScopedAStatus notifyTUIEventDone(int32_t, DisplayType, TUIEventType) override {
        return ScopedAStatus::ok();
    }

  private:
    DisplayCwbManager* owner_;
};

class DisplayCwbManager {
  public:
    static DisplayCwbManager& instance() {
        static DisplayCwbManager mgr;
        return mgr;
    }

    int32_t registerCallbacks(const cit_bridge_callbacks* cbs) {
        if (!cbs) return -22;
        std::lock_guard<std::mutex> lock(cb_mu_);
        callbacks_ = *cbs;
        return 0;
    }

    void invokeSensorSample(float ch0, float ch1, float ch2, float ch3, uint64_t ts_ns) {
        cit_sensor_sample_cb fn = nullptr;
        void* ud = nullptr;
        {
            std::lock_guard<std::mutex> lock(cb_mu_);
            fn = callbacks_.on_sensor_sample;
            ud = callbacks_.user_data;
        }
        if (fn) {
            fn(ch0, ch1, ch2, ch3, ts_ns, ud);
        }
    }

    int32_t init() {
        std::lock_guard<std::mutex> lock(mu_);
        if (initialized_) return 0;

        stop_reconn_.store(false);
        death_recipient_.set(AIBinder_DeathRecipient_new(&DisplayCwbManager::onBinderDied));
        callback_ = ndk::SharedRefBase::make<CwbConfigCallback>(this);

        queryPanelDimensionsLocked();
        ALOGI("DisplayCwbManager: panel dimensions %ux%u", panel_width_, panel_height_);
        if (!initGrallocAndBuffersLocked()) {
            ALOGW("Gralloc double-buffer init incomplete; CWB will remain inactive until retry");
        }
        if (!connectDisplayConfigLocked()) {
            ALOGW("IDisplayConfig/default unavailable at init; background reconnect active");
        }

        reconn_thread_ = std::thread([this]() { reconnectLoop(); });
        initialized_ = true;
        return 0;
    }

    size_t getCwbHandles(uint64_t* out, size_t cap) {
        if (!out || cap == 0) return 0;
        std::lock_guard<std::mutex> lock(mu_);
        size_t n = 0;
        for (const auto& s : slots_) {
            if (s.allocated && s.handle_id != 0 && n < cap) {
                out[n++] = s.handle_id;
            }
        }
        return n;
    }

    int32_t submitCwb(uint64_t handle_id) {
        if (!cwb_trigger_enabled_.load()) {
            return -11;  // -EAGAIN (display off / trigger disabled)
        }
        std::shared_ptr<IDisplayConfig> cfg;
        std::shared_ptr<CwbConfigCallback> cb;
        CwbBufferSlot slot_copy{};
        {
            std::lock_guard<std::mutex> lock(mu_);
            if (!initialized_ || !display_config_ || !callback_) {
                return -19;  // -ENODEV
            }
            bool found = false;
            for (const auto& s : slots_) {
                if (s.allocated && s.handle_id == handle_id && s.raw_handle != nullptr) {
                    slot_copy = s;
                    found = true;
                    break;
                }
            }
            if (!found) {
                return -22;  // -EINVAL
            }
            cfg = display_config_;
            cb = callback_;
            inflight_handles_.push_back(handle_id);
        }

        auto rollback_inflight = [&]() {
            std::lock_guard<std::mutex> lock(mu_);
            auto it = std::find(inflight_handles_.begin(), inflight_handles_.end(), handle_id);
            if (it != inflight_handles_.end()) {
                inflight_handles_.erase(it);
            }
        };

        NativeHandle nh{};
        nh.fds.reserve(static_cast<size_t>(slot_copy.raw_handle->numFds));
        for (int i = 0; i < slot_copy.raw_handle->numFds; ++i) {
            int dup_fd = fcntl(slot_copy.raw_handle->data[i], F_DUPFD_CLOEXEC, 0);
            if (dup_fd < 0) {
                rollback_inflight();
                return -9;  // -EBADF
            }
            nh.fds.emplace_back(dup_fd);
        }
        nh.ints.reserve(static_cast<size_t>(slot_copy.raw_handle->numInts));
        for (int i = 0; i < slot_copy.raw_handle->numInts; ++i) {
            nh.ints.push_back(slot_copy.raw_handle->data[slot_copy.raw_handle->numFds + i]);
        }

        Rect roi{};
        roi.left = 0;
        roi.top = 0;
        roi.right = static_cast<int32_t>(slot_copy.width);
        roi.bottom = static_cast<int32_t>(slot_copy.height);

        ScopedAStatus st =
            cfg->setCWBOutputBuffer(cb, kPrimaryQtiDisplayId, roi, /*postProcessed=*/true, nh);
        if (!st.isOk()) {
            rollback_inflight();
            ALOGW("IDisplayConfig::setCWBOutputBuffer(handle=%llu) failed: %s",
                  static_cast<unsigned long long>(handle_id), st.getDescription().c_str());
            return -5;  // -EIO
        }
        return 0;
    }

    void setCwbTrigger(bool enabled) { cwb_trigger_enabled_.store(enabled); }

    void onCwbBufferDone(int32_t error, const NativeHandle& buffer) {
        cit_bridge_callbacks cbs{};
        {
            std::lock_guard<std::mutex> lock(cb_mu_);
            cbs = callbacks_;
        }

        uint64_t handle_id = 0;
        android::sp<IMapper> mapper;
        CwbBufferSlot slot{};
        {
            std::lock_guard<std::mutex> lock(mu_);
            mapper = mapper_;
            if (!buffer.ints.empty()) {
                for (const auto& s : slots_) {
                    if (s.allocated && s.raw_handle != nullptr &&
                        static_cast<size_t>(s.raw_handle->numInts) == buffer.ints.size() &&
                        std::memcmp(&s.raw_handle->data[s.raw_handle->numFds], buffer.ints.data(),
                                    buffer.ints.size() * sizeof(int32_t)) == 0) {
                        handle_id = s.handle_id;
                        slot = s;
                        break;
                    }
                }
            }
            if (handle_id != 0) {
                auto it = std::find(inflight_handles_.begin(), inflight_handles_.end(), handle_id);
                if (it != inflight_handles_.end()) {
                    inflight_handles_.erase(it);
                }
            } else if (!inflight_handles_.empty()) {
                handle_id = inflight_handles_.front();
                inflight_handles_.pop_front();
                for (const auto& s : slots_) {
                    if (s.allocated && s.handle_id == handle_id) {
                        slot = s;
                        break;
                    }
                }
            }
        }

        if (error != 0) {
            ALOGW("notifyCWBBufferDone reported error=%d for handle=%llu", error,
                  static_cast<unsigned long long>(handle_id));
            if (cbs.on_cwb_error) {
                cbs.on_cwb_error(handle_id, error, cbs.user_data);
            }
            return;
        }
        if (!mapper || !slot.imported_buffer || !cbs.on_cwb_done) {
            if (cbs.on_cwb_error) {
                cbs.on_cwb_error(handle_id, -19, cbs.user_data);
            }
            return;
        }

        IMapper::Rect access_region{0, 0, static_cast<int32_t>(slot.width),
                                    static_cast<int32_t>(slot.height)};
        void* mapped = nullptr;
        Error lock_err = Error::NONE;
        auto ret = mapper->lock(
            slot.imported_buffer, static_cast<uint64_t>(BufferUsage::CPU_READ_OFTEN), access_region,
            hidl_handle(), [&](Error err, void* data) {
                lock_err = err;
                mapped = data;
            });
        if (!ret.isOk() || lock_err != Error::NONE || mapped == nullptr) {
            ALOGW("IMapper::lock failed for handle=%llu (ret=%d err=%d mapped=%p)",
                  static_cast<unsigned long long>(handle_id), ret.isOk(),
                  static_cast<int>(lock_err), mapped);
            if (cbs.on_cwb_error) {
                cbs.on_cwb_error(handle_id, -5, cbs.user_data);
            }
            return;
        }

        cbs.on_cwb_done(slot.handle_id, static_cast<const uint8_t*>(mapped), slot.width,
                        slot.height, slot.stride_pixels, boot_time_ns(), cbs.user_data);

        mapper->unlock(slot.imported_buffer, [](Error, const hidl_handle&) {});
    }

    void shutdown() {
        stop_reconn_.store(true);
        reconn_cv_.notify_all();
        if (reconn_thread_.joinable()) {
            reconn_thread_.join();
        }
        std::lock_guard<std::mutex> lock(mu_);
        if (display_config_ && death_recipient_.get()) {
            AIBinder_unlinkToDeath(display_config_->asBinder().get(), death_recipient_.get(), this);
        }
        display_config_.reset();
        callback_.reset();
        inflight_handles_.clear();
        freeBuffersLocked();
        mapper_.clear();
        allocator_.reset();
        cwb_trigger_enabled_.store(false);
        initialized_ = false;
    }

  private:
    static void onBinderDied(void* cookie) {
        auto* self = static_cast<DisplayCwbManager*>(cookie);
        if (!self) return;
        ALOGW("IDisplayConfig died; scheduling bounded-backoff reconnect");
        {
            std::lock_guard<std::mutex> lock(self->mu_);
            self->display_config_.reset();
            self->inflight_handles_.clear();
            self->need_reconnect_ = true;
        }
        self->reconn_cv_.notify_all();
    }

    void queryPanelDimensionsLocked() {
        panel_width_ = kDefaultPanelWidth;
        panel_height_ = kDefaultPanelHeight;
        // Try DRM connector mode (e.g. "1280x2712") without coupling to SoC-specific libqdutils.
        std::ifstream modes("/sys/class/drm/card0-DSI-1/modes");
        std::string line;
        if (modes.is_open() && std::getline(modes, line)) {
            unsigned int w = 0;
            unsigned int h = 0;
            if (std::sscanf(line.c_str(), "%ux%u", &w, &h) == 2 && w > 0 && h > 0) {
                panel_width_ = w;
                panel_height_ = h;
            }
        }
    }

    bool initGrallocAndBuffersLocked() {
        const std::string alloc_inst = std::string(IAllocator::descriptor) + "/default";
        ndk::SpAIBinder alloc_binder(AServiceManager_checkService(alloc_inst.c_str()));
        allocator_ = IAllocator::fromBinder(alloc_binder);
        mapper_ = IMapper::getService();
        if (!allocator_ || !mapper_) {
            ALOGE("Failed acquiring IAllocator (%p) or IMapper@4.0 (%p)", allocator_.get(),
                  mapper_.get());
            return false;
        }

        IMapper::BufferDescriptorInfo info{};
        info.name = "citsensor_cwb";
        info.width = panel_width_;
        info.height = panel_height_;
        info.layerCount = 1;
        info.format = PixelFormat::RGB_888;  // format == 3 (`04` §4.4)
        info.usage = static_cast<uint64_t>(BufferUsage::CPU_READ_OFTEN) |
                     static_cast<uint64_t>(BufferUsage::COMPOSER_OVERLAY);

        hidl_vec<uint8_t> desc{};
        Error desc_err = Error::NONE;
        auto desc_ret =
            mapper_->createDescriptor(info, [&](Error err, const hidl_vec<uint8_t>& d) {
                desc_err = err;
                desc = d;
            });
        if (!desc_ret.isOk() || desc_err != Error::NONE) {
            ALOGE("IMapper::createDescriptor failed: %d", static_cast<int>(desc_err));
            return false;
        }

        std::vector<uint8_t> aidl_desc(desc.begin(), desc.end());
        for (size_t i = 0; i < kCwbSlotCount; ++i) {
            AllocationResult res{};
            ScopedAStatus st = allocator_->allocate(aidl_desc, 1, &res);
            if (!st.isOk() || res.buffers.empty()) {
                ALOGE("IAllocator::allocate slot %zu failed: %s", i, st.getDescription().c_str());
                freeBuffersLocked();
                return false;
            }
            const NativeHandle& nh = res.buffers[0];
            native_handle_t* raw =
                native_handle_create(static_cast<int>(nh.fds.size()), static_cast<int>(nh.ints.size()));
            if (!raw) {
                freeBuffersLocked();
                return false;
            }
            for (size_t f = 0; f < nh.fds.size(); ++f) {
                raw->data[f] = fcntl(nh.fds[f].get(), F_DUPFD_CLOEXEC, 0);
            }
            for (size_t k = 0; k < nh.ints.size(); ++k) {
                raw->data[nh.fds.size() + k] = nh.ints[k];
            }

            void* imported = nullptr;
            Error imp_err = Error::NONE;
            hidl_handle hh(raw);
            auto imp_ret = mapper_->importBuffer(hh, [&](Error err, void* buf) {
                imp_err = err;
                imported = buf;
            });
            if (!imp_ret.isOk() || imp_err != Error::NONE || imported == nullptr) {
                ALOGE("IMapper::importBuffer slot %zu failed: %d", i, static_cast<int>(imp_err));
                native_handle_close(raw);
                native_handle_delete(raw);
                freeBuffersLocked();
                return false;
            }

            slots_[i].handle_id = 17ULL + i;
            slots_[i].raw_handle = raw;
            slots_[i].imported_buffer = imported;
            slots_[i].width = panel_width_;
            slots_[i].height = panel_height_;
            slots_[i].stride_pixels = static_cast<uint32_t>(res.stride);
            slots_[i].allocated = true;
            ALOGI("Gralloc CWB slot %zu ready: handle=%llu %ux%u stride_px=%u", i,
                  static_cast<unsigned long long>(slots_[i].handle_id), panel_width_, panel_height_,
                  slots_[i].stride_pixels);
        }
        return true;
    }

    void freeBuffersLocked() {
        for (auto& s : slots_) {
            if (s.imported_buffer && mapper_) {
                mapper_->freeBuffer(s.imported_buffer);
            }
            if (s.raw_handle) {
                auto* mut = const_cast<native_handle_t*>(s.raw_handle);
                native_handle_close(mut);
                native_handle_delete(mut);
            }
            s = CwbBufferSlot{};
        }
    }

    bool connectDisplayConfigLocked() {
        const std::string inst = std::string(IDisplayConfig::descriptor) + "/default";
        ndk::SpAIBinder binder(AServiceManager_checkService(inst.c_str()));
        auto cfg = IDisplayConfig::fromBinder(binder);
        if (!cfg) {
            need_reconnect_ = true;
            return false;
        }
        if (death_recipient_.get()) {
            AIBinder_linkToDeath(cfg->asBinder().get(), death_recipient_.get(), this);
        }
        display_config_ = std::move(cfg);
        need_reconnect_ = false;
        ALOGI("Connected to %s", inst.c_str());
        return true;
    }

    void reconnectLoop() {
        uint64_t backoff_ms = kBackoffMinMs;
        while (!stop_reconn_.load()) {
            bool do_try = false;
            {
                std::unique_lock<std::mutex> lock(mu_);
                reconn_cv_.wait_for(lock, std::chrono::milliseconds(backoff_ms), [this]() {
                    return stop_reconn_.load() || need_reconnect_;
                });
                if (stop_reconn_.load()) break;
                do_try = need_reconnect_;
            }
            if (!do_try) {
                backoff_ms = kBackoffMinMs;
                continue;
            }
            std::lock_guard<std::mutex> lock(mu_);
            if (connectDisplayConfigLocked()) {
                backoff_ms = kBackoffMinMs;
            } else {
                ALOGW("IDisplayConfig reconnect failed; next retry in %llu ms",
                      static_cast<unsigned long long>(backoff_ms));
                backoff_ms = std::min(backoff_ms * 2, kBackoffMaxMs);
            }
        }
    }

    std::mutex mu_;
    std::mutex cb_mu_;
    cit_bridge_callbacks callbacks_{};
    std::atomic<bool> cwb_trigger_enabled_{true};
    std::atomic<bool> stop_reconn_{false};
    std::deque<uint64_t> inflight_handles_;
    bool initialized_ = false;
    bool need_reconnect_ = false;
    uint32_t panel_width_ = kDefaultPanelWidth;
    uint32_t panel_height_ = kDefaultPanelHeight;

    std::shared_ptr<IAllocator> allocator_;
    android::sp<IMapper> mapper_;
    std::shared_ptr<IDisplayConfig> display_config_;
    std::shared_ptr<CwbConfigCallback> callback_;
    ndk::ScopedAIBinder_DeathRecipient death_recipient_;
    std::array<CwbBufferSlot, kCwbSlotCount> slots_{};
    std::condition_variable reconn_cv_;
    std::thread reconn_thread_;
};

ScopedAStatus CwbConfigCallback::notifyCWBBufferDone(int32_t error, const NativeHandle& buffer) {
    if (owner_) {
        owner_->onCwbBufferDone(error, buffer);
    }
    return ScopedAStatus::ok();
}

}  // namespace

extern "C" {

int32_t cit_bridge_register_callbacks(const struct cit_bridge_callbacks* cbs) {
    return DisplayCwbManager::instance().registerCallbacks(cbs);
}

int32_t cit_bridge_init(void) {
    return DisplayCwbManager::instance().init();
}

size_t cit_bridge_get_cwb_handles(uint64_t* out_handles, size_t cap) {
    return DisplayCwbManager::instance().getCwbHandles(out_handles, cap);
}

int32_t cit_bridge_submit_cwb(uint64_t handle_id) {
    return DisplayCwbManager::instance().submitCwb(handle_id);
}

void cit_bridge_set_cwb_trigger(bool enabled) {
    DisplayCwbManager::instance().setCwbTrigger(enabled);
}

void cit_bridge_shutdown(void) {
    DisplayCwbManager::instance().shutdown();
}

void cit_bridge_invoke_sensor_sample(float ch0,
                                     float ch1,
                                     float ch2,
                                     float ch3,
                                     uint64_t timestamp_ns) {
    DisplayCwbManager::instance().invokeSensorSample(ch0, ch1, ch2, ch3, timestamp_ns);
}

}  // extern "C"

#else  // Host stub build (`clang++ -fsyntax-only` without Android QTI headers)

namespace {

std::mutex g_bridge_mu;
cit_bridge_callbacks g_callbacks{};
std::atomic<bool> g_cwb_trigger_enabled{true};
std::atomic<bool> g_initialized{false};

}  // namespace

extern "C" {

int32_t cit_bridge_register_callbacks(const struct cit_bridge_callbacks* cbs) {
    if (!cbs) return -22;
    std::lock_guard<std::mutex> lock(g_bridge_mu);
    g_callbacks = *cbs;
    return 0;
}

int32_t cit_bridge_init(void) {
    g_initialized.store(true);
    return 0;
}

size_t cit_bridge_get_cwb_handles(uint64_t* out_handles, size_t cap) {
    if (!out_handles || cap == 0) return 0;
    size_t n = 0;
    if (n < cap) out_handles[n++] = 17;
    if (n < cap) out_handles[n++] = 18;
    return n;
}

int32_t cit_bridge_submit_cwb(uint64_t handle_id) {
    if (!g_initialized.load() || handle_id == 0) return -22;
    return 0;
}

void cit_bridge_set_cwb_trigger(bool enabled) {
    g_cwb_trigger_enabled.store(enabled);
}

void cit_bridge_shutdown(void) {
    g_cwb_trigger_enabled.store(false);
    g_initialized.store(false);
}

void cit_bridge_invoke_sensor_sample(float ch0,
                                     float ch1,
                                     float ch2,
                                     float ch3,
                                     uint64_t timestamp_ns) {
    cit_sensor_sample_cb fn = nullptr;
    void* ud = nullptr;
    {
        std::lock_guard<std::mutex> lock(g_bridge_mu);
        fn = g_callbacks.on_sensor_sample;
        ud = g_callbacks.user_data;
    }
    if (fn) {
        fn(ch0, ch1, ch2, ch3, timestamp_ns, ud);
    }
}

}  // extern "C"

#endif
