// SPDX-License-Identifier: Apache-2.0
// Thin C++ bridge for QTI IDisplayConfig (V7 AIDL) and Gralloc IAllocator V2 / IMapper@4.0.
// - Maintains 2 independent RGB_888 (format=3) slots so in-flight handles are never reused
//   (mitigates Q-04 even if a callback is lost).
// - Probes compact 256-pixel-aligned ROI buffers (e.g. [820,0,970,128] = 150x128 = 75*256 px,
//   ~196 KB total for 2 slots vs ~20.8 MB full-panel) with real Gralloc stride and automatic
//   fallback to full-panel buffers on AStatus error, onCwbError, or geometry/value validation error.
// - Frees Gralloc buffers on display power-off (0 B DMA-BUF in standby) and lazily reallocates
//   on display power-on.
// - Restricts IMapper::lock accessRegion to the sensor ROI in both compact and full-panel modes.
// - Zero idle wakeups: reconnect thread is spawned on demand and blocks with unbounded wait().

#include "cit_bridge.h"

#include <atomic>
#include <cstdint>
#include <mutex>

#if defined(__ANDROID__)

#define LOG_TAG "AlsCwbDaemon"

#include <aidl/android/hardware/common/NativeHandle.h>
#include <aidl/android/hardware/graphics/allocator/AllocationResult.h>
#include <aidl/android/hardware/graphics/allocator/IAllocator.h>
#include <aidl/vendor/qti/hardware/display/config/BnDisplayConfigCallback.h>
#include <aidl/vendor/qti/hardware/display/config/IDisplayConfig.h>
#include <aidl/vendor/qti/hardware/display/config/Rect.h>
#include <android/binder_ibinder.h>
#include <android/binder_manager.h>
#include <android/binder_process.h>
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
#include <fstream>
#include <memory>
#include <numeric>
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
constexpr uint64_t kSlotHandleBase = 17ULL;
constexpr uint32_t kDefaultPanelWidth = 1220;
constexpr uint32_t kDefaultPanelHeight = 2712;
constexpr uint32_t kRgb888PixelAlign = 256;  // SDM RGB_888 requires (w * h) % 256 == 0
constexpr int32_t kPrimaryQtiDisplayId = 1;  // `04` §8: mRequestDisplayId 0 -> IDisplayConfig disp 1
constexpr uint64_t kBackoffMinMs = 100;
constexpr uint64_t kBackoffMaxMs = 5000;
constexpr uint64_t kErrorLogThrottleNs = 60ULL * 1000000000ULL;

// Lock-free error log rate limiter (B4): emits first occurrence immediately, then at most
// once per `kErrorLogThrottleNs` while counting suppressed repeats.
struct ErrorLogThrottle {
    std::atomic<uint64_t> last_ns{0};
    std::atomic<uint64_t> suppressed{0};

    bool check(uint64_t now_ns, uint64_t& out_suppressed) {
        const uint64_t ts = (now_ns == 0) ? 1ULL : now_ns;
        uint64_t prev = last_ns.load(std::memory_order_relaxed);
        if (prev == 0 || (ts > prev && (ts - prev) >= kErrorLogThrottleNs)) {
            if (last_ns.compare_exchange_strong(prev, ts, std::memory_order_relaxed)) {
                out_suppressed = suppressed.exchange(0, std::memory_order_relaxed);
                return true;
            }
        }
        suppressed.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
};

uint64_t boot_time_ns() {
    struct timespec ts {};
    if (clock_gettime(CLOCK_BOOTTIME, &ts) != 0) {
        clock_gettime(CLOCK_MONOTONIC, &ts);
    }
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL +
           static_cast<uint64_t>(ts.tv_nsec);
}

// Computes an aligned ROI `[x0, y0, x0 + out_w, y0 + out_h]` satisfying SDM RGB_888
// `(out_w * out_h) % 256 == 0` without shifting `(x0, y0)` or exceeding panel bounds.
// Example on POCO F6: raw [820, 0, 970, 125] (150x125) -> aligned [820, 0, 970, 128] (150x128 = 75*256).
bool computeAlignedRoi(uint32_t x0,
                       uint32_t y0,
                       uint32_t raw_w,
                       uint32_t raw_h,
                       uint32_t panel_w,
                       uint32_t panel_h,
                       uint32_t& out_w,
                       uint32_t& out_h) {
    if (raw_w == 0 || raw_h == 0 || x0 + raw_w > panel_w || y0 + raw_h > panel_h) {
        return false;
    }

    // Prefer keeping `w = raw_w` unchanged and rounding `h` up to `256 / gcd(w, 256)`.
    const uint32_t g = std::gcd(raw_w, kRgb888PixelAlign);
    const uint32_t h_step = kRgb888PixelAlign / g;
    const uint32_t aligned_h = ((raw_h + h_step - 1) / h_step) * h_step;
    if (y0 + aligned_h <= panel_h && ((raw_w * aligned_h) % kRgb888PixelAlign == 0)) {
        out_w = raw_w;
        out_h = aligned_h;
        return true;
    }

    // Fallback alignment: widen `w` to multiple of 16 (up to `panel_w - x0`) and re-align `h`.
    const uint32_t max_w = panel_w - x0;
    for (uint32_t cand_w = ((raw_w + 15) / 16) * 16; cand_w <= max_w; cand_w += 16) {
        const uint32_t cg = std::gcd(cand_w, kRgb888PixelAlign);
        const uint32_t ch_step = kRgb888PixelAlign / cg;
        const uint32_t cand_h = ((raw_h + ch_step - 1) / ch_step) * ch_step;
        if (y0 + cand_h <= panel_h && ((cand_w * cand_h) % kRgb888PixelAlign == 0)) {
            out_w = cand_w;
            out_h = cand_h;
            return true;
        }
    }
    return false;
}

enum class CwbMode {
    RoiCompact,
    FullPanel,
};

struct CwbBufferSlot {
    uint64_t handle_id = 0;
    native_handle_t* raw_handle = nullptr;
    void* imported_buffer = nullptr;
    android::sp<IMapper> mapper;
    uint32_t origin_x = 0;
    uint32_t origin_y = 0;
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t stride_pixels = 0;

    ~CwbBufferSlot() {
        if (imported_buffer && mapper) {
            mapper->freeBuffer(imported_buffer);
            imported_buffer = nullptr;
        }
        if (raw_handle) {
            native_handle_close(raw_handle);
            native_handle_delete(raw_handle);
            raw_handle = nullptr;
        }
    }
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
        sensor_ud_.store(cbs->user_data, std::memory_order_relaxed);
        sensor_cb_.store(cbs->on_sensor_sample, std::memory_order_release);
        return 0;
    }

    void setRoi(uint32_t x0, uint32_t y0, uint32_t w, uint32_t h) {
        std::lock_guard<std::mutex> lock(mu_);
        if (w == 0 || h == 0) return;
        roi_x0_ = x0;
        roi_y0_ = y0;
        roi_w_ = w;
        roi_h_ = h;
        has_roi_ = true;
    }

    void invokeSensorSample(float ch0, float ch1, float ch2, float ch3, uint64_t ts_ns) {
        // Lock-free hotpath read (B7): `registerCallbacks` publishes `sensor_ud_` before
        // `sensor_cb_` with release semantics.
        cit_sensor_sample_cb fn = sensor_cb_.load(std::memory_order_acquire);
        if (fn) {
            void* ud = sensor_ud_.load(std::memory_order_relaxed);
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

        if (has_roi_ &&
            computeAlignedRoi(roi_x0_, roi_y0_, roi_w_, roi_h_, panel_width_, panel_height_,
                              aligned_roi_w_, aligned_roi_h_)) {
            mode_ = CwbMode::RoiCompact;
            roi_probe_pending_ = true;
            ALOGI("DisplayCwbManager: panel %ux%u, probing 256px-aligned ROI [%u,%u,%u,%u] (%ux%u)",
                  panel_width_, panel_height_, roi_x0_, roi_y0_, roi_x0_ + aligned_roi_w_,
                  roi_y0_ + aligned_roi_h_, aligned_roi_w_, aligned_roi_h_);
        } else {
            mode_ = CwbMode::FullPanel;
            roi_probe_pending_ = false;
            ALOGI("DisplayCwbManager: panel %ux%u, using full-panel CWB mode", panel_width_,
                  panel_height_);
        }

        if (!initGrallocServicesLocked()) {
            ALOGW("Gralloc services unavailable at init; CWB will remain inactive until retry");
        } else if (display_on_) {
            if (!allocateBuffersLocked()) {
                ALOGW("Initial Gralloc allocation failed; will retry on submit");
            }
        }

        if (!connectDisplayConfigLocked()) {
            ALOGW("IDisplayConfig/default unavailable at init; starting on-demand reconnect thread");
            ensureReconnectThreadLocked();
        }

        initialized_ = true;
        return 0;
    }

    // Always exposes the 2 stable logical slot IDs (17, 18) so CwbTracker keeps 2-slot Q-04
    // protection across lazy screen-off free / screen-on reallocate and ROI -> FullPanel fallback.
    size_t getCwbHandles(uint64_t* out, size_t cap) {
        if (!out || cap == 0) return 0;
        const size_t n = std::min(cap, kCwbSlotCount);
        for (size_t i = 0; i < n; ++i) {
            out[i] = kSlotHandleBase + i;
        }
        return n;
    }

    int32_t submitCwb(uint64_t handle_id) {
        if (!cwb_trigger_enabled_.load()) {
            return -11;  // -EAGAIN (display off / trigger disabled)
        }
        std::shared_ptr<IDisplayConfig> cfg;
        std::shared_ptr<CwbConfigCallback> cb;
        std::shared_ptr<CwbBufferSlot> slot_ref;
        CwbMode mode_at_submit = CwbMode::FullPanel;
        {
            std::lock_guard<std::mutex> lock(mu_);
            if (!initialized_ || !display_config_ || !callback_ || !display_on_) {
                return -19;  // -ENODEV
            }
            if (!buffers_allocated_) {
                if (!allocateBuffersLocked()) {
                    return -12;  // -ENOMEM
                }
            }
            for (const auto& s : slots_) {
                if (s && s->handle_id == handle_id && s->imported_buffer != nullptr) {
                    slot_ref = s;
                    break;
                }
            }
            if (!slot_ref) {
                return -22;  // -EINVAL
            }
            cfg = display_config_;
            cb = callback_;
            mode_at_submit = mode_;
            pushInflightLocked(handle_id);
        }

        auto rollback_inflight = [&]() {
            std::lock_guard<std::mutex> lock(mu_);
            eraseInflightLocked(handle_id);
        };

        // Send the IMapper-imported handle (matching proprietary Xiaomi citsensor) rather than
        // raw_handle: QTI's IDisplayConfig::setCWBOutputBuffer runs gralloc::ValidateAndMap() on
        // dupFromAidl(buffer) without unmapping base_metadata on completion/error, so sending a
        // raw handle (base_metadata == 0) leaks one 32 KB metadata VMA per frame in composer.
        const auto* send_handle =
            static_cast<const native_handle_t*>(slot_ref->imported_buffer);
        NativeHandle nh{};
        nh.fds.reserve(static_cast<size_t>(send_handle->numFds));
        for (int i = 0; i < send_handle->numFds; ++i) {
            int dup_fd = fcntl(send_handle->data[i], F_DUPFD_CLOEXEC, 0);
            if (dup_fd < 0) {
                rollback_inflight();
                return -9;  // -EBADF
            }
            nh.fds.emplace_back(dup_fd);
        }
        nh.ints.reserve(static_cast<size_t>(send_handle->numInts));
        for (int i = 0; i < send_handle->numInts; ++i) {
            nh.ints.push_back(send_handle->data[send_handle->numFds + i]);
        }

        Rect roi{};
        roi.left = static_cast<int32_t>(slot_ref->origin_x);
        roi.top = static_cast<int32_t>(slot_ref->origin_y);
        roi.right = static_cast<int32_t>(slot_ref->origin_x + slot_ref->width);
        roi.bottom = static_cast<int32_t>(slot_ref->origin_y + slot_ref->height);

        ScopedAStatus st =
            cfg->setCWBOutputBuffer(cb, kPrimaryQtiDisplayId, roi, /*postProcessed=*/true, nh);
        if (!st.isOk()) {
            rollback_inflight();
            uint64_t sup = 0;
            if (submit_err_throttle_.check(boot_time_ns(), sup)) {
                ALOGW("IDisplayConfig::setCWBOutputBuffer(handle=%llu, mode=%s, suppressed=%llu) failed: %s",
                      static_cast<unsigned long long>(handle_id),
                      (mode_at_submit == CwbMode::RoiCompact) ? "ROI" : "FULL",
                      static_cast<unsigned long long>(sup), st.getDescription().c_str());
            }
            if (mode_at_submit == CwbMode::RoiCompact) {
                std::lock_guard<std::mutex> lock(mu_);
                if (display_on_ && mode_ == CwbMode::RoiCompact) {
                    fallbackToFullPanelLocked("setCWBOutputBuffer AStatus error");
                }
            }
            return -5;  // -EIO
        }
        return 0;
    }

    void setCwbTrigger(bool enabled) { cwb_trigger_enabled_.store(enabled); }

    void onDisplayPower(bool screen_on) {
        std::lock_guard<std::mutex> lock(mu_);
        if (display_on_ == screen_on) {
            return;
        }
        display_on_ = screen_on;
        cwb_trigger_enabled_.store(screen_on);
        if (!screen_on) {
            // SDM tears down the CWB queue on PowerOff; release Gralloc DMA-BUF RAM immediately.
            clearInflightLocked();
            if (buffers_allocated_) {
                freeBuffersLocked();
                ALOGI("Display OFF: freed %zu CWB Gralloc buffers (0 B DMA-BUF in standby)",
                      kCwbSlotCount);
            }
        } else {
            if (initialized_ && !buffers_allocated_) {
                if (!allocateBuffersLocked()) {
                    ALOGW("Display ON: lazy Gralloc reallocation failed; will retry on submit");
                }
            }
        }
    }

    void onCwbBufferDone(int32_t error, const NativeHandle& buffer) {
        cit_bridge_callbacks cbs{};
        {
            std::lock_guard<std::mutex> lock(cb_mu_);
            cbs = callbacks_;
        }

        uint64_t handle_id = 0;
        android::sp<IMapper> mapper;
        std::shared_ptr<CwbBufferSlot> slot_ref;
        CwbMode slot_mode = CwbMode::FullPanel;
        bool has_roi = false;
        uint32_t rx0 = 0, ry0 = 0, rw = 0, rh = 0;
        {
            std::lock_guard<std::mutex> lock(mu_);
            if (!display_on_ || !buffers_allocated_) {
                // Late callback after PowerOff teardown; ignore safely.
                return;
            }
            mapper = mapper_;
            slot_mode = mode_;
            has_roi = has_roi_;
            rx0 = roi_x0_;
            ry0 = roi_y0_;
            rw = roi_w_;
            rh = roi_h_;
            if (!buffer.ints.empty()) {
                for (const auto& s : slots_) {
                    const auto* h =
                        s ? static_cast<const native_handle_t*>(s->imported_buffer) : nullptr;
                    if (h != nullptr &&
                        static_cast<size_t>(h->numInts) == buffer.ints.size() &&
                        std::memcmp(&h->data[h->numFds], buffer.ints.data(),
                                    buffer.ints.size() * sizeof(int32_t)) == 0) {
                        handle_id = s->handle_id;
                        slot_ref = s;
                        break;
                    }
                }
            }
            if (handle_id != 0) {
                eraseInflightLocked(handle_id);
            } else if (uint64_t front = popFrontInflightLocked(); front != 0) {
                handle_id = front;
                for (const auto& s : slots_) {
                    if (s && s->handle_id == handle_id) {
                        slot_ref = s;
                        break;
                    }
                }
            }
        }

        if (error != 0) {
            uint64_t sup = 0;
            if (done_err_throttle_.check(boot_time_ns(), sup)) {
                ALOGW("notifyCWBBufferDone reported error=%d for handle=%llu (mode=%s, suppressed=%llu)",
                      error, static_cast<unsigned long long>(handle_id),
                      (slot_mode == CwbMode::RoiCompact) ? "ROI" : "FULL",
                      static_cast<unsigned long long>(sup));
            }
            if (slot_mode == CwbMode::RoiCompact) {
                std::lock_guard<std::mutex> lock(mu_);
                if (display_on_ && mode_ == CwbMode::RoiCompact) {
                    ++roi_consecutive_errors_;
                    if (roi_probe_pending_ || roi_consecutive_errors_ >= 2) {
                        fallbackToFullPanelLocked("notifyCWBBufferDone onCwbError");
                    }
                }
            }
            if (cbs.on_cwb_error) {
                cbs.on_cwb_error(handle_id, error, cbs.user_data);
            }
            return;
        }
        if (!mapper || !slot_ref || !slot_ref->imported_buffer || !cbs.on_cwb_done) {
            if (cbs.on_cwb_error) {
                cbs.on_cwb_error(handle_id, -19, cbs.user_data);
            }
            return;
        }

        // Geometry sanity check before locking / parsing.
        const bool geom_ok =
            slot_ref->width > 0 && slot_ref->height > 0 &&
            slot_ref->stride_pixels >= slot_ref->width &&
            (!has_roi || (slot_ref->origin_x <= rx0 && slot_ref->origin_y <= ry0 &&
                          slot_ref->origin_x + slot_ref->width >= rx0 + rw &&
                          slot_ref->origin_y + slot_ref->height >= ry0 + rh)) &&
            (slot_mode != CwbMode::RoiCompact ||
             ((slot_ref->width * slot_ref->height) % kRgb888PixelAlign == 0));
        if (!geom_ok) {
            uint64_t sup = 0;
            if (geom_err_throttle_.check(boot_time_ns(), sup)) {
                ALOGW("CWB geometry check failed: origin=(%u,%u) %ux%u stride=%u roi=[%u,%u,%u,%u] suppressed=%llu",
                      slot_ref->origin_x, slot_ref->origin_y, slot_ref->width, slot_ref->height,
                      slot_ref->stride_pixels, rx0, ry0, rw, rh,
                      static_cast<unsigned long long>(sup));
            }
            if (slot_mode == CwbMode::RoiCompact) {
                std::lock_guard<std::mutex> lock(mu_);
                if (display_on_ && mode_ == CwbMode::RoiCompact) {
                    fallbackToFullPanelLocked("ROI geometry mismatch");
                }
            }
            if (cbs.on_cwb_error) {
                cbs.on_cwb_error(handle_id, -22, cbs.user_data);
            }
            return;
        }

        // Restrict CPU cache invalidation to the sensor ROI in both compact and full-panel modes.
        IMapper::Rect access_region{0, 0, static_cast<int32_t>(slot_ref->width),
                                    static_cast<int32_t>(slot_ref->height)};
        if (slot_mode == CwbMode::FullPanel && has_roi && rx0 + rw <= slot_ref->width &&
            ry0 + rh <= slot_ref->height) {
            access_region = IMapper::Rect{static_cast<int32_t>(rx0), static_cast<int32_t>(ry0),
                                          static_cast<int32_t>(rw), static_cast<int32_t>(rh)};
        }

        void* mapped = nullptr;
        Error lock_err = Error::NONE;
        auto ret = mapper->lock(
            slot_ref->imported_buffer, static_cast<uint64_t>(BufferUsage::CPU_READ_OFTEN),
            access_region, hidl_handle(), [&](Error err, void* data) {
                lock_err = err;
                mapped = data;
            });
        if (!ret.isOk() || lock_err != Error::NONE || mapped == nullptr) {
            uint64_t sup = 0;
            if (lock_err_throttle_.check(boot_time_ns(), sup)) {
                ALOGW("IMapper::lock failed for handle=%llu (ret=%d err=%d mapped=%p suppressed=%llu)",
                      static_cast<unsigned long long>(handle_id), ret.isOk(),
                      static_cast<int>(lock_err), mapped, static_cast<unsigned long long>(sup));
            }
            if (slot_mode == CwbMode::RoiCompact) {
                std::lock_guard<std::mutex> lock(mu_);
                if (display_on_ && mode_ == CwbMode::RoiCompact) {
                    fallbackToFullPanelLocked("IMapper::lock failed in ROI mode");
                }
            }
            if (cbs.on_cwb_error) {
                cbs.on_cwb_error(handle_id, -5, cbs.user_data);
            }
            return;
        }

        const int32_t parse_rc = cbs.on_cwb_done(
            slot_ref->handle_id, static_cast<const uint8_t*>(mapped), slot_ref->origin_x,
            slot_ref->origin_y, slot_ref->width, slot_ref->height, slot_ref->stride_pixels,
            boot_time_ns(), cbs.user_data);

        mapper->unlock(slot_ref->imported_buffer, [](Error, const hidl_handle&) {});

        if (slot_mode == CwbMode::RoiCompact) {
            std::lock_guard<std::mutex> lock(mu_);
            if (mode_ == CwbMode::RoiCompact) {
                if (parse_rc != 0) {
                    if (display_on_) {
                        fallbackToFullPanelLocked("Rust geometry/value validation failed");
                    }
                } else {
                    roi_consecutive_errors_ = 0;
                    if (roi_probe_pending_) {
                        roi_probe_pending_ = false;
                        ALOGI("CWB compact ROI probe verified OK: origin=(%u,%u) %ux%u stride_px=%u",
                              slot_ref->origin_x, slot_ref->origin_y, slot_ref->width,
                              slot_ref->height, slot_ref->stride_pixels);
                    }
                }
            }
        }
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
        clearInflightLocked();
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
            self->clearInflightLocked();
            self->need_reconnect_ = true;
            self->ensureReconnectThreadLocked();
        }
        self->reconn_cv_.notify_all();
    }

    void ensureReconnectThreadLocked() {
        if (!reconn_thread_.joinable() && !stop_reconn_.load()) {
            reconn_thread_ = std::thread([this]() { reconnectLoop(); });
        }
    }

    void queryPanelDimensionsLocked() {
        panel_width_ = kDefaultPanelWidth;
        panel_height_ = kDefaultPanelHeight;
        // Try DRM connector mode (e.g. "1220x2712") without coupling to SoC-specific libqdutils.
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

    bool initGrallocServicesLocked() {
        if (allocator_ && mapper_) return true;
        const std::string alloc_inst = std::string(IAllocator::descriptor) + "/default";
        ndk::SpAIBinder alloc_binder(AServiceManager_checkService(alloc_inst.c_str()));
        allocator_ = IAllocator::fromBinder(alloc_binder);
        mapper_ = IMapper::getService();
        if (!allocator_ || !mapper_) {
            ALOGE("Failed acquiring IAllocator (%p) or IMapper@4.0 (%p)", allocator_.get(),
                  mapper_.get());
            return false;
        }
        return true;
    }

    void fallbackToFullPanelLocked(const char* reason) {
        if (mode_ == CwbMode::FullPanel) return;
        ALOGW("CWB compact ROI fallback -> FullPanel (%ux%u): %s", panel_width_, panel_height_,
              reason);
        mode_ = CwbMode::FullPanel;
        roi_probe_pending_ = false;
        roi_consecutive_errors_ = 0;
        clearInflightLocked();
        freeBuffersLocked();
        if (display_on_) {
            (void)allocateBuffersLocked();
        }
    }

    bool allocateBuffersLocked() {
        if (buffers_allocated_) return true;
        if (!initGrallocServicesLocked()) return false;

        const uint32_t alloc_w = (mode_ == CwbMode::RoiCompact) ? aligned_roi_w_ : panel_width_;
        const uint32_t alloc_h = (mode_ == CwbMode::RoiCompact) ? aligned_roi_h_ : panel_height_;
        const uint32_t orig_x = (mode_ == CwbMode::RoiCompact) ? roi_x0_ : 0;
        const uint32_t orig_y = (mode_ == CwbMode::RoiCompact) ? roi_y0_ : 0;

        IMapper::BufferDescriptorInfo info{};
        info.name = "citsensor_cwb";
        info.width = alloc_w;
        info.height = alloc_h;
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
            ALOGE("IMapper::createDescriptor(%ux%u) failed: %d", alloc_w, alloc_h,
                  static_cast<int>(desc_err));
            if (mode_ == CwbMode::RoiCompact) {
                mode_ = CwbMode::FullPanel;
                roi_probe_pending_ = false;
                return allocateBuffersLocked();
            }
            return false;
        }

        std::vector<uint8_t> aidl_desc(desc.begin(), desc.end());
        for (size_t i = 0; i < kCwbSlotCount; ++i) {
            AllocationResult res{};
            ScopedAStatus st = allocator_->allocate(aidl_desc, 1, &res);
            if (!st.isOk() || res.buffers.empty() || static_cast<uint32_t>(res.stride) < alloc_w) {
                ALOGE("IAllocator::allocate slot %zu (%ux%u stride=%u) failed: %s", i, alloc_w,
                      alloc_h, static_cast<unsigned>(res.stride), st.getDescription().c_str());
                freeBuffersLocked();
                if (mode_ == CwbMode::RoiCompact) {
                    mode_ = CwbMode::FullPanel;
                    roi_probe_pending_ = false;
                    return allocateBuffersLocked();
                }
                return false;
            }
            const NativeHandle& nh = res.buffers[0];
            native_handle_t* raw = native_handle_create(static_cast<int>(nh.fds.size()),
                                                        static_cast<int>(nh.ints.size()));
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
                if (mode_ == CwbMode::RoiCompact) {
                    mode_ = CwbMode::FullPanel;
                    roi_probe_pending_ = false;
                    return allocateBuffersLocked();
                }
                return false;
            }

            auto slot = std::make_shared<CwbBufferSlot>();
            slot->handle_id = kSlotHandleBase + i;
            slot->raw_handle = raw;
            slot->imported_buffer = imported;
            slot->mapper = mapper_;
            slot->origin_x = orig_x;
            slot->origin_y = orig_y;
            slot->width = alloc_w;
            slot->height = alloc_h;
            slot->stride_pixels = static_cast<uint32_t>(res.stride);
            slots_[i] = std::move(slot);
            ALOGI("Gralloc CWB slot %zu ready (%s): handle=%llu origin=(%u,%u) %ux%u stride_px=%u",
                  i, (mode_ == CwbMode::RoiCompact) ? "ROI" : "FULL",
                  static_cast<unsigned long long>(slots_[i]->handle_id), orig_x, orig_y, alloc_w,
                  alloc_h, slots_[i]->stride_pixels);
        }
        buffers_allocated_ = true;
        return true;
    }

    void freeBuffersLocked() {
        for (auto& s : slots_) {
            s.reset();
        }
        buffers_allocated_ = false;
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

    // Zero idle wakeups: sleeps indefinitely with wait() when connected; uses bounded backoff
    // wait_for() strictly while reconnect retries are pending.
    void reconnectLoop() {
        uint64_t backoff_ms = kBackoffMinMs;
        while (!stop_reconn_.load()) {
            {
                std::unique_lock<std::mutex> lock(mu_);
                if (!need_reconnect_) {
                    backoff_ms = kBackoffMinMs;
                    reconn_cv_.wait(lock, [this]() {
                        return stop_reconn_.load() || need_reconnect_;
                    });
                    if (stop_reconn_.load()) break;
                }
            }

            bool ok = false;
            {
                std::lock_guard<std::mutex> lock(mu_);
                if (!need_reconnect_) continue;
                ok = connectDisplayConfigLocked();
            }
            if (ok) {
                backoff_ms = kBackoffMinMs;
                continue;
            }

            ALOGW("IDisplayConfig reconnect failed; next retry in %llu ms",
                  static_cast<unsigned long long>(backoff_ms));
            std::unique_lock<std::mutex> lock(mu_);
            reconn_cv_.wait_for(lock, std::chrono::milliseconds(backoff_ms),
                                [this]() { return stop_reconn_.load() || !need_reconnect_; });
            backoff_ms = std::min(backoff_ms * 2, kBackoffMaxMs);
        }
    }

    void pushInflightLocked(uint64_t handle_id) {
        if (inflight_count_ < kCwbSlotCount) {
            inflight_handles_[inflight_count_++] = handle_id;
        }
    }

    void eraseInflightLocked(uint64_t handle_id) {
        for (size_t i = 0; i < inflight_count_; ++i) {
            if (inflight_handles_[i] == handle_id) {
                for (size_t j = i + 1; j < inflight_count_; ++j) {
                    inflight_handles_[j - 1] = inflight_handles_[j];
                }
                --inflight_count_;
                return;
            }
        }
    }

    uint64_t popFrontInflightLocked() {
        if (inflight_count_ == 0) return 0;
        const uint64_t front = inflight_handles_[0];
        for (size_t j = 1; j < inflight_count_; ++j) {
            inflight_handles_[j - 1] = inflight_handles_[j];
        }
        --inflight_count_;
        return front;
    }

    void clearInflightLocked() { inflight_count_ = 0; }

    std::mutex mu_;
    std::mutex cb_mu_;
    cit_bridge_callbacks callbacks_{};
    std::atomic<cit_sensor_sample_cb> sensor_cb_{nullptr};
    std::atomic<void*> sensor_ud_{nullptr};
    ErrorLogThrottle submit_err_throttle_;
    ErrorLogThrottle done_err_throttle_;
    ErrorLogThrottle geom_err_throttle_;
    ErrorLogThrottle lock_err_throttle_;
    std::atomic<bool> cwb_trigger_enabled_{true};
    std::atomic<bool> stop_reconn_{false};
    std::array<uint64_t, kCwbSlotCount> inflight_handles_{};
    size_t inflight_count_ = 0;
    bool initialized_ = false;
    bool display_on_ = true;
    bool buffers_allocated_ = false;
    bool need_reconnect_ = false;
    bool has_roi_ = false;
    bool roi_probe_pending_ = false;
    uint32_t roi_consecutive_errors_ = 0;
    CwbMode mode_ = CwbMode::FullPanel;
    uint32_t panel_width_ = kDefaultPanelWidth;
    uint32_t panel_height_ = kDefaultPanelHeight;
    uint32_t roi_x0_ = 0;
    uint32_t roi_y0_ = 0;
    uint32_t roi_w_ = 0;
    uint32_t roi_h_ = 0;
    uint32_t aligned_roi_w_ = 0;
    uint32_t aligned_roi_h_ = 0;

    std::shared_ptr<IAllocator> allocator_;
    android::sp<IMapper> mapper_;
    std::shared_ptr<IDisplayConfig> display_config_;
    std::shared_ptr<CwbConfigCallback> callback_;
    ndk::ScopedAIBinder_DeathRecipient death_recipient_;
    std::array<std::shared_ptr<CwbBufferSlot>, kCwbSlotCount> slots_{};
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

void cit_bridge_set_roi(uint32_t x0, uint32_t y0, uint32_t width, uint32_t height) {
    DisplayCwbManager::instance().setRoi(x0, y0, width, height);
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

void cit_bridge_on_display_power(bool screen_on) {
    DisplayCwbManager::instance().onDisplayPower(screen_on);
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

void cit_bridge_run_binder_loop(void) {
    ABinderProcess_setThreadPoolMaxThreadCount(2);
    ABinderProcess_startThreadPool();
    ABinderProcess_joinThreadPool();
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

void cit_bridge_set_roi(uint32_t, uint32_t, uint32_t, uint32_t) {}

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

void cit_bridge_on_display_power(bool screen_on) {
    g_cwb_trigger_enabled.store(screen_on);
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

void cit_bridge_run_binder_loop(void) {}

}  // extern "C"

#endif
