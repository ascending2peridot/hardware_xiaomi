// SPDX-License-Identifier: Apache-2.0
// Thin C++ bridge for HIDL android.frameworks.sensorservice@1.0::ISensorManager.
// Subscribes to Xiaomi OEM ALS (33171111) with LIGHT fallback and uses bounded
// exponential backoff (100 ms .. 5000 ms) on service death/reconnect (fixes F7).

#include "cit_bridge.h"

#include <atomic>
#include <cstdint>

#if defined(__ANDROID__)

#define LOG_TAG "CitSensorService"

#include <android/frameworks/sensorservice/1.0/IEventQueue.h>
#include <android/frameworks/sensorservice/1.0/IEventQueueCallback.h>
#include <android/frameworks/sensorservice/1.0/ISensorManager.h>
#include <android/hardware/sensors/1.0/types.h>
#include <hidl/HidlSupport.h>
#include <log/log.h>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>

namespace {

using android::sp;
using android::wp;
using android::frameworks::sensorservice::V1_0::IEventQueue;
using android::frameworks::sensorservice::V1_0::IEventQueueCallback;
using android::frameworks::sensorservice::V1_0::ISensorManager;
using android::frameworks::sensorservice::V1_0::Result;
using android::hardware::hidl_death_recipient;
using android::hardware::hidl_vec;
using android::hardware::Return;
using android::hardware::Void;
using android::hardware::sensors::V1_0::Event;
using android::hardware::sensors::V1_0::SensorInfo;
using android::hardware::sensors::V1_0::SensorType;
using android::hidl::base::V1_0::IBase;

constexpr int32_t kXiaomiOemAlsSensorType = 33171111;
constexpr int32_t kSamplingPeriodUs = 200000;  // 5 Hz (matches stock ~200 ms cadence)
constexpr uint64_t kBackoffMinMs = 100;
constexpr uint64_t kBackoffMaxMs = 5000;

class HidlSensorBridge {
  public:
    static HidlSensorBridge& instance() {
        static HidlSensorBridge b;
        return b;
    }

    int32_t start() {
        std::lock_guard<std::mutex> lock(mu_);
        if (running_) return 0;
        stop_flag_.store(false);
        need_reconnect_ = true;
        running_ = true;
        worker_ = std::thread([this]() { loop(); });
        return 0;
    }

    void setEnabled(bool enabled) {
        std::lock_guard<std::mutex> lock(mu_);
        if (desired_enabled_ == enabled) {
            return;
        }
        desired_enabled_ = enabled;
        if (!queue_ || sensor_handle_ < 0) {
            return;
        }
        if (enabled && !sensor_enabled_) {
            auto ret = queue_->enableSensor(sensor_handle_, kSamplingPeriodUs, 0);
            if (ret.isOk() && ret == Result::OK) {
                sensor_enabled_ = true;
                ALOGI("HIDL sensor enabled (handle=%d period_us=%d)", sensor_handle_,
                      kSamplingPeriodUs);
            } else {
                ALOGW("HIDL enableSensor(handle=%d) failed on screen-on", sensor_handle_);
            }
        } else if (!enabled && sensor_enabled_) {
            auto ret = queue_->disableSensor(sensor_handle_);
            sensor_enabled_ = false;
            if (ret.isOk() && ret == Result::OK) {
                ALOGI("HIDL sensor disabled on screen-off (handle=%d)", sensor_handle_);
            } else {
                ALOGW("HIDL disableSensor(handle=%d) failed on screen-off", sensor_handle_);
            }
        }
    }

    void stop() {
        {
            std::lock_guard<std::mutex> lock(mu_);
            if (!running_) return;
            stop_flag_.store(true);
            running_ = false;
        }
        cv_.notify_all();
        if (worker_.joinable()) {
            worker_.join();
        }
        std::lock_guard<std::mutex> lock(mu_);
        disconnectLocked();
    }

    void onServiceDied() {
        ALOGW("HIDL ISensorManager died; scheduling bounded-backoff reconnect");
        {
            std::lock_guard<std::mutex> lock(mu_);
            disconnectLocked();
            need_reconnect_ = true;
        }
        cv_.notify_all();
    }

  private:
    class EventCb final : public IEventQueueCallback {
      public:
        Return<void> onEvent(const Event& e) override {
            const float ch0 = e.u.vec4.x;
            const float ch1 = e.u.vec4.y;
            const float ch2 = e.u.vec4.z;
            const float ch3 = e.u.vec4.w;
            if (!first_event_logged_.load(std::memory_order_relaxed) &&
                !first_event_logged_.exchange(true, std::memory_order_relaxed)) {
                ALOGI("HIDL first sensor event: vec4=[%.2f, %.2f, %.2f, %.2f] ts=%lld", ch0, ch1,
                      ch2, ch3, static_cast<long long>(e.timestamp));
            }
            cit_bridge_invoke_sensor_sample(ch0, ch1, ch2, ch3,
                                            static_cast<uint64_t>(e.timestamp));
            return Void();
        }

      private:
        std::atomic<bool> first_event_logged_{false};
    };

    class DeathCb final : public hidl_death_recipient {
      public:
        explicit DeathCb(HidlSensorBridge* owner) : owner_(owner) {}
        void serviceDied(uint64_t, const wp<IBase>&) override {
            if (owner_) owner_->onServiceDied();
        }

      private:
        HidlSensorBridge* owner_;
    };

    bool connectLocked() {
        manager_ = ISensorManager::getService();
        if (!manager_) {
            return false;
        }
        death_cb_ = new DeathCb(this);
        manager_->linkToDeath(death_cb_, 0);

        int32_t chosen_handle = -1;
        const char* chosen_kind = "OEM_ALS_33171111";
        auto list_ret = manager_->getSensorList([&](const hidl_vec<SensorInfo>& list, Result res) {
            if (res != Result::OK) return;
            for (const auto& s : list) {
                if (static_cast<int32_t>(s.type) == kXiaomiOemAlsSensorType) {
                    chosen_handle = s.sensorHandle;
                    return;
                }
            }
        });
        if (!list_ret.isOk()) {
            ALOGW("HIDL ISensorManager::getSensorList IPC failed");
            disconnectLocked();
            return false;
        }
        if (chosen_handle < 0) {
            chosen_kind = "LIGHT_FALLBACK";
            auto def_ret = manager_->getDefaultSensor(
                SensorType::LIGHT, [&](const SensorInfo& info, Result res) {
                    if (res == Result::OK) {
                        chosen_handle = info.sensorHandle;
                    }
                });
            if (!def_ret.isOk() || chosen_handle < 0) {
                ALOGW("HIDL ISensorManager: neither OEM ALS 33171111 nor LIGHT sensor found");
                disconnectLocked();
                return false;
            }
        }

        event_cb_ = new EventCb();
        Result q_res = Result::UNKNOWN_ERROR;
        auto q_ret = manager_->createEventQueue(
            event_cb_, [&](const sp<IEventQueue>& q, Result res) {
                q_res = res;
                queue_ = q;
            });
        if (!q_ret.isOk() || q_res != Result::OK || !queue_) {
            ALOGW("HIDL ISensorManager::createEventQueue failed (res=%d)", static_cast<int>(q_res));
            disconnectLocked();
            return false;
        }

        sensor_handle_ = chosen_handle;
        sensor_enabled_ = false;
        if (desired_enabled_) {
            auto en_ret = queue_->enableSensor(chosen_handle, kSamplingPeriodUs, 0);
            if (!en_ret.isOk() || en_ret != Result::OK) {
                ALOGW("HIDL IEventQueue::enableSensor(handle=%d) failed", chosen_handle);
                disconnectLocked();
                return false;
            }
            sensor_enabled_ = true;
        }

        need_reconnect_ = false;
        ALOGI("HIDL ISensorManager connected: kind=%s handle=%d period_us=%d enabled=%d",
              chosen_kind, sensor_handle_, kSamplingPeriodUs, sensor_enabled_ ? 1 : 0);
        return true;
    }

    void disconnectLocked() {
        if (queue_ && sensor_handle_ >= 0 && sensor_enabled_) {
            queue_->disableSensor(sensor_handle_);
        }
        sensor_enabled_ = false;
        queue_.clear();
        if (manager_ && death_cb_) {
            manager_->unlinkToDeath(death_cb_);
        }
        death_cb_.clear();
        event_cb_.clear();
        manager_.clear();
        sensor_handle_ = -1;
    }

    // Zero idle wakeups: sleeps indefinitely with wait() when connected; uses bounded backoff
    // wait_for() strictly while reconnect retries are pending.
    void loop() {
        uint64_t backoff_ms = kBackoffMinMs;
        while (!stop_flag_.load()) {
            {
                std::unique_lock<std::mutex> lock(mu_);
                if (!need_reconnect_) {
                    backoff_ms = kBackoffMinMs;
                    cv_.wait(lock, [this]() {
                        return stop_flag_.load() || need_reconnect_;
                    });
                    if (stop_flag_.load()) break;
                }
            }

            bool ok = false;
            {
                std::lock_guard<std::mutex> lock(mu_);
                if (!need_reconnect_) continue;
                ok = connectLocked();
            }
            if (ok) {
                backoff_ms = kBackoffMinMs;
                continue;
            }

            ALOGW("HIDL ISensorManager reconnect failed; next retry in %llu ms",
                  static_cast<unsigned long long>(backoff_ms));
            std::unique_lock<std::mutex> lock(mu_);
            cv_.wait_for(lock, std::chrono::milliseconds(backoff_ms),
                         [this]() { return stop_flag_.load() || !need_reconnect_; });
            backoff_ms = std::min(backoff_ms * 2, kBackoffMaxMs);
        }
    }

    std::mutex mu_;
    std::condition_variable cv_;
    std::atomic<bool> stop_flag_{false};
    bool running_ = false;
    bool need_reconnect_ = false;
    bool desired_enabled_ = true;
    bool sensor_enabled_ = false;
    int32_t sensor_handle_ = -1;
    sp<ISensorManager> manager_;
    sp<IEventQueue> queue_;
    sp<EventCb> event_cb_;
    sp<DeathCb> death_cb_;
    std::thread worker_;
};

}  // namespace

extern "C" {

int32_t cit_hidl_sensors_start(void) {
    return HidlSensorBridge::instance().start();
}

void cit_hidl_sensors_set_enabled(bool enabled) {
    HidlSensorBridge::instance().setEnabled(enabled);
}

void cit_hidl_sensors_stop(void) {
    HidlSensorBridge::instance().stop();
}

}  // extern "C"

#else  // Host stub build (`clang++ -fsyntax-only` without Android HIDL headers)

namespace {

std::atomic<bool> g_hidl_sensors_active{false};

}  // namespace

extern "C" {

int32_t cit_hidl_sensors_start(void) {
    g_hidl_sensors_active.store(true);
    return 0;
}

void cit_hidl_sensors_set_enabled(bool enabled) {
    g_hidl_sensors_active.store(enabled);
}

void cit_hidl_sensors_stop(void) {
    g_hidl_sensors_active.store(false);
}

}  // extern "C"

#endif
