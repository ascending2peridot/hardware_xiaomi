// SPDX-License-Identifier: Apache-2.0
// Conditional fallback AIDL NDK bridge compiled ONLY if F0 Soong spike discovers that
// the target AOSP version's Rust AIDL backend cannot compile `inout float[]`/`inout char[]`
// with `@VintfStability`. Links against OUR clean-room `vendor.xiaomi.sensor.citsensorservice-V1-ndk`,
// NEVER the proprietary stub blob.

#ifdef CIT_USE_NDK_AIDL_FALLBACK

#include <aidl/vendor/xiaomi/sensor/citsensorservice/BnCitSensorService.h>
#include <android/binder_manager.h>
#include <android/binder_process.h>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

extern "C" {
int32_t cit_rs_init_hall_socket(bool enable);
int32_t cit_rs_get_hall_event(void);
int32_t cit_rs_calibrate(int32_t sensor_type, int32_t mode);
int32_t cit_rs_channel_calibrate(int32_t sensor_type, int32_t channel, float value);
int32_t cit_rs_get_config(int32_t sensor_type, float* data, size_t len, int32_t p1, int32_t p2);
int32_t cit_rs_set_config(int32_t sensor_type, int32_t param, float value);
int32_t cit_rs_selftest(int32_t sensor_type, int32_t mode);
int32_t cit_rs_collect_data(int32_t sensor_type);
int32_t cit_rs_trigger_cwb_dump(int32_t sensor_type, int32_t brightness, bool force);
void cit_rs_enable_log(bool enable);
int32_t cit_rs_get_calibrated(char* buf, size_t cap);
int32_t cit_rs_set_brightness(int32_t brightness);
int32_t cit_rs_set_array_config(int32_t sensor_type, float* data, size_t cap, int32_t len);
int32_t cit_rs_get_sensor_sn(int32_t sensor_type, char16_t* sn, size_t len);
int32_t cit_rs_get_reg_data(int32_t sensor_type);
void cit_rs_mis_check(void);
}

using aidl::vendor::xiaomi::sensor::citsensorservice::BnCitSensorService;
using ndk::ScopedAStatus;

namespace {

class CitSensorServiceFallback final : public BnCitSensorService {
  public:
    ScopedAStatus initHallSocket(bool enable, int32_t* out) override {
        *out = cit_rs_init_hall_socket(enable);
        return ScopedAStatus::ok();
    }
    ScopedAStatus getHallEvent(int32_t* out) override {
        *out = cit_rs_get_hall_event();
        return ScopedAStatus::ok();
    }
    ScopedAStatus calibrate(int32_t a, int32_t b, int32_t* out) override {
        *out = cit_rs_calibrate(a, b);
        return ScopedAStatus::ok();
    }
    ScopedAStatus channelCalibrate(int32_t a, int32_t b, float c, int32_t* out) override {
        *out = cit_rs_channel_calibrate(a, b, c);
        return ScopedAStatus::ok();
    }
    ScopedAStatus getConfig(int32_t a, std::vector<float>* b, int32_t c, int32_t d,
                            int32_t* out) override {
        *out = cit_rs_get_config(a, b->data(), b->size(), c, d);
        return ScopedAStatus::ok();
    }
    ScopedAStatus setConfig(int32_t a, int32_t b, float c, int32_t* out) override {
        *out = cit_rs_set_config(a, b, c);
        return ScopedAStatus::ok();
    }
    ScopedAStatus selftest(int32_t a, int32_t b, int32_t* out) override {
        *out = cit_rs_selftest(a, b);
        return ScopedAStatus::ok();
    }
    ScopedAStatus collectData(int32_t a, int32_t* out) override {
        *out = cit_rs_collect_data(a);
        return ScopedAStatus::ok();
    }
    ScopedAStatus triggerCwbDump(int32_t a, int32_t b, bool c, int32_t* out) override {
        *out = cit_rs_trigger_cwb_dump(a, b, c);
        return ScopedAStatus::ok();
    }
    ScopedAStatus enableCitSensorServiceLog(bool enable) override {
        cit_rs_enable_log(enable);
        return ScopedAStatus::ok();
    }
    ScopedAStatus getCalibrated(std::string* out) override {
        char buf[64]{};
        int32_t n = cit_rs_get_calibrated(buf, sizeof(buf));
        *out = (n > 0) ? std::string(buf, static_cast<size_t>(n)) : std::string("CHECK_HW");
        return ScopedAStatus::ok();
    }
    ScopedAStatus setBrightness(int32_t a, int32_t* out) override {
        *out = cit_rs_set_brightness(a);
        return ScopedAStatus::ok();
    }
    ScopedAStatus setArrayConfig(int32_t a, std::vector<float>* b, int32_t c,
                                 int32_t* out) override {
        *out = cit_rs_set_array_config(a, b->data(), b->size(), c);
        return ScopedAStatus::ok();
    }
    ScopedAStatus getSensorSn(int32_t a, std::vector<char16_t>* b, int32_t* out) override {
        *out = cit_rs_get_sensor_sn(a, b->data(), b->size());
        return ScopedAStatus::ok();
    }
    ScopedAStatus getRegData(int32_t a, int32_t* out) override {
        *out = cit_rs_get_reg_data(a);
        return ScopedAStatus::ok();
    }
    ScopedAStatus misCheck() override {
        cit_rs_mis_check();
        return ScopedAStatus::ok();
    }
};

}  // namespace

extern "C" int32_t cit_aidl_ndk_fallback_run(void) {
    ABinderProcess_setThreadPoolMaxThreadCount(5);
    ABinderProcess_startThreadPool();
    auto svc = ndk::SharedRefBase::make<CitSensorServiceFallback>();
    const std::string instance = std::string(BnCitSensorService::descriptor) + "/default";
    binder_status_t st = AServiceManager_addService(svc->asBinder().get(), instance.c_str());
    if (st != STATUS_OK) {
        return static_cast<int32_t>(st);
    }
    ABinderProcess_joinThreadPool();
    return 0;
}

#endif  // CIT_USE_NDK_AIDL_FALLBACK
