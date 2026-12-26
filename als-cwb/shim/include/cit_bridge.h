// SPDX-License-Identifier: Apache-2.0
// Minimal C ABI bridge strictly for Android/QTI DisplayConfig, Gralloc, HIDL SensorService,
// and our clean-room NDK AIDL server (`vendor.xiaomi.sensor.citsensorservice-V1-ndk`).
// Zero business logic, zero libqsh/libsnsapi/libmisight/hypsys dependencies.

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// `stride` is pixel stride (>= width, matching Android gralloc RGB_888 stride in pixels).
// Returns 0 on valid parse, < 0 on geometry/value validation failure (triggers ROI -> full fallback).
typedef int32_t (*cit_cwb_done_cb)(uint64_t handle_id,
                                   const uint8_t* rgb_data,
                                   uint32_t origin_x,
                                   uint32_t origin_y,
                                   uint32_t width,
                                   uint32_t height,
                                   uint32_t stride,
                                   uint64_t timestamp_ns,
                                   void* user_data);

typedef void (*cit_cwb_error_cb)(uint64_t handle_id, int32_t err_code, void* user_data);

typedef void (*cit_display_info_cb)(const int32_t info[10], uint64_t now_ns, void* user_data);

typedef void (*cit_sensor_sample_cb)(float ch0,
                                     float ch1,
                                     float ch2,
                                     float ch3,
                                     uint64_t timestamp_ns,
                                     void* user_data);

struct cit_bridge_callbacks {
    cit_cwb_done_cb on_cwb_done;
    cit_cwb_error_cb on_cwb_error;
    cit_display_info_cb on_display_info;
    cit_sensor_sample_cb on_sensor_sample;
    void* user_data;
};

int32_t cit_bridge_register_callbacks(const struct cit_bridge_callbacks* cbs);
void cit_bridge_set_roi(uint32_t x0, uint32_t y0, uint32_t width, uint32_t height);
int32_t cit_bridge_init(void);
size_t cit_bridge_get_cwb_handles(uint64_t* out_handles, size_t cap);
int32_t cit_bridge_submit_cwb(uint64_t handle_id);
void cit_bridge_set_cwb_trigger(bool enabled);
void cit_bridge_on_display_power(bool screen_on);
void cit_bridge_shutdown(void);

// Internal helper shared with `sensor_hidl_bridge.cpp`.
void cit_bridge_invoke_sensor_sample(float ch0,
                                     float ch1,
                                     float ch2,
                                     float ch3,
                                     uint64_t timestamp_ns);

int32_t cit_hidl_sensors_start(void);
void cit_hidl_sensors_set_enabled(bool enabled);
void cit_hidl_sensors_stop(void);

// Starts a 2-thread NDK Binder pool for inbound BnDisplayConfigCallback callbacks and blocks.
void cit_bridge_run_binder_loop(void);

#ifdef __cplusplus
}
#endif
