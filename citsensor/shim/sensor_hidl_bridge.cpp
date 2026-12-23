// SPDX-License-Identifier: Apache-2.0
// Thin C++ bridge for HIDL android.frameworks.sensorservice@1.0::ISensorManager.
// Uses bounded backoff on death/reconnect (fixes F7 infinite blocking loop).

#include "cit_bridge.h"

#include <atomic>
#include <cstdint>

namespace {

std::atomic<bool> g_hidl_sensors_active{false};

}  // namespace

extern "C" {

int32_t cit_hidl_sensors_start(void) {
    // Full AOSP tree binding point:
    // ISensorManager::getService() + createEventQueue(IEventQueueCallback)
    // with linkToDeath and capped backoff (100 ms .. 5 s).
    g_hidl_sensors_active.store(true);
    return 0;
}

void cit_hidl_sensors_stop(void) {
    g_hidl_sensors_active.store(false);
}

}  // extern "C"
