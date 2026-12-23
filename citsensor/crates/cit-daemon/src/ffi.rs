// SPDX-License-Identifier: Apache-2.0
//! Encapsulated FFI boundary to `libcit_bridge.a` (DisplayConfig/Gralloc/HIDL).
//! On host builds (`not(android_soong)`), provides safe no-op stubs so `cargo test`
//! runs cleanly without Android QTI libraries.

#[cfg(android_soong)]
extern "C" {
    fn cit_bridge_init() -> i32;
    fn cit_bridge_submit_cwb(handle_id: u64) -> i32;
    fn cit_bridge_set_cwb_trigger(enabled: bool);
    fn cit_bridge_shutdown();
}

pub fn bridge_init() -> Result<(), i32> {
    #[cfg(android_soong)]
    {
        let rc = unsafe { cit_bridge_init() };
        if rc == 0 {
            Ok(())
        } else {
            Err(rc)
        }
    }
    #[cfg(not(android_soong))]
    {
        Ok(())
    }
}

pub fn bridge_submit_cwb(handle_id: u64) -> Result<(), i32> {
    #[cfg(android_soong)]
    {
        let rc = unsafe { cit_bridge_submit_cwb(handle_id) };
        if rc == 0 {
            Ok(())
        } else {
            Err(rc)
        }
    }
    #[cfg(not(android_soong))]
    {
        let _ = handle_id;
        Ok(())
    }
}

pub fn bridge_set_cwb_trigger(enabled: bool) {
    #[cfg(android_soong)]
    unsafe {
        cit_bridge_set_cwb_trigger(enabled);
    }
    #[cfg(not(android_soong))]
    {
        let _ = enabled;
    }
}

pub fn bridge_shutdown() {
    #[cfg(android_soong)]
    unsafe {
        cit_bridge_shutdown();
    }
}
