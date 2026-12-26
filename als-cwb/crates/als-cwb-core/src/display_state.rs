// SPDX-License-Identifier: Apache-2.0
//! Clean-room `displayInfoCallback` state machine (`20-residual-neon.md` §4,
//! validated against `37-frida-display-info.json`, `62`, and `63`).

pub const POST_SCREEN_ON_DROP_NS: u64 = 250_000_000;

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DisplayAction {
    /// Disable CWB trigger on power off (`1 -> 0`).
    SetTriggerCwb(bool),
    /// Clear pending CWB samples and drop initial frame/sensor samples after `0 -> 1`.
    ClearCwbAndDropPostScreenOn { screen_on_ns: u64 },
    /// Send QSH `set_backlight` (cmd 5) OEM notification on both `0 -> 1` and `1 -> 0`.
    SendBacklightOem { sensor_type: i32, power_state: i32 },
    /// Reset subclass filters (`processSubClassData(0)`): clear `updateArray`, `lowLuxStableFilter`, set `last_reported_lux = -1.0`.
    ResetSubClassFilters,
}

#[derive(Debug, Clone)]
pub struct DisplayStateMachine {
    pub last_info0: i32,      // +0x504
    pub power_state: i32,     // +0x508
    pub current_br: i32,      // +0x530
    pub screen_on_ns: u64,    // +0x540
    pub flatmode: i32,        // +0x56c
    pub max_brightness: i32,  // +0x57c
    pub oem_sensor_type: i32, // +0x28c
    pub drop_next_cwb_frame: bool,
}

impl Default for DisplayStateMachine {
    fn default() -> Self {
        Self {
            last_info0: 0,
            power_state: 0,
            current_br: 0,
            screen_on_ns: 0,
            flatmode: 0,
            max_brightness: 2047,
            oem_sensor_type: 33171111,
            drop_next_cwb_frame: false,
        }
    }
}

impl DisplayStateMachine {
    /// Processes a 10-int `displayInfoCallback(info)` event and returns side-effect actions.
    pub fn on_display_info(&mut self, info: &[i32; 10], now_ns: u64) -> Vec<DisplayAction> {
        let mut actions = Vec::with_capacity(2);

        if info[0] != -1 {
            if info[0] != 0 && self.last_info0 == 0 {
                actions.push(DisplayAction::ResetSubClassFilters);
            }
            self.last_info0 = info[0];
            return actions;
        }

        // info[0] == -1 control fields
        if info[2] != -1 {
            self.current_br = info[2];
        } else if info[3] == 1 {
            // Snapshot request (no-op in clean-room; brightness is tracked directly).
        } else if info[5] != -1 {
            let new_power = info[5];
            if new_power != self.power_state {
                let prev = self.power_state;
                if new_power == 0 {
                    self.drop_next_cwb_frame = false;
                    actions.push(DisplayAction::SetTriggerCwb(false));
                } else if prev == 0 && new_power == 1 {
                    self.screen_on_ns = now_ns;
                    self.drop_next_cwb_frame = true;
                    actions.push(DisplayAction::ClearCwbAndDropPostScreenOn {
                        screen_on_ns: now_ns,
                    });
                }
                // Matches stock `35-ghidra-displayInfoCallback.c` L95-170:
                // send `set_backlight(new_power)` on BOTH `0 -> 1` and `1 -> 0` so ADSP
                // knows the display is OFF and stops high-rate under-OLED compensation.
                if self.oem_sensor_type > 0 {
                    actions.push(DisplayAction::SendBacklightOem {
                        sensor_type: self.oem_sensor_type,
                        power_state: new_power,
                    });
                }
                self.power_state = new_power;
            }
        } else if info[6] != -1 {
            self.flatmode = info[6];
        }

        actions
    }

    /// Consumes the post-`screen_on` single-frame drop flag (`63-logcat-display-real.txt`).
    pub fn should_drop_cwb_frame(&mut self) -> bool {
        if self.drop_next_cwb_frame {
            self.drop_next_cwb_frame = false;
            true
        } else {
            false
        }
    }

    /// Drops CWB frames during the 250 ms post-`screen_on` fade-in window (`0xae21c`)
    /// or while the explicit single-frame drop flag is armed.
    pub fn should_drop_cwb_frame_at(&mut self, now_ns: u64) -> bool {
        if self.drop_next_cwb_frame {
            self.drop_next_cwb_frame = false;
            return true;
        }
        self.power_state == 1
            && self.screen_on_ns > 0
            && now_ns >= self.screen_on_ns
            && now_ns.saturating_sub(self.screen_on_ns) < POST_SCREEN_ON_DROP_NS
    }
}
