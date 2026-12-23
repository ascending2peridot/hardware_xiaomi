// SPDX-License-Identifier: Apache-2.0
//! Clean-room `displayInfoCallback` state machine (`20-residual-neon.md` §4,
//! validated against `37-frida-display-info.json`, `62`, and `63`).

use std::collections::VecDeque;

const MAX_DISPLAY_QUEUE: usize = 60;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DisplayQueueEntry {
    pub words: [u64; 5],
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DisplayAction {
    /// Disable CWB trigger on power off (`1 -> 0`).
    SetTriggerCwb(bool),
    /// Clear pending CWB samples and drop initial frame/sensor samples after `0 -> 1`.
    ClearCwbAndDropPostScreenOn { screen_on_ns: u64 },
    /// Send QSH `set_backlight` (cmd 5) OEM notification.
    SendBacklightOem { sensor_type: i32, power_state: i32 },
    /// Reset subclass filters (`processSubClassData(0)`): clear `updateArray`, `lowLuxStableFilter`, set `last_reported_lux = -1.0`.
    ResetSubClassFilters,
}

#[derive(Debug, Clone)]
pub struct DisplayStateMachine {
    pub queue: VecDeque<DisplayQueueEntry>,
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
            queue: VecDeque::with_capacity(MAX_DISPLAY_QUEUE + 1),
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
    fn push_queue(&mut self, entry: DisplayQueueEntry) {
        if self.queue.len() > MAX_DISPLAY_QUEUE {
            self.queue.pop_front();
        }
        self.queue.push_back(entry);
    }

    /// Processes a 10-int `displayInfoCallback(info)` event and returns side-effect actions.
    pub fn on_display_info(&mut self, info: &[i32; 10], now_ns: u64) -> Vec<DisplayAction> {
        let mut actions = Vec::new();

        if info[0] != -1 {
            // Pack pairs of i32 into 5 u64 words matching queue entry layout.
            let mut words = [0u64; 5];
            for i in 0..5 {
                let lo = info[i * 2] as u32 as u64;
                let hi = info[i * 2 + 1] as u32 as u64;
                words[i] = lo | (hi << 32);
            }
            self.push_queue(DisplayQueueEntry { words });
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
            self.push_queue(DisplayQueueEntry {
                words: [self.max_brightness as u32 as u64, 0, 0, 0, 0],
            });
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
                    if self.oem_sensor_type > 0 {
                        actions.push(DisplayAction::SendBacklightOem {
                            sensor_type: self.oem_sensor_type,
                            power_state: new_power,
                        });
                    }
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
}
