// SPDX-License-Identifier: Apache-2.0
//! Q-04 mitigation: strict in-flight CWB buffer ownership tracker.
//! Prevents resubmitting any gralloc handle that is still queued in SDM/composer
//! (`80`/`81-q04-rootcause.txt`) and provides clean recovery on `onCwbError` and `display_off`.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SlotState {
    Idle,
    InFlight,
    Ready,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CwbSlot {
    pub handle_id: u64,
    pub state: SlotState,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CwbAcquireError {
    NoIdleSlot,
    DisplayOff,
    BackoffActive,
}

#[derive(Debug, Clone)]
pub struct CwbTracker {
    slots: Vec<CwbSlot>,
    next_cursor: usize,
    display_on: bool,
    consecutive_errors: u32,
    backoff_until_ns: u64,
    total_submitted: u64,
    total_completed: u64,
    total_errors: u64,
}

impl CwbTracker {
    /// Creates a double-buffered (or N-slot) tracker with unique handle IDs.
    pub fn new(handle_ids: &[u64]) -> Self {
        assert!(!handle_ids.is_empty(), "CwbTracker requires at least 1 buffer");
        let slots = handle_ids
            .iter()
            .map(|&handle_id| CwbSlot {
                handle_id,
                state: SlotState::Idle,
            })
            .collect();
        Self {
            slots,
            next_cursor: 0,
            display_on: true,
            consecutive_errors: 0,
            backoff_until_ns: 0,
            total_submitted: 0,
            total_completed: 0,
            total_errors: 0,
        }
    }

    pub fn set_display_power(&mut self, on: bool) {
        self.display_on = on;
        if !on {
            // SDM tears down CWB queue on PowerOff (`63-logcat-display-real.txt` L34-36).
            for slot in &mut self.slots {
                slot.state = SlotState::Idle;
            }
            self.consecutive_errors = 0;
            self.backoff_until_ns = 0;
        }
    }

    /// Acquires an `Idle` slot and transitions it atomically to `InFlight`.
    /// Never returns a handle that is already `InFlight` or `Ready` (Q-04 invariant).
    pub fn acquire_for_submit(&mut self, now_ns: u64) -> Result<(usize, u64), CwbAcquireError> {
        if !self.display_on {
            return Err(CwbAcquireError::DisplayOff);
        }
        if now_ns < self.backoff_until_ns {
            return Err(CwbAcquireError::BackoffActive);
        }
        let n = self.slots.len();
        for offset in 0..n {
            let idx = (self.next_cursor + offset) % n;
            if self.slots[idx].state == SlotState::Idle {
                self.slots[idx].state = SlotState::InFlight;
                self.next_cursor = (idx + 1) % n;
                self.total_submitted += 1;
                return Ok((idx, self.slots[idx].handle_id));
            }
        }
        Err(CwbAcquireError::NoIdleSlot)
    }

    /// Marks an `InFlight` handle as `Ready` when `NotifyCWBBufferDone` arrives.
    pub fn on_cwb_done(&mut self, handle_id: u64) -> Option<usize> {
        let idx = self
            .slots
            .iter()
            .position(|s| s.handle_id == handle_id && s.state == SlotState::InFlight)?;
        self.slots[idx].state = SlotState::Ready;
        self.consecutive_errors = 0;
        self.backoff_until_ns = 0;
        self.total_completed += 1;
        Some(idx)
    }

    /// Releases a `Ready` slot back to `Idle` after `parseRgbData` finishes reading it.
    pub fn release_after_parse(&mut self, slot_idx: usize) -> bool {
        if let Some(slot) = self.slots.get_mut(slot_idx) {
            if slot.state == SlotState::Ready {
                slot.state = SlotState::Idle;
                return true;
            }
        }
        false
    }

    /// Handles `onCwbError`: releases the failed `InFlight` handle (if known) and applies
    /// bounded exponential backoff (50 ms .. 800 ms) so SDM is not flooded.
    pub fn on_cwb_error(&mut self, handle_id: Option<u64>, now_ns: u64) {
        self.total_errors += 1;
        self.consecutive_errors = self.consecutive_errors.saturating_add(1);
        if let Some(hid) = handle_id {
            if let Some(slot) = self
                .slots
                .iter_mut()
                .find(|s| s.handle_id == hid && s.state == SlotState::InFlight)
            {
                slot.state = SlotState::Idle;
            }
        } else {
            for slot in &mut self.slots {
                if slot.state == SlotState::InFlight {
                    slot.state = SlotState::Idle;
                }
            }
        }
        let shift = self.consecutive_errors.saturating_sub(1).min(4);
        let backoff_ms = 50u64 << shift; // 50, 100, 200, 400, 800 ms
        self.backoff_until_ns = now_ns.saturating_add(backoff_ms * 1_000_000);
    }

    pub fn in_flight_count(&self) -> usize {
        self.slots.iter().filter(|s| s.state == SlotState::InFlight).count()
    }

    pub fn stats(&self) -> (u64, u64, u64) {
        (self.total_submitted, self.total_completed, self.total_errors)
    }
}
