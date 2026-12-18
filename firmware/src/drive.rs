//! Motor control and its deadman timer: one task owns [`Motors`], applies the
//! driving viewer's commands and stops the wheels when commands stop coming or
//! that viewer leaves.

use core::cell::Cell;

use embassy_executor::Spawner;
use embassy_futures::select::select;
use embassy_sync::blocking_mutex::CriticalSectionMutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer};
use esp_hal::peripherals::{GPIO12, GPIO13, GPIO14, GPIO15, MCPWM0};
use rover_drive::{DEFAULT_SLEW_TICK_MS, Drive, DriveTuning, SlewLimiter};
use rover_link::DRIVE_DEADMAN_MS;
use ull_esp_platform::watchdog::Pulse;

use crate::StartError;
use crate::motors::Motors;

/// Watchdog heartbeat beaten by the motor task on Core 1.
pub static PULSE: Pulse = Pulse::new("drive");

const DEADMAN: Duration = Duration::from_millis(DRIVE_DEADMAN_MS as u64);
const SLEW_TICK: Duration = Duration::from_millis(DEFAULT_SLEW_TICK_MS);
const PULSE_STEP: Duration = Duration::from_secs(4);
const PULSE_BUDGET: Duration = Duration::from_secs(12);

#[derive(Copy, Clone)]
enum Stop {
    Command,
    Disconnected,
    #[cfg_attr(not(feature = "xbox-ble"), allow(dead_code))]
    Estop,
}

#[derive(Copy, Clone, Default)]
struct State {
    /// Who holds the wheel while moving, at what speeds, and until when.
    active: Option<(usize, Drive, Instant)>,
    /// Why the last stop was asked for, until the task logs it.
    stopped: Option<(usize, Stop)>,
    /// Viewer currently holding a latched emergency stop (e.g. Xbox `B`).
    estop_owner: Option<usize>,
}

static STATE: CriticalSectionMutex<Cell<State>> = CriticalSectionMutex::new(Cell::new(State {
    active: None,
    stopped: None,
    estop_owner: None,
}));
static CHANGED: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// Configures `MCPWM0` with all motor pins low, arms [`PULSE`], and spawns the motor task.
pub fn start(
    spawner: Spawner,
    mcpwm: MCPWM0<'static>,
    left_forward: GPIO14<'static>,
    left_reverse: GPIO15<'static>,
    right_forward: GPIO13<'static>,
    right_reverse: GPIO12<'static>,
) -> Result<(), StartError> {
    let mut motors = Motors::new(
        mcpwm,
        left_forward,
        left_reverse,
        right_forward,
        right_reverse,
    )
    .map_err(|_| StartError::Motors)?;
    motors.set(Drive::STOP);
    PULSE.beat_within(PULSE_BUDGET);
    spawner.spawn(task(motors).map_err(|_| StartError::Task("drive"))?);
    Ok(())
}

/// Posts a drive command from `viewer`. `(0, 0)` from any viewer stops at once;
/// non-zero commands belong to one active viewer at a time and are rejected
/// while an emergency stop is latched.
pub fn set(viewer: usize, throttle: i16, turn: i16) {
    let drive = Drive::mix(throttle, turn);
    let wake = STATE.lock(|cell| {
        let mut state = cell.get();
        if drive == Drive::STOP {
            if state.active.is_none() {
                return false;
            }
            state.active = None;
            state.stopped = Some((viewer, Stop::Command));
            cell.set(state);
            return true;
        }
        if state.estop_owner.is_some() {
            return false;
        }
        let now = Instant::now();
        if let Some((owner, _, until)) = state.active
            && owner != viewer
            && now < until
        {
            return false;
        }
        state.active = Some((viewer, drive, now + DEADMAN));
        state.stopped = None;
        cell.set(state);
        true
    });
    if wake {
        CHANGED.signal(());
    }
}

/// Latches or clears a per-viewer emergency stop. While active, motors stay
/// stopped and non-zero [`set`] calls from any viewer are rejected.
#[cfg_attr(not(feature = "xbox-ble"), allow(dead_code))]
pub fn estop(viewer: usize, active: bool) {
    let wake = STATE.lock(|cell| {
        let mut state = cell.get();
        if active {
            let changed = state.estop_owner != Some(viewer) || state.active.is_some();
            state.estop_owner = Some(viewer);
            if let Some((owner, _, _)) = state.active.take() {
                state.stopped = Some((owner, Stop::Estop));
            }
            if changed {
                cell.set(state);
            }
            return changed;
        }
        if state.estop_owner == Some(viewer) {
            state.estop_owner = None;
            cell.set(state);
            return true;
        }
        false
    });
    if wake {
        CHANGED.signal(());
    }
}

/// Releases `viewer` on disconnect, clearing any E-stop it held and stopping
/// the motors if it was driving.
pub fn release(viewer: usize) {
    let wake = STATE.lock(|cell| {
        let mut state = cell.get();
        let mut changed = false;
        if state.estop_owner == Some(viewer) {
            state.estop_owner = None;
            changed = true;
        }
        if let Some((owner, _, _)) = state.active
            && owner == viewer
        {
            state.active = None;
            state.stopped = Some((viewer, Stop::Disconnected));
            changed = true;
        }
        if changed {
            cell.set(state);
        }
        changed
    });
    if wake {
        CHANGED.signal(());
    }
}

/// Immediately stops Wi-Fi HTTP/WS viewers (`owner < server::WORKERS`),
/// leaving non-Wi-Fi drivers (such as Xbox BLE) active.
pub fn stop_wifi() {
    let wake = STATE.lock(|cell| {
        let mut state = cell.get();
        let mut changed = false;
        if let Some(owner) = state.estop_owner
            && owner < crate::server::WORKERS
        {
            state.estop_owner = None;
            changed = true;
        }
        if let Some((owner, _, _)) = state.active
            && owner < crate::server::WORKERS
        {
            state.active = None;
            state.stopped = Some((owner, Stop::Disconnected));
            changed = true;
        }
        if changed {
            cell.set(state);
        }
        changed
    });
    if wake {
        CHANGED.signal(());
    }
}

/// Immediately stops the motors regardless of which viewer holds control.
#[allow(dead_code)]
pub fn stop_all() {
    let wake = STATE.lock(|cell| {
        let mut state = cell.get();
        let mut changed = state.estop_owner.take().is_some();
        if let Some((owner, _, _)) = state.active.take() {
            state.stopped = Some((owner, Stop::Disconnected));
            changed = true;
        }
        if changed {
            cell.set(state);
        }
        changed
    });
    if wake {
        CHANGED.signal(());
    }
}

#[embassy_executor::task]
async fn task(mut motors: Motors) {
    let tuning = DriveTuning::DEFAULT;
    let mut slew = SlewLimiter::from_tuning(tuning);
    let mut applied = Drive::STOP;
    let mut driver = None;
    let mut next_step_at: Option<Instant> = None;
    loop {
        PULSE.beat_within(PULSE_BUDGET);
        let now = Instant::now();
        let mut timed_out = None;
        let (target, stop_note, wake) = STATE.lock(|cell| {
            let mut state = cell.get();
            if let Some((owner, _, until)) = state.active
                && now >= until
            {
                state.active = None;
                state.stopped = None;
                cell.set(state);
                timed_out = Some(owner);
            }
            match state.active {
                Some((owner, drive, until)) => (Some((owner, drive)), None, Some(until)),
                None => {
                    let note = state.stopped.take();
                    cell.set(state);
                    (None, note, None)
                }
            }
        });

        let mut step_deadline = None;
        match target {
            Some((owner, raw_drive)) => {
                let floored = tuning.apply_floor(raw_drive);
                let advance_ramp = next_step_at.is_none_or(|at| now >= at);
                let next = slew.step_with_tick(floored, advance_ramp);
                if next != applied {
                    motors.set(next);
                }
                if applied == Drive::STOP || driver != Some(owner) {
                    log::debug!(
                        "viewer {owner}: drive left {}, right {}",
                        floored.left(),
                        floored.right()
                    );
                }
                let reversed_to_zero = (applied.left() != 0
                    && next.left() == 0
                    && floored.left() != 0)
                    || (applied.right() != 0 && next.right() == 0 && floored.right() != 0);
                applied = next;
                driver = Some(owner);
                if next != floored {
                    let at = if reversed_to_zero {
                        now + SLEW_TICK
                    } else {
                        match next_step_at {
                            Some(t) if now < t => t,
                            Some(t) => {
                                let candidate = t + SLEW_TICK;
                                if candidate > now {
                                    candidate
                                } else {
                                    now + SLEW_TICK
                                }
                            }
                            None => now + SLEW_TICK,
                        }
                    };
                    next_step_at = Some(at);
                    step_deadline = Some(at);
                } else {
                    next_step_at = None;
                }
            }
            None => {
                slew.reset();
                next_step_at = None;
                if applied != Drive::STOP {
                    motors.set(Drive::STOP);
                    applied = Drive::STOP;
                    if let Some(owner) = timed_out {
                        log::warn!(
                            "viewer {owner}: drive stopped, no command for {DRIVE_DEADMAN_MS} ms"
                        );
                    } else if let Some((who, stop)) = stop_note {
                        match stop {
                            Stop::Command => log::debug!("viewer {who}: drive stopped"),
                            Stop::Disconnected => {
                                log::debug!("viewer {who}: disconnected, drive stopped");
                            }
                            Stop::Estop => log::warn!("viewer {who}: emergency stop"),
                        }
                    }
                }
                driver = None;
            }
        }

        let heartbeat = Instant::now() + PULSE_STEP;
        let deadline = [Some(heartbeat), wake, step_deadline]
            .into_iter()
            .flatten()
            .min()
            .unwrap_or(heartbeat);
        let _ = select(CHANGED.wait(), Timer::at(deadline)).await;
    }
}
