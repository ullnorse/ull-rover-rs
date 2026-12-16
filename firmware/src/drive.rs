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
use rover_drive::Drive;
use rover_link::DRIVE_DEADMAN_MS;

use crate::StartError;
use crate::motors::Motors;

const DEADMAN: Duration = Duration::from_millis(DRIVE_DEADMAN_MS as u64);

#[derive(Copy, Clone)]
enum Stop {
    Command,
    Disconnected,
}

#[derive(Copy, Clone, Default)]
struct State {
    /// Who holds the wheel while moving, at what speeds, and until when.
    active: Option<(usize, Drive, Instant)>,
    /// Why the last stop was asked for, until the task logs it.
    stopped: Option<(usize, Stop)>,
}

static STATE: CriticalSectionMutex<Cell<State>> = CriticalSectionMutex::new(Cell::new(State {
    active: None,
    stopped: None,
}));
static CHANGED: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// Configures MCPWM0 with all motor pins low and spawns the motor task.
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
    spawner.spawn(task(motors).map_err(|_| StartError::Task("drive"))?);
    Ok(())
}

/// Posts a drive command from `viewer`. `(0, 0)` from any viewer stops at once;
/// non-zero commands belong to one active viewer at a time.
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

/// Releases `viewer` on disconnect, stopping the motors if it was driving.
pub fn release(viewer: usize) {
    let wake = STATE.lock(|cell| {
        let mut state = cell.get();
        if let Some((owner, _, _)) = state.active
            && owner == viewer
        {
            state.active = None;
            state.stopped = Some((viewer, Stop::Disconnected));
            cell.set(state);
            return true;
        }
        false
    });
    if wake {
        CHANGED.signal(());
    }
}

#[embassy_executor::task]
async fn task(mut motors: Motors) {
    let mut applied = Drive::STOP;
    let mut driver = None;
    loop {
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

        match target {
            Some((owner, drive)) => {
                if drive != applied {
                    motors.set(drive);
                }
                if applied == Drive::STOP || driver != Some(owner) {
                    log::info!(
                        "viewer {owner}: drive left {}, right {}",
                        drive.left(),
                        drive.right()
                    );
                }
                applied = drive;
                driver = Some(owner);
            }
            None => {
                if applied != Drive::STOP {
                    motors.set(Drive::STOP);
                    applied = Drive::STOP;
                    if let Some(owner) = timed_out {
                        log::warn!(
                            "viewer {owner}: drive stopped, no command for {DRIVE_DEADMAN_MS} ms"
                        );
                    } else if let Some((who, stop)) = stop_note {
                        match stop {
                            Stop::Command => log::info!("viewer {who}: drive stopped"),
                            Stop::Disconnected => {
                                log::info!("viewer {who}: disconnected, drive stopped");
                            }
                        }
                    }
                }
                driver = None;
            }
        }

        match wake {
            Some(until) => {
                let _ = select(CHANGED.wait(), Timer::at(until)).await;
            }
            None => CHANGED.wait().await,
        }
    }
}
