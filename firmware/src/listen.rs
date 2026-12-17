//! Several sockets on one port.
//!
//! smoltcp 0.13 gives a segment to the first socket, in the order they were
//! created, that accepts it, and a listening socket accepts any SYN. A
//! listener created before a socket in the middle of a handshake would
//! therefore steal that client's repeated SYN. So idle sockets start to
//! listen in ascending order and only above every handshake in progress, and
//! a listener steps back when a lower socket becomes idle. That also hands
//! new connections to the lower-numbered internal-SRAM sockets in `server`
//! before the PSRAM overflow sockets.

use embassy_futures::select::{Either, select};
use embassy_net::tcp::{State, TcpSocket};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::watch::Watch;
use embassy_time::{Duration, Timer, with_timeout};

use crate::server::WORKERS;

/// Longest wait for the rest of a handshake. Until it ends the sockets below
/// do not listen.
const HANDSHAKE: Duration = Duration::from_secs(10);

/// One bit per socket.
#[derive(Copy, Clone)]
struct Sockets {
    /// Listening or in a handshake.
    accepting: u32,
    /// In a handshake; also in `accepting`.
    handshaking: u32,
    /// Idle, waiting to listen.
    waiting: u32,
}

static SOCKETS: Watch<CriticalSectionRawMutex, Sockets, WORKERS> = Watch::new_with(Sockets {
    accepting: 0,
    handshaking: 0,
    waiting: 0,
});

impl Sockets {
    /// The waiting sockets above every handshake.
    const fn ready(self) -> u32 {
        // WORKERS < 32, so the shift stays in range.
        let above = u32::BITS - self.handshaking.leading_zeros();
        self.waiting & (u32::MAX << above)
    }

    const fn lower_is_ready(self, index: usize) -> bool {
        self.ready() & ((1 << index) - 1) != 0
    }

    const fn may_listen(self, index: usize) -> bool {
        self.accepting >> index == 0
            && self.ready() & (1 << index) != 0
            && !self.lower_is_ready(index)
    }
}

const _: () = assert!(WORKERS < 32);

fn update(change: impl Fn(&mut Sockets)) {
    SOCKETS.sender().send_modify(|sockets| {
        if let Some(sockets) = sockets {
            change(sockets);
        }
    });
}

/// Waits until a client has connected to socket number `index`.
pub async fn accept(socket: &mut TcpSocket<'_>, index: usize, port: u16) {
    let bit = 1 << index;
    let mut sockets = SOCKETS.receiver().expect("one receiver per socket");
    loop {
        update(|s| s.waiting |= bit);
        sockets.get_and(|s| s.may_listen(index)).await;
        update(|s| {
            s.waiting &= !bit;
            s.accepting |= bit;
        });
        // Counts from the first segment of a client, not while listening.
        socket.set_timeout(Some(HANDSHAKE));
        let step_back = sockets.get_and(|s| s.lower_is_ready(index));
        if let Either::Second(_) = select(socket.accept(port), step_back).await {
            match socket.state() {
                // Nobody there yet, so this sends nothing.
                State::Listen => socket.close(),
                State::SynReceived => {
                    update(|s| s.handshaking |= bit);
                    let _ = with_timeout(HANDSHAKE, async {
                        while socket.state() == State::SynReceived {
                            Timer::after_millis(20).await;
                        }
                    })
                    .await;
                }
                _ => {}
            }
        }
        update(|s| {
            s.accepting &= !bit;
            s.handshaking &= !bit;
        });
        if socket.may_send() {
            return;
        }
        if socket.state() != State::Closed {
            socket.abort();
        }
    }
}
