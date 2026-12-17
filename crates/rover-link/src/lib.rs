#![no_std]
//! What the rover and the browser say to each other, without any I/O, so the
//! firmware and the PC mock share it. The other end of the protocol is
//! `page.html`; change the two together.
//!
//! A server serves [`PAGE`], answers the upgrade from [`http::parse`], then
//! feeds received bytes to a [`ws::Receiver`] and asks a [`SendWindow`]
//! whether the newest frame may go out.

mod adaptive;
mod gap;
pub mod http;
pub mod message;
mod recovery;
mod window;
pub mod ws;

pub use adaptive::AdaptiveQuality;
pub use gap::{Gap, GapWatch, Moment};
pub use message::{
    ClientMessage, DRIVE_MAX, FrameInfo, FrameSize, Quality, ServerMessage, Setting, Settings,
    Status,
};
pub use recovery::Recovery;
pub use window::SendWindow;

/// The viewer: one HTML file that loads nothing else.
pub const PAGE: &str = include_str!("page.html");

/// [`PAGE`], compressed with gzip at build time.
pub const PAGE_GZIP: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/page.html.gz"));

/// Frames on their way to one browser at most. Two keep the link busy while
/// an acknowledgement travels back; more would only add latency.
pub const WINDOW: usize = 2;

/// How often the server sends [`ServerMessage::Status`].
pub const STATUS_INTERVAL_MS: u32 = 1000;

/// The page pings every second. A server drops a client that has sent
/// nothing for this long.
pub const CLIENT_SILENCE_MS: u32 = 5000;

/// How often the page repeats a non-zero [`ClientMessage::Drive`] while a
/// control is held.
pub const DRIVE_REPEAT_MS: u32 = 120;

/// Longest time the wheels keep turning without a fresh
/// [`ClientMessage::Drive`].
pub const DRIVE_DEADMAN_MS: u32 = 500;

const _: () = assert!(DRIVE_REPEAT_MS < DRIVE_DEADMAN_MS);
