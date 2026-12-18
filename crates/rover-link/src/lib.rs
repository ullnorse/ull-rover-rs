#![no_std]
//! What the rover and the browser say to each other, without any I/O, so the
//! firmware and the PC mock share it. The other end of the protocol is
//! `page.html`; change the two together.
//!
//! Generic HTTP/1.1 negotiation, RFC 6455 WebSocket framing, send-window flow
//! control, AIMD quality adaptation, gap diagnostics, and TCP tail-loss probing
//! come from [`ull_esp_core`]. This crate defines the rover's HTML UI
//! ([`PAGE_GZIP`], or [`PAGE`] when `plain-page` is enabled), binary wire
//! messages ([`message`]), and thin rover-specific [`http`] and [`ws`] wrappers.

pub mod http;
pub mod message;
pub mod ws;

pub use message::{
    ClientMessage, DRIVE_MAX, DecodeError, FrameInfo, FrameSize, STREAM_ABORTED, STREAM_VALID,
    ServerMessage, Setting, Settings, Status, XboxStatus, XboxTelemetry,
};
pub use ull_esp_core::net::Recovery;
pub use ull_esp_core::stream::{AdaptiveQuality, Gap, GapWatch, Moment, Quality, SendWindow};

/// The viewer: one HTML file that loads nothing else (available when `plain-page` is enabled).
#[cfg(feature = "plain-page")]
pub const PAGE: &str = include_str!("page.html");

/// The minified viewer page, compressed with gzip at build time.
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
