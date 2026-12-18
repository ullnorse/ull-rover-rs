//! Rover HTTP/1.1 routing (`/` viewer page and `/ws` WebSocket upgrade),
//! built on [`ull_esp_core::http`] and [`ull_esp_core::ws`].

use core::fmt;

pub use ull_esp_core::http::{
    AssetHeaders, BAD_REQUEST, FORBIDDEN, HttpError, NOT_FOUND, RequestHead, SERVICE_UNAVAILABLE,
    StaticAsset, parse_request_head,
};
pub use ull_esp_core::ws::{HandshakeError, UpgradeResponse, UpgradeResponse as Upgrade};

/// Where the page opens its WebSocket.
pub const SOCKET_PATH: &str = "/ws";

/// Request heads up to this size are enough for current browsers.
pub const MAX_HEAD: usize = 2048;

/// Static asset descriptor for [`PAGE`](crate::PAGE) and
/// [`PAGE_GZIP`](crate::PAGE_GZIP).
pub const PAGE_ASSET: StaticAsset<'static> =
    StaticAsset::new("text/html; charset=utf-8", crate::PAGE.as_bytes())
        .with_gzip(crate::PAGE_GZIP)
        .with_cache_control("no-store");

/// Routing decision for a rover HTTP request.
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
pub enum Request {
    /// [`PageHead`] and its [`body`](PageHead::body), then close.
    Page { gzip: bool },
    /// Write this `101 Switching Protocols` response, then speak WebSocket.
    Upgrade(Upgrade),
    /// Trigger an on-demand Xbox BLE scan (`POST /xbox/pair`).
    XboxPair,
    /// Query the rover's Xbox BLE connection state (`GET /xbox/status`).
    XboxStatus,
    /// Write this refusal (`400`, `403`, `404`, or `503`), then close.
    Refuse(&'static str),
}

/// Routes an already-parsed [`RequestHead`] to the viewer page, the WebSocket
/// upgrade, or a standard HTTP refusal.
#[must_use]
pub fn route(head: &RequestHead<'_>) -> Request {
    match (head.method, head.path) {
        ("GET", "/") => Request::Page {
            gzip: head.accepts_gzip(),
        },
        ("GET", SOCKET_PATH) => match ull_esp_core::ws::upgrade(head) {
            Ok(upgrade) => Request::Upgrade(upgrade),
            Err(err) => Request::Refuse(err.response()),
        },
        ("POST", "/xbox/pair") => Request::XboxPair,
        ("GET", "/xbox/status") => Request::XboxStatus,
        _ => Request::Refuse(NOT_FOUND),
    }
}

/// Parses what has arrived so far; `None` means read more. A caller whose
/// buffer of [`MAX_HEAD`] bytes is full closes the connection.
#[must_use]
pub fn parse(bytes: &[u8]) -> Option<Request> {
    match parse_request_head(bytes) {
        Ok(Some(head)) => Some(route(&head)),
        Ok(None) => None,
        Err(_) => Some(Request::Refuse(BAD_REQUEST)),
    }
}

/// The response head in front of [`PAGE`](crate::PAGE) or
/// [`PAGE_GZIP`](crate::PAGE_GZIP), backed by [`PAGE_ASSET`].
#[derive(Debug, Copy, Clone, Default, Eq, PartialEq)]
pub struct PageHead {
    pub gzip: bool,
}

impl PageHead {
    /// Matching [`AssetHeaders`] from [`PAGE_ASSET`].
    #[must_use]
    pub const fn headers(self) -> AssetHeaders<'static> {
        PAGE_ASSET.respond_gzip(self.gzip).0
    }

    /// The body matching this response head.
    #[must_use]
    pub const fn body(self) -> &'static [u8] {
        PAGE_ASSET.respond_gzip(self.gzip).1
    }

    /// Writes the formatted HTTP response head into `out`, returning the
    /// written prefix slice or `None` if `out` is too small.
    pub fn encode(self, out: &mut [u8]) -> Option<&[u8]> {
        self.headers().encode(out)
    }
}

impl fmt::Display for PageHead {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.headers().fmt(f)
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::string::{String, ToString};

    use super::*;

    const SAFARI: &str = "GET /ws HTTP/1.1\r\nHost: 192.168.4.1\r\nOrigin: http://192.168.4.1\r\n\
        Upgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Version: 13\r\n\
        Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n\r\n";

    #[test]
    fn upgrade_and_csrf_origin_validation() {
        let Some(Request::Upgrade(upgrade)) = parse(SAFARI.as_bytes()) else {
            panic!("refused");
        };
        let text = core::str::from_utf8(upgrade.as_bytes()).expect("ascii");
        assert!(text.starts_with("HTTP/1.1 101 "));
        assert!(text.ends_with("\r\nSec-WebSocket-Accept: s3pPLMBiTxaQ9kYGzzhZRbK+xOo=\r\n\r\n"));

        assert_eq!(parse(&SAFARI.as_bytes()[..SAFARI.len() - 1]), None);

        for origin in ["http://evil.example", "https://192.168.4.1", "null", ""] {
            let request = SAFARI.replace("http://192.168.4.1", origin);
            assert_eq!(parse(request.as_bytes()), Some(Request::Refuse(FORBIDDEN)));
        }
        let tool: String = SAFARI.replace("Origin: http://192.168.4.1\r\n", "");
        assert!(matches!(parse(tool.as_bytes()), Some(Request::Upgrade(_))));

        let incomplete = SAFARI.replace("Upgrade: websocket\r\n", "");
        assert_eq!(
            parse(incomplete.as_bytes()),
            Some(Request::Refuse(BAD_REQUEST))
        );
    }

    #[test]
    fn routes_and_page_asset_gzip_negotiation() {
        let get = |line: &str| parse(std::format!("{line}\r\n\r\n").as_bytes());
        assert_eq!(get("GET / HTTP/1.1"), Some(Request::Page { gzip: false }));
        assert_eq!(
            get("GET /?v=2 HTTP/1.1"),
            Some(Request::Page { gzip: false })
        );
        assert_eq!(
            get("GET / HTTP/1.1\r\nAccept-Encoding: br, gzip"),
            Some(Request::Page { gzip: true })
        );
        assert_eq!(
            get("GET / HTTP/1.1\r\nAccept-Encoding: gzip;q=0"),
            Some(Request::Page { gzip: false })
        );
        assert_eq!(
            get("GET /favicon.ico HTTP/1.1"),
            Some(Request::Refuse(NOT_FOUND))
        );
        assert_eq!(get("POST / HTTP/1.1"), Some(Request::Refuse(NOT_FOUND)));
        assert_eq!(get("POST /xbox/pair HTTP/1.1"), Some(Request::XboxPair));
        assert_eq!(get("GET /xbox/status HTTP/1.1"), Some(Request::XboxStatus));
        assert_eq!(get("GET /xbox/pair HTTP/1.1"), Some(Request::Refuse(NOT_FOUND)));
        assert_eq!(get("\x16\x03\x01"), Some(Request::Refuse(BAD_REQUEST)));

        let plain = PageHead { gzip: false }.to_string();
        assert!(plain.contains(&std::format!("Content-Length: {}\r\n", crate::PAGE.len())));
        assert!(!plain.contains("Content-Encoding: gzip"));

        let mut buf = [0u8; 256];
        let gz_wire = PageHead { gzip: true }.encode(&mut buf).expect("fits");
        assert_eq!(gz_wire, PageHead { gzip: true }.to_string().as_bytes());
        assert!(crate::PAGE_GZIP.len() < crate::PAGE.len() / 2);
        assert_eq!(&crate::PAGE_GZIP[..2], &[0x1f, 0x8b]);
        let trailer: [u8; 4] = crate::PAGE_GZIP[crate::PAGE_GZIP.len() - 4..]
            .try_into()
            .expect("gzip trailer");
        assert_eq!(u32::from_le_bytes(trailer) as usize, crate::PAGE.len());
    }
}
