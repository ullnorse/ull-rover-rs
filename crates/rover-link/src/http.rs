//! The two things a browser asks for: the page, and the upgrade to a
//! WebSocket.

use sha1_smol::Sha1;

/// Where the page opens its WebSocket.
pub const SOCKET_PATH: &str = "/ws";

/// Request heads up to this size are enough for current browsers.
pub const MAX_HEAD: usize = 2048;

/// What to answer.
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
pub enum Request {
    /// [`PageHead`] and its [`body`](PageHead::body), then close.
    Page { gzip: bool },
    /// Write this, then speak WebSocket.
    Upgrade(Upgrade),
    /// Write this, then close.
    Refuse(&'static str),
}

const BAD_REQUEST: &str =
    "HTTP/1.1 400 Bad Request\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
const FORBIDDEN: &str = "HTTP/1.1 403 Forbidden\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
const NOT_FOUND: &str = "HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";

/// Parses what has arrived so far; `None` means read more. A caller whose
/// buffer of [`MAX_HEAD`] bytes is full closes the connection.
#[must_use]
pub fn parse(bytes: &[u8]) -> Option<Request> {
    let mut headers = [httparse::EMPTY_HEADER; 32];
    let mut request = httparse::Request::new(&mut headers);
    match request.parse(bytes) {
        Ok(httparse::Status::Complete(_)) => {}
        Ok(httparse::Status::Partial) => return None,
        Err(_) => return Some(Request::Refuse(BAD_REQUEST)),
    }
    let path = request.path.unwrap_or_default().split('?').next();
    Some(match (request.method, path) {
        (Some("GET"), Some("/")) => Request::Page {
            gzip: accepts_gzip(request.headers),
        },
        (Some("GET"), Some(SOCKET_PATH)) => upgrade(request.headers),
        _ => Request::Refuse(NOT_FOUND),
    })
}

fn accepts_gzip(headers: &[httparse::Header<'_>]) -> bool {
    headers
        .iter()
        .filter(|h| h.name.eq_ignore_ascii_case("accept-encoding"))
        .flat_map(|h| h.value.split(|&b| b == b','))
        .any(|item| {
            let mut parts = item.split(|&b| b == b';');
            let Some(coding) = parts.next() else {
                return false;
            };
            coding.trim_ascii().eq_ignore_ascii_case(b"gzip") && !parts.any(q_is_zero)
        })
}

fn q_is_zero(param: &[u8]) -> bool {
    let param = param.trim_ascii();
    let Some(rest) = param
        .strip_prefix(b"q=")
        .or_else(|| param.strip_prefix(b"Q="))
    else {
        return false;
    };
    !rest.is_empty() && rest.iter().all(|&b| b == b'0' || b == b'.')
}

fn upgrade(headers: &[httparse::Header<'_>]) -> Request {
    let get = |name: &str| {
        let mut values = headers.iter().filter(|h| h.name.eq_ignore_ascii_case(name));
        values.next().map(|h| h.value.trim_ascii())
    };
    // Any site may open a WebSocket to any host, so only our own page gets
    // one. Browsers always send an origin; tools without one are let in.
    if let Some(origin) = get("origin")
        && origin.strip_prefix(b"http://") != get("host")
    {
        return Request::Refuse(FORBIDDEN);
    }
    let websocket = get("upgrade").is_some_and(|v| v.eq_ignore_ascii_case(b"websocket"));
    match get("sec-websocket-key") {
        Some(key)
            if websocket && key.len() == 24 && get("sec-websocket-version") == Some(b"13") =>
        {
            Request::Upgrade(Upgrade::new(key))
        }
        _ => Request::Refuse(BAD_REQUEST),
    }
}

/// The response head in front of [`PAGE`](crate::PAGE) or
/// [`PAGE_GZIP`](crate::PAGE_GZIP).
#[derive(Debug, Copy, Clone, Default, Eq, PartialEq)]
pub struct PageHead {
    pub gzip: bool,
}

impl PageHead {
    /// The body matching this response head.
    #[must_use]
    pub const fn body(self) -> &'static [u8] {
        if self.gzip {
            crate::PAGE_GZIP
        } else {
            crate::PAGE.as_bytes()
        }
    }
}

impl core::fmt::Display for PageHead {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let encoding = if self.gzip {
            "Content-Encoding: gzip\r\nVary: Accept-Encoding\r\n"
        } else {
            "Vary: Accept-Encoding\r\n"
        };
        write!(
            f,
            "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n\
             {encoding}Content-Length: {}\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n",
            self.body().len()
        )
    }
}

const UPGRADE: &[u8] = b"HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\n\
    Connection: Upgrade\r\nSec-WebSocket-Accept: ";
const UPGRADE_LEN: usize = UPGRADE.len() + 28 + 4;

/// The response that turns the connection into a WebSocket.
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
pub struct Upgrade([u8; UPGRADE_LEN]);

impl Upgrade {
    fn new(key: &[u8]) -> Self {
        let mut sha = Sha1::new();
        sha.update(key);
        sha.update(b"258EAFA5-E914-47DA-95CA-C5AB0DC85B11");
        let mut out = [0; UPGRADE_LEN];
        let (head, rest) = out.split_at_mut(UPGRADE.len());
        let (accept, end) = rest.split_at_mut(28);
        head.copy_from_slice(UPGRADE);
        accept.copy_from_slice(&base64(&sha.digest().bytes()));
        end.copy_from_slice(b"\r\n\r\n");
        Self(out)
    }

    #[must_use]
    pub const fn as_bytes(&self) -> &[u8] {
        &self.0
    }
}

/// 20 bytes are 160 bits: 27 characters and one `=`.
fn base64(digest: &[u8; 20]) -> [u8; 28] {
    const ALPHABET: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = [b'='; 28];
    for (three, four) in digest.chunks(3).zip(out.chunks_mut(4)) {
        let bits =
            three.iter().fold(0, |bits, &b| bits << 8 | u32::from(b)) << (8 * (3 - three.len()));
        for (i, c) in four.iter_mut().take(three.len() + 1).enumerate() {
            *c = ALPHABET[(bits >> (18 - 6 * i) & 63) as usize];
        }
    }
    out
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
    fn upgrade_answers_with_the_key_of_the_rfc_example() {
        let Some(Request::Upgrade(upgrade)) = parse(SAFARI.as_bytes()) else {
            panic!("refused");
        };
        let text = core::str::from_utf8(upgrade.as_bytes()).expect("ascii");
        assert!(text.starts_with("HTTP/1.1 101 "));
        assert!(text.ends_with("\r\nSec-WebSocket-Accept: s3pPLMBiTxaQ9kYGzzhZRbK+xOo=\r\n\r\n"));
    }

    #[test]
    fn a_request_is_not_answered_before_it_is_complete() {
        for cut in 0..SAFARI.len() {
            assert_eq!(parse(&SAFARI.as_bytes()[..cut]), None, "{cut}");
        }
    }

    #[test]
    fn other_sites_cannot_open_the_socket() {
        for origin in ["http://evil.example", "https://192.168.4.1", "null", ""] {
            let request = SAFARI.replace("http://192.168.4.1", origin);
            assert_eq!(parse(request.as_bytes()), Some(Request::Refuse(FORBIDDEN)));
        }
        let tool: String = SAFARI.replace("Origin: http://192.168.4.1\r\n", "");
        assert!(matches!(parse(tool.as_bytes()), Some(Request::Upgrade(_))));
    }

    #[test]
    fn incomplete_upgrades_are_refused() {
        for (from, to) in [
            ("Upgrade: websocket\r\n", ""),
            ("Version: 13", "Version: 8"),
            ("dGhlIHNhbXBsZSBub25jZQ==", "short"),
        ] {
            let request = SAFARI.replace(from, to);
            assert_eq!(
                parse(request.as_bytes()),
                Some(Request::Refuse(BAD_REQUEST)),
                "{from}"
            );
        }
    }

    #[test]
    fn routes() {
        let get = |line: &str| parse(std::format!("{line}\r\n\r\n").as_bytes());
        assert_eq!(get("GET / HTTP/1.1"), Some(Request::Page { gzip: false }));
        assert_eq!(
            get("GET /?v=2 HTTP/1.1"),
            Some(Request::Page { gzip: false })
        );
        assert_eq!(
            get("GET /favicon.ico HTTP/1.1"),
            Some(Request::Refuse(NOT_FOUND))
        );
        assert_eq!(get("POST / HTTP/1.1"), Some(Request::Refuse(NOT_FOUND)));
        assert_eq!(get("\x16\x03\x01"), Some(Request::Refuse(BAD_REQUEST)));
        let raw_head = PageHead { gzip: false }.to_string();
        assert!(raw_head.contains(&std::format!("Content-Length: {}\r\n", crate::PAGE.len())));
        assert!(!raw_head.contains("Content-Encoding: gzip"));
    }

    #[test]
    fn gzip_negotiation_and_payload() {
        let get = |enc: &str| {
            parse(std::format!("GET / HTTP/1.1\r\nAccept-Encoding: {enc}\r\n\r\n").as_bytes())
        };
        assert_eq!(get("gzip"), Some(Request::Page { gzip: true }));
        assert_eq!(get("br, GZIP, deflate"), Some(Request::Page { gzip: true }));
        assert_eq!(
            get("deflate, gzip;q=0.8"),
            Some(Request::Page { gzip: true })
        );
        assert_eq!(get("gzip;q=0"), Some(Request::Page { gzip: false }));
        assert_eq!(get("gzip; q=0.000"), Some(Request::Page { gzip: false }));
        assert_eq!(get("br, deflate"), Some(Request::Page { gzip: false }));
        assert_eq!(get("x-gzip"), Some(Request::Page { gzip: false }));

        let head = PageHead { gzip: true }.to_string();
        assert!(head.contains("Content-Encoding: gzip\r\nVary: Accept-Encoding\r\n"));
        assert!(
            head.contains(&std::format!(
                "Content-Length: {}\r\n",
                crate::PAGE_GZIP.len()
            ))
        );
        assert!(crate::PAGE_GZIP.len() < crate::PAGE.len() / 2);
        assert_eq!(&crate::PAGE_GZIP[..2], &[0x1f, 0x8b]);
        let trailer: [u8; 4] = crate::PAGE_GZIP[crate::PAGE_GZIP.len() - 4..]
            .try_into()
            .expect("gzip trailer");
        assert_eq!(u32::from_le_bytes(trailer) as usize, crate::PAGE.len());
    }
}
