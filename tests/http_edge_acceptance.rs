//! HTTP parser edge cases and bounded malformed-request behavior.

use kinetic_model::rng::Rng;
use kinetic_studio::http::{read_request, MAX_BODY_BYTES, MAX_HEADER_BYTES};
use std::io::Cursor;
use std::panic::{catch_unwind, AssertUnwindSafe};

#[test]
fn valid_requests_parse() {
    let raw = "POST /api/plan?token=abc HTTP/1.1\r\nHost: localhost\r\nContent-Length: 2\r\n\r\n{}";
    let request = read_request(&mut Cursor::new(raw.as_bytes())).expect("request");
    assert_eq!(request.path, "/api/plan");
    assert_eq!(request.query_value("token"), Some("abc"));
    assert_eq!(request.body_text().expect("body"), "{}");
}

#[test]
fn malformed_requests_fail_cleanly() {
    let cases = [
        "",
        "GET",
        "GET /",
        "GET / HTTP/9.9\r\n\r\n",
        "GET / HTTP/1.1\r\nContent-Length: -1\r\n\r\n",
        "GET / HTTP/1.1\r\nContent-Length: 999999999999999999999\r\n\r\n",
        "GET / HTTP/1.1\r\nTransfer-Encoding: chunked\r\n\r\n",
        "GET / HTTP/1.1\r\nContent-Length: 0\r\nContent-Length: 0\r\n\r\n",
        "GET /%gg HTTP/1.1\r\n\r\n",
        "GET http://example/ HTTP/1.1\r\n\r\n",
        "POST / HTTP/1.1\r\nContent-Length: 5\r\n\r\nab",
    ];
    for case in cases {
        assert!(
            read_request(&mut Cursor::new(case.as_bytes())).is_err(),
            "accepted {:?}",
            case
        );
    }
}

#[test]
fn oversized_headers_are_rejected() {
    let header = format!(
        "GET / HTTP/1.1\r\nX-Long: {}\r\n\r\n",
        "a".repeat(MAX_HEADER_BYTES + 1)
    );
    assert!(read_request(&mut Cursor::new(header.as_bytes())).is_err());
    let body = format!(
        "POST / HTTP/1.1\r\nContent-Length: {}\r\n\r\n",
        MAX_BODY_BYTES + 1
    );
    assert!(read_request(&mut Cursor::new(body.as_bytes())).is_err());
}

#[test]
fn thousand_random_byte_strings_do_not_panic() {
    let mut rng = Rng::new(0x4854_5450);
    for _ in 0..1_000 {
        let length = rng.index(512);
        let text: String = (0..length)
            .map(|_| (rng.range(0.0, 128.0) as u8) as char)
            .collect();
        let result = catch_unwind(AssertUnwindSafe(|| {
            let _ = read_request(&mut Cursor::new(text.as_bytes()));
        }));
        assert!(result.is_ok(), "parser panicked on generated input");
    }
}
