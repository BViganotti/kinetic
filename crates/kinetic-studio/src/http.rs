//! A deliberately small HTTP/1.1 request parser and response writer.
//!
//! Only loopback Studio traffic is expected: no chunked bodies, no compression,
//! no keep-alive. Every length is capped and every failure is an error value.

use std::fmt;
use std::io::{self, Read, Write};

/// Maximum request line plus headers.
pub const MAX_HEADER_BYTES: usize = 64 * 1024;
/// Maximum request body.
pub const MAX_BODY_BYTES: usize = 1024 * 1024;
/// Maximum header count.
pub const MAX_HEADERS: usize = 64;
/// Maximum single header line.
pub const MAX_HEADER_LINE: usize = 8 * 1024;

/// An HTTP method understood by the Studio.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Method {
    Get,
    Head,
    Post,
    Options,
    Other(String),
}

impl Method {
    fn parse(text: &str) -> Method {
        match text {
            "GET" => Method::Get,
            "HEAD" => Method::Head,
            "POST" => Method::Post,
            "OPTIONS" => Method::Options,
            other => Method::Other(other.to_owned()),
        }
    }

    pub fn as_str(&self) -> &str {
        match self {
            Method::Get => "GET",
            Method::Head => "HEAD",
            Method::Post => "POST",
            Method::Options => "OPTIONS",
            Method::Other(value) => value,
        }
    }
}

/// A parsed HTTP request.
#[derive(Clone, Debug)]
pub struct Request {
    pub method: Method,
    pub path: String,
    pub query: Vec<(String, String)>,
    pub headers: Vec<(String, String)>,
    pub body: Vec<u8>,
}

impl Request {
    pub fn header(&self, name: &str) -> Option<&str> {
        let name = name.to_ascii_lowercase();
        self.headers
            .iter()
            .find(|(key, _)| key.eq_ignore_ascii_case(&name))
            .map(|(_, value)| value.as_str())
    }

    pub fn query_value(&self, name: &str) -> Option<&str> {
        self.query
            .iter()
            .find(|(key, _)| key == name)
            .map(|(_, value)| value.as_str())
    }

    pub fn body_text(&self) -> Result<&str, HttpError> {
        std::str::from_utf8(&self.body)
            .map_err(|_| HttpError::new("request body is not valid UTF-8"))
    }
}

/// HTTP parsing error.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct HttpError {
    pub message: String,
}

impl HttpError {
    pub fn new(message: impl Into<String>) -> HttpError {
        HttpError {
            message: message.into(),
        }
    }
}

impl fmt::Display for HttpError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str(&self.message)
    }
}

impl std::error::Error for HttpError {}

/// Reads one request from a stream.
pub fn read_request<R: Read>(reader: &mut R) -> Result<Request, HttpError> {
    let mut header = Vec::new();
    let mut byte = [0u8; 1];
    loop {
        let read = reader
            .read(&mut byte)
            .map_err(|error| HttpError::new(format!("read failed: {}", error)))?;
        if read == 0 {
            if header.is_empty() {
                return Err(HttpError::new("connection closed before a request"));
            }
            return Err(HttpError::new("unterminated request headers"));
        }
        header.push(byte[0]);
        if header.len() > MAX_HEADER_BYTES {
            return Err(HttpError::new("request headers exceed the size limit"));
        }
        if header.ends_with(b"\r\n\r\n") {
            break;
        }
    }
    let header_text = std::str::from_utf8(&header)
        .map_err(|_| HttpError::new("request headers are not valid UTF-8"))?;
    let mut lines = header_text.split("\r\n");
    let request_line = lines
        .next()
        .ok_or_else(|| HttpError::new("missing request line"))?;
    let mut parts = request_line.split(' ');
    let method_text = parts
        .next()
        .ok_or_else(|| HttpError::new("missing method"))?;
    let target = parts
        .next()
        .ok_or_else(|| HttpError::new("missing request target"))?;
    let version = parts.next().unwrap_or("HTTP/1.1");
    if parts.next().is_some() {
        return Err(HttpError::new("malformed request line"));
    }
    if !version.starts_with("HTTP/1.") {
        return Err(HttpError::new("unsupported HTTP version"));
    }
    if method_text.len() > 16 || target.len() > 8 * 1024 {
        return Err(HttpError::new("request line token is too long"));
    }
    let method = Method::parse(method_text);
    let (path, query) = parse_target(target)?;
    let mut headers = Vec::new();
    for line in lines {
        if line.is_empty() {
            continue;
        }
        if line.len() > MAX_HEADER_LINE {
            return Err(HttpError::new("header line exceeds the size limit"));
        }
        if headers.len() >= MAX_HEADERS {
            return Err(HttpError::new("too many headers"));
        }
        let (name, value) = match line.split_once(':') {
            Some((name, value)) => (name.trim(), value.trim()),
            None => return Err(HttpError::new("malformed header line")),
        };
        if name.is_empty()
            || !name
                .bytes()
                .all(|byte| byte.is_ascii_alphanumeric() || byte == b'-')
        {
            return Err(HttpError::new("invalid header name"));
        }
        headers.push((name.to_ascii_lowercase(), value.to_owned()));
    }
    let mut content_length = 0usize;
    let mut saw_length = false;
    for (name, value) in &headers {
        if name == "transfer-encoding" {
            return Err(HttpError::new("transfer encoding is not supported"));
        }
        if name == "content-length" {
            if saw_length {
                return Err(HttpError::new("duplicate content-length header"));
            }
            saw_length = true;
            content_length = value
                .parse::<usize>()
                .map_err(|_| HttpError::new("invalid content-length"))?;
            if content_length > MAX_BODY_BYTES {
                return Err(HttpError::new("request body exceeds the size limit"));
            }
        }
    }
    let mut body = vec![0u8; content_length];
    if content_length > 0 {
        reader
            .read_exact(&mut body)
            .map_err(|error| HttpError::new(format!("truncated request body: {}", error)))?;
    }
    Ok(Request {
        method,
        path,
        query,
        headers,
        body,
    })
}

fn parse_target(target: &str) -> Result<(String, Vec<(String, String)>), HttpError> {
    if !target.starts_with('/') {
        return Err(HttpError::new("request target must start with `/`"));
    }
    let (path, query_text) = match target.split_once('?') {
        Some((path, query)) => (path, Some(query)),
        None => (target, None),
    };
    let path = percent_decode(path)?;
    let mut query = Vec::new();
    if let Some(text) = query_text {
        if text.len() > 8 * 1024 {
            return Err(HttpError::new("query string is too long"));
        }
        for pair in text.split('&') {
            if pair.is_empty() {
                continue;
            }
            let (key, value) = match pair.split_once('=') {
                Some((key, value)) => (key, value),
                None => (pair, ""),
            };
            query.push((percent_decode(key)?, percent_decode(value)?));
            if query.len() > 128 {
                return Err(HttpError::new("too many query parameters"));
            }
        }
    }
    Ok((path, query))
}

fn percent_decode(text: &str) -> Result<String, HttpError> {
    let bytes = text.as_bytes();
    let mut output = Vec::with_capacity(bytes.len());
    let mut index = 0usize;
    while index < bytes.len() {
        match bytes[index] {
            b'%' => {
                if index + 2 >= bytes.len() {
                    return Err(HttpError::new("truncated percent escape"));
                }
                let high = hex(bytes[index + 1])?;
                let low = hex(bytes[index + 2])?;
                output.push((high << 4) | low);
                index += 3;
            }
            b'+' => {
                output.push(b' ');
                index += 1;
            }
            byte => {
                output.push(byte);
                index += 1;
            }
        }
    }
    String::from_utf8(output).map_err(|_| HttpError::new("percent-encoded text is not UTF-8"))
}

fn hex(byte: u8) -> Result<u8, HttpError> {
    match byte {
        b'0'..=b'9' => Ok(byte - b'0'),
        b'a'..=b'f' => Ok(byte - b'a' + 10),
        b'A'..=b'F' => Ok(byte - b'A' + 10),
        _ => Err(HttpError::new("invalid percent escape")),
    }
}

/// A response to write back to the socket.
#[derive(Clone, Debug)]
pub struct Response {
    pub status: u16,
    pub headers: Vec<(String, String)>,
    pub body: Vec<u8>,
}

impl Response {
    pub fn new(status: u16) -> Response {
        Response {
            status,
            headers: Vec::new(),
            body: Vec::new(),
        }
    }

    pub fn ok() -> Response {
        Response::new(200)
    }

    pub fn with_body(mut self, content_type: &str, body: Vec<u8>) -> Response {
        self.headers
            .push(("Content-Type".to_owned(), content_type.to_owned()));
        self.body = body;
        self
    }

    pub fn text(status: u16, text: impl Into<String>) -> Response {
        Response::new(status).with_body("text/plain; charset=utf-8", text.into().into_bytes())
    }

    pub fn json(status: u16, text: impl Into<String>) -> Response {
        Response::new(status).with_body("application/json; charset=utf-8", text.into().into_bytes())
    }

    pub fn html(text: impl Into<String>) -> Response {
        Response::ok().with_body("text/html; charset=utf-8", text.into().into_bytes())
    }

    pub fn error(status: u16, message: impl Into<String>) -> Response {
        let body = crate::json_util::error_body(&message.into());
        Response::json(status, body)
    }

    pub fn with_header(mut self, name: &str, value: &str) -> Response {
        self.headers.push((name.to_owned(), value.to_owned()));
        self
    }

    pub fn status_text(&self) -> &'static str {
        match self.status {
            200 => "OK",
            204 => "No Content",
            400 => "Bad Request",
            401 => "Unauthorized",
            403 => "Forbidden",
            404 => "Not Found",
            405 => "Method Not Allowed",
            409 => "Conflict",
            413 => "Payload Too Large",
            415 => "Unsupported Media Type",
            429 => "Too Many Requests",
            500 => "Internal Server Error",
            503 => "Service Unavailable",
            _ => "Unknown",
        }
    }
}

/// Writes a response. HEAD requests omit the body but keep the length.
pub fn write_response<W: Write>(
    writer: &mut W,
    response: &Response,
    head_only: bool,
) -> io::Result<()> {
    write!(
        writer,
        "HTTP/1.1 {} {}\r\n",
        response.status,
        response.status_text()
    )?;
    let mut has_type = false;
    let mut has_length = false;
    for (name, value) in &response.headers {
        if name.eq_ignore_ascii_case("content-type") {
            has_type = true;
        }
        if name.eq_ignore_ascii_case("content-length") {
            has_length = true;
        }
        write!(writer, "{}: {}\r\n", name, value)?;
    }
    if !has_type {
        writer.write_all(b"Content-Type: application/octet-stream\r\n")?;
    }
    if !has_length {
        write!(writer, "Content-Length: {}\r\n", response.body.len())?;
    }
    writer.write_all(b"Connection: close\r\n")?;
    writer.write_all(b"Cache-Control: no-store\r\n")?;
    writer.write_all(b"X-Content-Type-Options: nosniff\r\n")?;
    writer.write_all(b"Referrer-Policy: no-referrer\r\n")?;
    writer.write_all(
        b"Content-Security-Policy: default-src 'self'; img-src 'self' data: blob:; style-src 'self'; script-src 'self'; connect-src 'self'\r\n",
    )?;
    writer.write_all(b"\r\n")?;
    if !head_only {
        writer.write_all(&response.body)?;
    }
    writer.flush()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;

    #[test]
    fn parses_get_with_query() {
        let raw =
            "GET /api/scene?token=abc%20def&x=1 HTTP/1.1\r\nHost: localhost\r\nX-Test: yes\r\n\r\n";
        let request = read_request(&mut Cursor::new(raw.as_bytes())).expect("request");
        assert_eq!(request.method, Method::Get);
        assert_eq!(request.path, "/api/scene");
        assert_eq!(request.query_value("token"), Some("abc def"));
        assert_eq!(request.header("x-test"), Some("yes"));
        assert!(request.body.is_empty());
    }

    #[test]
    fn parses_post_body() {
        let raw = "POST /api/plan HTTP/1.1\r\nContent-Length: 7\r\n\r\n{\"a\":1}";
        let request = read_request(&mut Cursor::new(raw.as_bytes())).expect("request");
        assert_eq!(request.method, Method::Post);
        assert_eq!(request.body_text().expect("utf8"), "{\"a\":1}");
    }

    #[test]
    fn rejects_malformed_requests() {
        let cases = [
            "GET\r\n\r\n",
            "GET / HTTP/1.1\r\nBadHeader\r\n\r\n",
            "GET / HTTP/1.1\r\nContent-Length: nope\r\n\r\n",
            "GET / HTTP/2.0\r\n\r\n",
            "GET / HTTP/1.1\r\nTransfer-Encoding: chunked\r\n\r\n",
            "GET /%zz HTTP/1.1\r\n\r\n",
            "GET relative HTTP/1.1\r\n\r\n",
        ];
        for raw in cases {
            assert!(
                read_request(&mut Cursor::new(raw.as_bytes())).is_err(),
                "accepted {}",
                raw
            );
        }
    }

    #[test]
    fn enforces_body_limit() {
        let raw = format!(
            "POST / HTTP/1.1\r\nContent-Length: {}\r\n\r\n",
            MAX_BODY_BYTES + 1
        );
        assert!(read_request(&mut Cursor::new(raw.as_bytes())).is_err());
    }

    #[test]
    fn response_writer_sets_security_headers() {
        let response = Response::json(200, "{\"ok\":true}");
        let mut output = Vec::new();
        write_response(&mut output, &response, false).expect("write");
        let text = String::from_utf8(output).expect("utf8");
        assert!(text.starts_with("HTTP/1.1 200 OK\r\n"));
        assert!(text.contains("Content-Type: application/json; charset=utf-8"));
        assert!(text.contains("Content-Length: 11"));
        assert!(text.contains("X-Content-Type-Options: nosniff"));
        assert!(text.ends_with("{\"ok\":true}"));
    }

    #[test]
    fn head_response_omits_body() {
        let response = Response::text(200, "hello");
        let mut output = Vec::new();
        write_response(&mut output, &response, true).expect("write");
        let text = String::from_utf8(output).expect("utf8");
        assert!(text.contains("Content-Length: 5"));
        assert!(!text.ends_with("hello"));
    }

    #[test]
    fn percent_decoding_rules() {
        assert_eq!(percent_decode("a%20b+c").expect("decode"), "a b c");
        assert!(percent_decode("%").is_err());
        assert!(percent_decode("%2").is_err());
        assert!(percent_decode("%ff").is_err());
    }
}
