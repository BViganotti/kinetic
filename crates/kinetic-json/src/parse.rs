//! A bounded, allocation-capped JSON parser.
//!
//! The parser works on UTF-8 text, validates escapes (including surrogate
//! pairs), rejects duplicate object keys, and enforces configurable limits on
//! input size, nesting depth, string length and collection length. It is
//! iterative only within a container; nesting recursion is capped by
//! `max_depth`, so malformed deeply nested input fails instead of overflowing
//! the stack.

use crate::value::Json;
use std::fmt;

/// Hard parser limits. Defaults are intentionally generous for scenes but far
/// below anything that could exhaust memory on a modern machine.
#[derive(Clone, Debug)]
pub struct Limits {
    /// Maximum input length in bytes.
    pub max_bytes: usize,
    /// Maximum nesting depth of arrays and objects.
    pub max_depth: usize,
    /// Maximum decoded bytes in a single string.
    pub max_string_bytes: usize,
    /// Maximum number of elements in one array.
    pub max_array_items: usize,
    /// Maximum number of members in one object.
    pub max_object_items: usize,
}

impl Default for Limits {
    fn default() -> Self {
        Limits {
            max_bytes: 4 * 1024 * 1024,
            max_depth: 64,
            max_string_bytes: 1024 * 1024,
            max_array_items: 65_536,
            max_object_items: 4_096,
        }
    }
}

/// A parse error with byte offset and 1-based line/column information.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ParseError {
    pub message: String,
    pub offset: usize,
    pub line: usize,
    pub column: usize,
}

impl fmt::Display for ParseError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            formatter,
            "json parse error at line {}, column {}: {}",
            self.line, self.column, self.message
        )
    }
}

impl std::error::Error for ParseError {}

/// Parses JSON using default limits.
pub fn parse(input: &str) -> Result<Json, ParseError> {
    parse_with(input, &Limits::default())
}

/// Parses JSON using explicit limits.
pub fn parse_with(input: &str, limits: &Limits) -> Result<Json, ParseError> {
    if input.len() > limits.max_bytes {
        return Err(ParseError {
            message: format!(
                "input is {} bytes, limit is {}",
                input.len(),
                limits.max_bytes
            ),
            offset: 0,
            line: 1,
            column: 1,
        });
    }
    if input.starts_with('\u{feff}') {
        return Err(ParseError {
            message: "byte order mark is not allowed".to_owned(),
            offset: 0,
            line: 1,
            column: 1,
        });
    }
    let mut parser = Parser {
        source: input.as_bytes(),
        text: input,
        position: 0,
        limits,
        depth: 0,
    };
    let value = parser.parse_value()?;
    parser.skip_whitespace();
    if parser.position != parser.source.len() {
        return Err(parser.error("trailing characters after value"));
    }
    Ok(value)
}

struct Parser<'a> {
    source: &'a [u8],
    text: &'a str,
    position: usize,
    limits: &'a Limits,
    depth: usize,
}

impl<'a> Parser<'a> {
    fn error(&self, message: impl Into<String>) -> ParseError {
        let offset = self.position.min(self.source.len());
        let mut line = 1;
        let mut column = 1;
        for &byte in &self.source[..offset] {
            if byte == b'\n' {
                line += 1;
                column = 1;
            } else {
                column += 1;
            }
        }
        ParseError {
            message: message.into(),
            offset,
            line,
            column,
        }
    }

    fn peek(&self) -> Option<u8> {
        self.source.get(self.position).copied()
    }

    fn bump(&mut self) -> Option<u8> {
        let byte = self.peek()?;
        self.position += 1;
        Some(byte)
    }

    fn skip_whitespace(&mut self) {
        while let Some(byte) = self.peek() {
            match byte {
                b' ' | b'\t' | b'\n' | b'\r' => self.position += 1,
                _ => break,
            }
        }
    }

    fn parse_value(&mut self) -> Result<Json, ParseError> {
        self.skip_whitespace();
        let byte = match self.peek() {
            Some(byte) => byte,
            None => return Err(self.error("unexpected end of input")),
        };
        match byte {
            b'{' => self.parse_object(),
            b'[' => self.parse_array(),
            b'"' => Ok(Json::Str(self.parse_string()?)),
            b't' => {
                self.expect_literal("true")?;
                Ok(Json::Bool(true))
            }
            b'f' => {
                self.expect_literal("false")?;
                Ok(Json::Bool(false))
            }
            b'n' => {
                self.expect_literal("null")?;
                Ok(Json::Null)
            }
            b'-' | b'0'..=b'9' => self.parse_number(),
            _ => Err(self.error(format!(
                "unexpected character '{}'",
                char::from(byte).escape_default()
            ))),
        }
    }

    fn expect_literal(&mut self, literal: &str) -> Result<(), ParseError> {
        let end = self.position + literal.len();
        if end > self.source.len() || &self.source[self.position..end] != literal.as_bytes() {
            return Err(self.error(format!("expected `{}`", literal)));
        }
        self.position = end;
        Ok(())
    }

    fn enter(&mut self) -> Result<(), ParseError> {
        self.depth += 1;
        if self.depth > self.limits.max_depth {
            return Err(self.error(format!(
                "nesting depth exceeds limit {}",
                self.limits.max_depth
            )));
        }
        Ok(())
    }

    fn leave(&mut self) {
        self.depth = self.depth.saturating_sub(1);
    }

    fn parse_array(&mut self) -> Result<Json, ParseError> {
        self.enter()?;
        self.position += 1;
        let mut values = Vec::new();
        self.skip_whitespace();
        if self.peek() == Some(b']') {
            self.position += 1;
            self.leave();
            return Ok(Json::Array(values));
        }
        loop {
            if values.len() >= self.limits.max_array_items {
                return Err(self.error(format!(
                    "array exceeds item limit {}",
                    self.limits.max_array_items
                )));
            }
            values.push(self.parse_value()?);
            self.skip_whitespace();
            match self.bump() {
                Some(b',') => {
                    self.skip_whitespace();
                    if self.peek() == Some(b']') {
                        return Err(self.error("trailing comma in array"));
                    }
                }
                Some(b']') => break,
                Some(_) => return Err(self.error("expected `,` or `]` in array")),
                None => return Err(self.error("unterminated array")),
            }
        }
        self.leave();
        Ok(Json::Array(values))
    }

    fn parse_object(&mut self) -> Result<Json, ParseError> {
        self.enter()?;
        self.position += 1;
        let mut entries: Vec<(String, Json)> = Vec::new();
        self.skip_whitespace();
        if self.peek() == Some(b'}') {
            self.position += 1;
            self.leave();
            return Ok(Json::Object(entries));
        }
        loop {
            if entries.len() >= self.limits.max_object_items {
                return Err(self.error(format!(
                    "object exceeds member limit {}",
                    self.limits.max_object_items
                )));
            }
            self.skip_whitespace();
            if self.peek() != Some(b'"') {
                return Err(self.error("expected string object key"));
            }
            let key = self.parse_string()?;
            if entries.iter().any(|(existing, _)| existing == &key) {
                return Err(self.error(format!("duplicate object key `{}`", key)));
            }
            self.skip_whitespace();
            if self.bump() != Some(b':') {
                return Err(self.error("expected `:` after object key"));
            }
            let value = self.parse_value()?;
            entries.push((key, value));
            self.skip_whitespace();
            match self.bump() {
                Some(b',') => {
                    self.skip_whitespace();
                    if self.peek() == Some(b'}') {
                        return Err(self.error("trailing comma in object"));
                    }
                }
                Some(b'}') => break,
                Some(_) => return Err(self.error("expected `,` or `}` in object")),
                None => return Err(self.error("unterminated object")),
            }
        }
        self.leave();
        Ok(Json::Object(entries))
    }

    fn parse_string(&mut self) -> Result<String, ParseError> {
        if self.bump() != Some(b'"') {
            return Err(self.error("expected string"));
        }
        let mut output = String::new();
        loop {
            let byte = match self.peek() {
                Some(byte) => byte,
                None => return Err(self.error("unterminated string")),
            };
            match byte {
                b'"' => {
                    self.position += 1;
                    return Ok(output);
                }
                b'\\' => {
                    self.position += 1;
                    self.parse_escape(&mut output)?;
                }
                0x00..=0x1f => return Err(self.error("unescaped control character in string")),
                0x20..=0x7f => {
                    output.push(char::from(byte));
                    self.position += 1;
                }
                _ => {
                    let rest = &self.text[self.position..];
                    let ch = match rest.chars().next() {
                        Some(ch) => ch,
                        None => return Err(self.error("invalid UTF-8 in string")),
                    };
                    output.push(ch);
                    self.position += ch.len_utf8();
                }
            }
            if output.len() > self.limits.max_string_bytes {
                return Err(self.error(format!(
                    "string exceeds byte limit {}",
                    self.limits.max_string_bytes
                )));
            }
        }
    }

    fn parse_escape(&mut self, output: &mut String) -> Result<(), ParseError> {
        let byte = match self.bump() {
            Some(byte) => byte,
            None => return Err(self.error("unterminated escape")),
        };
        match byte {
            b'"' => output.push('"'),
            b'\\' => output.push('\\'),
            b'/' => output.push('/'),
            b'b' => output.push('\u{08}'),
            b'f' => output.push('\u{0c}'),
            b'n' => output.push('\n'),
            b'r' => output.push('\r'),
            b't' => output.push('\t'),
            b'u' => {
                let first = self.parse_hex_quad()?;
                let code = if (0xd800..=0xdbff).contains(&first) {
                    if self.bump() != Some(b'\\') || self.bump() != Some(b'u') {
                        return Err(self.error("high surrogate without low surrogate"));
                    }
                    let second = self.parse_hex_quad()?;
                    if !(0xdc00..=0xdfff).contains(&second) {
                        return Err(self.error("invalid low surrogate"));
                    }
                    0x10000 + ((first - 0xd800) << 10) + (second - 0xdc00)
                } else if (0xdc00..=0xdfff).contains(&first) {
                    return Err(self.error("lone low surrogate"));
                } else {
                    first
                };
                match char::from_u32(code) {
                    Some(ch) => output.push(ch),
                    None => return Err(self.error("invalid unicode code point")),
                }
            }
            _ => return Err(self.error("invalid escape sequence")),
        }
        Ok(())
    }

    fn parse_hex_quad(&mut self) -> Result<u32, ParseError> {
        let mut value = 0u32;
        for _ in 0..4 {
            let byte = match self.bump() {
                Some(byte) => byte,
                None => return Err(self.error("truncated unicode escape")),
            };
            let digit = match byte {
                b'0'..=b'9' => (byte - b'0') as u32,
                b'a'..=b'f' => (byte - b'a' + 10) as u32,
                b'A'..=b'F' => (byte - b'A' + 10) as u32,
                _ => return Err(self.error("invalid hex digit in unicode escape")),
            };
            value = (value << 4) | digit;
        }
        Ok(value)
    }

    fn parse_number(&mut self) -> Result<Json, ParseError> {
        let start = self.position;
        if self.peek() == Some(b'-') {
            self.position += 1;
        }
        match self.peek() {
            Some(b'0') => {
                self.position += 1;
                if matches!(self.peek(), Some(b'0'..=b'9')) {
                    return Err(self.error("leading zero in number"));
                }
            }
            Some(b'1'..=b'9') => {
                while matches!(self.peek(), Some(b'0'..=b'9')) {
                    self.position += 1;
                }
            }
            _ => return Err(self.error("expected digit in number")),
        }
        if self.peek() == Some(b'.') {
            self.position += 1;
            if !matches!(self.peek(), Some(b'0'..=b'9')) {
                return Err(self.error("expected digit after decimal point"));
            }
            while matches!(self.peek(), Some(b'0'..=b'9')) {
                self.position += 1;
            }
        }
        if matches!(self.peek(), Some(b'e') | Some(b'E')) {
            self.position += 1;
            if matches!(self.peek(), Some(b'+') | Some(b'-')) {
                self.position += 1;
            }
            if !matches!(self.peek(), Some(b'0'..=b'9')) {
                return Err(self.error("expected digit in exponent"));
            }
            while matches!(self.peek(), Some(b'0'..=b'9')) {
                self.position += 1;
            }
        }
        let token = &self.text[start..self.position];
        if token.len() > 64 {
            return Err(self.error("number token exceeds 64 bytes"));
        }
        let value: f64 = match token.parse() {
            Ok(value) => value,
            Err(_) => return Err(self.error("invalid number")),
        };
        if !value.is_finite() {
            return Err(self.error("number is not finite"));
        }
        Ok(Json::Num(value))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::write::to_string;

    fn err(input: &str) -> ParseError {
        match parse(input) {
            Ok(value) => panic!("expected error, parsed {:?}", value),
            Err(error) => error,
        }
    }

    #[test]
    fn parses_scalars() {
        assert_eq!(parse("null"), Ok(Json::Null));
        assert_eq!(parse(" true "), Ok(Json::Bool(true)));
        assert_eq!(parse("false"), Ok(Json::Bool(false)));
        assert_eq!(parse("-0"), Ok(Json::Num(-0.0)));
        assert_eq!(parse("1.5e2").ok().and_then(|v| v.as_f64()), Some(150.0));
        assert_eq!(
            parse("\"hello\"").ok().and_then(|v| match v {
                Json::Str(s) => Some(s),
                _ => None,
            }),
            Some("hello".to_owned())
        );
    }

    #[test]
    fn parses_nested_structures() {
        let value = parse("{\"a\":[1,{\"b\":null}],\"c\":true}").expect("valid");
        assert_eq!(
            value
                .get("a")
                .and_then(|v| v.index(0))
                .and_then(Json::as_f64),
            Some(1.0)
        );
        assert!(value
            .get("a")
            .and_then(|v| v.index(1))
            .and_then(|v| v.get("b"))
            .unwrap()
            .is_null());
        assert_eq!(value.get("c").and_then(Json::as_bool), Some(true));
    }

    #[test]
    fn parses_escapes() {
        let value = parse(r#""a\"b\\c\/d\b\f\n\r\t""#).expect("valid");
        assert_eq!(value.as_str(), Some("a\"b\\c/d\u{08}\u{0c}\n\r\t"));
        let unicode = parse(r#""\u03bb\u2192""#).expect("valid");
        assert_eq!(unicode.as_str(), Some("λ→"));
        let emoji = parse(r#""\ud83d\ude00""#).expect("valid");
        assert_eq!(emoji.as_str(), Some("😀"));
    }

    #[test]
    fn keeps_utf8_text() {
        let value = parse("\"héllo λ\"").expect("valid");
        assert_eq!(value.as_str(), Some("héllo λ"));
    }

    #[test]
    fn round_trips_through_writer() {
        let inputs = [
            "null",
            "true",
            "false",
            "-12.25",
            "[]",
            "{}",
            "\"line\\nbreak\"",
            "{\"a\":[1,2,3],\"b\":{\"c\":\"d\"}}",
        ];
        for input in inputs {
            let value = parse(input).expect("valid");
            let rendered = to_string(&value);
            let reparsed = parse(&rendered).expect("writer output must parse");
            assert_eq!(value, reparsed, "input {}", input);
        }
    }

    #[test]
    fn rejects_empty_and_trailing_input() {
        assert!(parse("").is_err());
        assert!(parse("   ").is_err());
        assert!(parse("null null").is_err());
        assert!(parse("1x").is_err());
    }

    #[test]
    fn rejects_malformed_literals() {
        assert!(parse("tru").is_err());
        assert!(parse("nul").is_err());
        assert!(parse("True").is_err());
    }

    #[test]
    fn rejects_bad_numbers() {
        for input in ["01", "-01", ".5", "1.", "1e", "1e+", "+1", "--1", "1e9999"] {
            assert!(parse(input).is_err(), "should reject {}", input);
        }
    }

    #[test]
    fn rejects_bad_strings() {
        assert!(parse("\"unterminated").is_err());
        assert!(parse("\"bad\\x\"").is_err());
        assert!(parse("\"bad\\u12\"").is_err());
        assert!(parse("\"\\ud800\"").is_err());
        assert!(parse("\"\\udc00\"").is_err());
        assert!(parse("\"\\ud800\\u0041\"").is_err());
        assert!(parse("\"a\nb\"").is_err());
    }

    #[test]
    fn rejects_bad_containers() {
        for input in [
            "[",
            "]",
            "{",
            "}",
            "[1,]",
            "{\"a\":1,}",
            "[1 2]",
            "{\"a\" 1}",
            "{a:1}",
            "[,1]",
        ] {
            assert!(parse(input).is_err(), "should reject {}", input);
        }
    }

    #[test]
    fn rejects_duplicate_keys() {
        let error = err("{\"a\":1,\"a\":2}");
        assert!(error.message.contains("duplicate"));
    }

    #[test]
    fn enforces_depth_limit() {
        let mut text = String::new();
        for _ in 0..100 {
            text.push('[');
        }
        for _ in 0..100 {
            text.push(']');
        }
        let error = err(&text);
        assert!(error.message.contains("depth"));
    }

    #[test]
    fn enforces_byte_limit() {
        let limits = Limits {
            max_bytes: 8,
            ..Limits::default()
        };
        assert!(parse_with("123456789", &limits).is_err());
        assert!(parse_with("12345678", &limits).is_ok());
    }

    #[test]
    fn enforces_array_and_object_limits() {
        let limits = Limits {
            max_array_items: 2,
            max_object_items: 2,
            ..Limits::default()
        };
        assert!(parse_with("[1,2,3]", &limits).is_err());
        assert!(parse_with("[1,2]", &limits).is_ok());
        assert!(parse_with("{\"a\":1,\"b\":2,\"c\":3}", &limits).is_err());
    }

    #[test]
    fn enforces_string_limit() {
        let limits = Limits {
            max_string_bytes: 4,
            ..Limits::default()
        };
        assert!(parse_with("\"abcde\"", &limits).is_err());
        assert!(parse_with("\"abcd\"", &limits).is_ok());
        assert!(parse_with("\"\\u0041\\u0042\\u0043\\u0044\\u0045\"", &limits).is_err());
    }

    #[test]
    fn rejects_bom() {
        assert!(parse("\u{feff}{}").is_err());
    }

    #[test]
    fn error_positions_are_reported() {
        let error = err("{\n  \"a\": 01\n}");
        assert_eq!(error.line, 2);
        assert!(error.column > 1);
        assert!(format!("{}", error).contains("line 2"));
    }

    #[test]
    fn deeply_escaped_strings_stay_bounded() {
        let input = format!("\"{}\"", "\\n".repeat(1000));
        let value = parse(&input).expect("valid");
        assert_eq!(value.as_str().map(str::len), Some(1000));
    }
}
