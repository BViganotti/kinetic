//! Deterministic JSON serialization.

use crate::value::Json;
use std::io::{self, Write};

/// Hard nesting limit while writing. Values built by the parser cannot exceed
/// the parse limit, but programmatically constructed values are also guarded.
pub const MAX_WRITE_DEPTH: usize = 256;

/// Serializes a value to a compact string. Writer errors (including excessive
/// nesting) are reported as `null`.
pub fn to_string(value: &Json) -> String {
    let mut output = Vec::new();
    if write_json(value, &mut output).is_err() {
        return "null".to_owned();
    }
    String::from_utf8(output).unwrap_or_else(|_| "null".to_owned())
}

/// Serializes a value to a writer. The output is compact and deterministic.
pub fn to_writer<W: Write>(value: &Json, writer: &mut W) -> io::Result<()> {
    write_json(value, writer)
}

/// Writes a value, returning an error for excessive nesting or I/O failure.
pub fn write_json<W: Write>(value: &Json, writer: &mut W) -> io::Result<()> {
    write_value(value, writer, 0)
}

fn write_value<W: Write>(value: &Json, writer: &mut W, depth: usize) -> io::Result<()> {
    if depth > MAX_WRITE_DEPTH {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "json nesting limit exceeded",
        ));
    }
    match value {
        Json::Null => writer.write_all(b"null"),
        Json::Bool(true) => writer.write_all(b"true"),
        Json::Bool(false) => writer.write_all(b"false"),
        Json::Num(number) => {
            if number.is_finite() {
                write!(writer, "{}", format_number(*number))
            } else {
                writer.write_all(b"null")
            }
        }
        Json::Str(text) => write_string(text, writer),
        Json::Array(values) => {
            writer.write_all(b"[")?;
            for (index, item) in values.iter().enumerate() {
                if index > 0 {
                    writer.write_all(b",")?;
                }
                write_value(item, writer, depth + 1)?;
            }
            writer.write_all(b"]")
        }
        Json::Object(entries) => {
            writer.write_all(b"{")?;
            for (index, (key, item)) in entries.iter().enumerate() {
                if index > 0 {
                    writer.write_all(b",")?;
                }
                write_string(key, writer)?;
                writer.write_all(b":")?;
                write_value(item, writer, depth + 1)?;
            }
            writer.write_all(b"}")
        }
    }
}

/// Formats a finite number in a round-trippable, locale-independent way.
fn format_number(value: f64) -> String {
    if value == 0.0 {
        return "0".to_owned();
    }
    if value.fract() == 0.0 && value.abs() < 1e15 {
        return format!("{:.0}", value);
    }
    let text = format!("{}", value);
    text
}

/// Writes a quoted JSON string, escaping every code point that must be escaped.
pub fn write_string<W: Write>(text: &str, writer: &mut W) -> io::Result<()> {
    writer.write_all(b"\"")?;
    for ch in text.chars() {
        match ch {
            '"' => writer.write_all(b"\\\"")?,
            '\\' => writer.write_all(b"\\\\")?,
            '\u{08}' => writer.write_all(b"\\b")?,
            '\u{0c}' => writer.write_all(b"\\f")?,
            '\n' => writer.write_all(b"\\n")?,
            '\r' => writer.write_all(b"\\r")?,
            '\t' => writer.write_all(b"\\t")?,
            ch if (ch as u32) < 0x20 => {
                let mut buffer = [0u8; 6];
                let encoded = format!("\\u{:04x}", ch as u32);
                buffer[..encoded.len()].copy_from_slice(encoded.as_bytes());
                writer.write_all(&buffer[..encoded.len()])?;
            }
            ch => {
                let mut buffer = [0u8; 4];
                writer.write_all(ch.encode_utf8(&mut buffer).as_bytes())?;
            }
        }
    }
    writer.write_all(b"\"")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn compact_output_is_deterministic() {
        let value = Json::object(vec![
            ("b".into(), Json::from(2)),
            ("a".into(), Json::from(1.5)),
            ("s".into(), Json::from("line\nbreak")),
        ]);
        assert_eq!(
            to_string(&value),
            "{\"b\":2,\"a\":1.5,\"s\":\"line\\nbreak\"}"
        );
    }

    #[test]
    fn numbers_are_round_trippable() {
        assert_eq!(to_string(&Json::from(1.0)), "1");
        assert_eq!(to_string(&Json::from(-1.25)), "-1.25");
        assert_eq!(to_string(&Json::from(1e20)), "100000000000000000000");
        assert_eq!(to_string(&Json::from(0.0)), "0");
    }

    #[test]
    fn control_characters_are_escaped() {
        let text = format!("a{}b", '\u{1f}');
        assert_eq!(to_string(&Json::from(text)), "\"a\\u001fb\"");
    }

    #[test]
    fn unicode_is_kept_as_utf8() {
        let output = to_string(&Json::from("λ→robot"));
        assert_eq!(output, "\"λ→robot\"");
    }

    #[test]
    fn excessive_depth_is_rejected() {
        let mut value = Json::Null;
        for _ in 0..MAX_WRITE_DEPTH + 2 {
            value = Json::array(vec![value]);
        }
        let mut output = Vec::new();
        assert!(write_json(&value, &mut output).is_err());
        assert_eq!(to_string(&value), "null");
    }
}
