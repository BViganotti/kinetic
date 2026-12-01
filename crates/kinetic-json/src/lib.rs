//! Bounded JSON parsing and serialization for Kinetic.
//!
//! The parser is deliberately small: it has hard limits on input size,
//! nesting depth, string size and collection size, rejects duplicate object
//! keys, and never allocates based on an untrusted length field.

pub mod parse;
pub mod value;
pub mod write;

pub use parse::{parse, parse_with, Limits, ParseError};
pub use value::Json;
pub use write::{to_string, to_writer, MAX_WRITE_DEPTH};
