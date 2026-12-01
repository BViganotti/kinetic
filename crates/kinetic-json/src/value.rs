//! An owned JSON value with deterministic object ordering.
//!
//! Objects are represented as ordered vectors rather than hash maps. This keeps
//! serialization deterministic and avoids relying on randomized hashing, which
//! matters for reproducible scenes and golden tests.

/// A JSON value.
#[derive(Clone, Debug, PartialEq)]
pub enum Json {
    Null,
    Bool(bool),
    Num(f64),
    Str(String),
    Array(Vec<Json>),
    Object(Vec<(String, Json)>),
}

impl Json {
    /// Builds a finite number. Non-finite inputs become `Null`, because JSON
    /// has no representation for infinities or NaN.
    pub fn number(value: f64) -> Json {
        if value.is_finite() {
            Json::Num(value)
        } else {
            Json::Null
        }
    }

    /// Builds a string value.
    pub fn string(value: impl Into<String>) -> Json {
        Json::Str(value.into())
    }

    /// Builds an array value.
    pub fn array(values: Vec<Json>) -> Json {
        Json::Array(values)
    }

    /// Builds an object value from ordered entries.
    pub fn object(entries: Vec<(String, Json)>) -> Json {
        Json::Object(entries)
    }

    /// Looks up an object member. Returns `None` for non-objects.
    pub fn get(&self, key: &str) -> Option<&Json> {
        match self {
            Json::Object(entries) => entries
                .iter()
                .find(|(name, _)| name == key)
                .map(|(_, value)| value),
            _ => None,
        }
    }

    /// Looks up an array element by index.
    pub fn index(&self, index: usize) -> Option<&Json> {
        match self {
            Json::Array(values) => values.get(index),
            _ => None,
        }
    }

    /// Number of array elements, object members or string bytes.
    pub fn len(&self) -> usize {
        match self {
            Json::Null => 0,
            Json::Bool(_) | Json::Num(_) => 1,
            Json::Str(text) => text.len(),
            Json::Array(values) => values.len(),
            Json::Object(entries) => entries.len(),
        }
    }

    /// Whether this is `Null`.
    pub fn is_null(&self) -> bool {
        matches!(self, Json::Null)
    }

    /// Returns the number if this is a finite `Num`.
    pub fn as_f64(&self) -> Option<f64> {
        match self {
            Json::Num(value) if value.is_finite() => Some(*value),
            _ => None,
        }
    }

    /// Returns the value as an `i64` when it is integral and in range.
    pub fn as_i64(&self) -> Option<i64> {
        let value = self.as_f64()?;
        if value.fract() != 0.0 || value < i64::MIN as f64 || value > i64::MAX as f64 {
            return None;
        }
        Some(value as i64)
    }

    /// Returns the boolean if this is a `Bool`.
    pub fn as_bool(&self) -> Option<bool> {
        match self {
            Json::Bool(value) => Some(*value),
            _ => None,
        }
    }

    /// Returns the string slice if this is a `Str`.
    pub fn as_str(&self) -> Option<&str> {
        match self {
            Json::Str(value) => Some(value),
            _ => None,
        }
    }

    /// Returns the slice if this is an `Array`.
    pub fn as_array(&self) -> Option<&[Json]> {
        match self {
            Json::Array(values) => Some(values),
            _ => None,
        }
    }

    /// Returns the entries if this is an `Object`.
    pub fn as_object(&self) -> Option<&[(String, Json)]> {
        match self {
            Json::Object(entries) => Some(entries),
            _ => None,
        }
    }

    /// Runs a closure over each array element.
    pub fn each(&self, mut visit: impl FnMut(usize, &Json)) {
        if let Json::Array(values) = self {
            for (index, value) in values.iter().enumerate() {
                visit(index, value);
            }
        }
    }

    /// Human readable type name, useful in validation errors.
    pub fn type_name(&self) -> &'static str {
        match self {
            Json::Null => "null",
            Json::Bool(_) => "boolean",
            Json::Num(_) => "number",
            Json::Str(_) => "string",
            Json::Array(_) => "array",
            Json::Object(_) => "object",
        }
    }
}

impl From<f64> for Json {
    fn from(value: f64) -> Json {
        Json::number(value)
    }
}

impl From<i64> for Json {
    fn from(value: i64) -> Json {
        Json::Num(value as f64)
    }
}

impl From<i32> for Json {
    fn from(value: i32) -> Json {
        Json::Num(value as f64)
    }
}

impl From<u32> for Json {
    fn from(value: u32) -> Json {
        Json::Num(value as f64)
    }
}

impl From<u64> for Json {
    fn from(value: u64) -> Json {
        Json::Num(value as f64)
    }
}

impl From<usize> for Json {
    fn from(value: usize) -> Json {
        Json::Num(value as f64)
    }
}

impl From<bool> for Json {
    fn from(value: bool) -> Json {
        Json::Bool(value)
    }
}

impl From<&str> for Json {
    fn from(value: &str) -> Json {
        Json::Str(value.to_owned())
    }
}

impl From<String> for Json {
    fn from(value: String) -> Json {
        Json::Str(value)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn accessors_are_typed() {
        let value = Json::object(vec![
            ("name".into(), Json::string("arm")),
            ("dof".into(), Json::from(6)),
            ("flag".into(), Json::from(true)),
            ("list".into(), Json::array(vec![Json::Null, Json::from(2)])),
        ]);
        assert_eq!(value.get("name").and_then(Json::as_str), Some("arm"));
        assert_eq!(value.get("dof").and_then(Json::as_i64), Some(6));
        assert_eq!(value.get("flag").and_then(Json::as_bool), Some(true));
        assert_eq!(value.get("missing"), None);
        assert_eq!(value.get("name").and_then(Json::as_f64), None);
        assert_eq!(
            value
                .get("list")
                .and_then(|v| v.index(1))
                .and_then(Json::as_f64),
            Some(2.0)
        );
        assert_eq!(value.get("list").map(Json::len), Some(2));
    }

    #[test]
    fn non_finite_numbers_become_null() {
        assert!(Json::number(f64::NAN).is_null());
        assert!(Json::number(f64::INFINITY).is_null());
        assert_eq!(Json::number(1.5).as_f64(), Some(1.5));
    }

    #[test]
    fn integral_check_rejects_fractions_and_overflow() {
        assert_eq!(Json::from(2.0).as_i64(), Some(2));
        assert_eq!(Json::from(2.5).as_i64(), None);
        assert_eq!(Json::from(1e300).as_i64(), None);
        assert_eq!(Json::from(-3.0).as_i64(), Some(-3));
    }

    #[test]
    fn each_visits_array_in_order() {
        let value = Json::array(vec![Json::from(1), Json::from(2), Json::from(3)]);
        let mut seen = Vec::new();
        value.each(|index, item| seen.push((index, item.as_i64().unwrap_or(-1))));
        assert_eq!(seen, vec![(0, 1), (1, 2), (2, 3)]);
    }

    #[test]
    fn type_names_are_stable() {
        assert_eq!(Json::Null.type_name(), "null");
        assert_eq!(Json::from("x").type_name(), "string");
        assert_eq!(Json::array(Vec::new()).type_name(), "array");
        assert_eq!(Json::object(Vec::new()).type_name(), "object");
    }
}
