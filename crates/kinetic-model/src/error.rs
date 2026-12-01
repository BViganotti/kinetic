//! A single, allocation-light error type for model and geometry validation.

use std::fmt;

/// An error produced while validating a model, scene or geometry value.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ModelError {
    pub message: String,
}

impl ModelError {
    pub fn new(message: impl Into<String>) -> ModelError {
        ModelError {
            message: message.into(),
        }
    }
}

impl fmt::Display for ModelError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str(&self.message)
    }
}

impl std::error::Error for ModelError {}

/// Convenient result alias for model construction.
pub type ModelResult<T> = Result<T, ModelError>;
