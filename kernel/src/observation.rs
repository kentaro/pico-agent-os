//! Core observation and action types that flow through the agent loop.
use heapless::String;
use serde::{Deserialize, Serialize};

/// Maximum length for string values and keys.
pub const MAX_STR: usize = 32;

/// Tagged union of observable / storable value types.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum Value {
    Bool(bool),
    Int(i32),
    Float(i32), // stored as fixed-point (×1000) to avoid libm in no_std
    Str(String<MAX_STR>),
    None,
}

impl Value {
    /// Interpret this value as an integer for condition evaluation.
    pub fn as_int(&self) -> Option<i32> {
        match self {
            Value::Int(v) => Some(*v),
            Value::Bool(b) => Some(*b as i32),
            Value::Float(v) => Some(*v / 1000),
            _ => None,
        }
    }
}

/// A sensor reading produced by a tool's `sense` function.
#[derive(Debug, Clone, Serialize)]
pub struct Observation {
    /// ID of the tool that produced this observation.
    pub source: u8,
    /// Milliseconds since boot.
    pub timestamp_ms: u64,
    /// The observed value.
    pub value: Value,
}

/// Command issued to an actuator tool.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum Command {
    SetHigh,
    SetLow,
    WriteByte(u8),
    WriteStr(String<MAX_STR>),
    StoreKv {
        key: u8,
        value: Value,
    },
    LoadKv {
        key: u8,
    },
    Noop,
}

/// An action dispatched to a specific tool.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Action {
    /// ID of the target tool.
    pub target: u8,
    pub command: Command,
}
