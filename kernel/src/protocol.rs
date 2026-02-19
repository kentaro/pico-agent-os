//! JSON-over-UART protocol.
//!
//! Messages are newline-delimited JSON. The agent polls UART on every tick and
//! processes one complete line per tick.
//!
//! ## Request format
//! ```json
//! {"cmd":"ping"}
//! {"cmd":"obs"}
//! {"cmd":"get","key":42}
//! {"cmd":"put","key":42,"val":{"Int":7}}
//! {"cmd":"rules"}
//! ```
use heapless::{String, Vec};
use serde::{Deserialize, Serialize};

use crate::observation::Value;

/// Incoming command from host.
#[derive(Debug, Deserialize)]
pub struct Request {
    pub cmd: String<16>,
    /// Present for "get" / "put"
    #[serde(default)]
    pub key: Option<u8>,
    /// Present for "put"
    #[serde(default)]
    pub val: Option<Value>,
}

/// Outgoing response to host.
#[derive(Debug, Serialize)]
pub struct Response {
    pub ok: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub error: Option<&'static str>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub data: Option<ResponseData>,
}

impl Response {
    pub fn ok(data: ResponseData) -> Self {
        Self {
            ok: true,
            error: None,
            data: Some(data),
        }
    }
    pub fn err(msg: &'static str) -> Self {
        Self {
            ok: false,
            error: Some(msg),
            data: None,
        }
    }
    pub fn ack() -> Self {
        Self {
            ok: true,
            error: None,
            data: None,
        }
    }
}

#[derive(Debug, Serialize)]
pub enum ResponseData {
    Pong,
    Value(Value),
    Rules(u8),
    Observations(Vec<ObsDto, 16>),
}

/// DTO for a single observation in JSON output.
#[derive(Debug, Serialize)]
pub struct ObsDto {
    pub source: u8,
    pub ts: u64,
    pub val: Value,
}

/// Accumulates UART bytes until `\n`, then returns the complete line.
pub struct LineReader {
    buf: Vec<u8, 256>,
    ready: bool,
}

impl LineReader {
    pub fn new() -> Self {
        Self {
            buf: Vec::new(),
            ready: false,
        }
    }

    /// Feed one byte. Returns `Some(line)` when a newline is received.
    pub fn feed(&mut self, b: u8) -> Option<&[u8]> {
        if b == b'\n' || b == b'\r' {
            if !self.buf.is_empty() {
                self.ready = true;
                return Some(self.buf.as_slice());
            }
            return None;
        }
        if self.buf.len() < self.buf.capacity() {
            let _ = self.buf.push(b);
        }
        None
    }

    pub fn clear(&mut self) {
        self.buf.clear();
        self.ready = false;
    }
}

impl Default for LineReader {
    fn default() -> Self {
        Self::new()
    }
}
