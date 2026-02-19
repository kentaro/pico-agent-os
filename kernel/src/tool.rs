//! Tool registry — hardware capabilities the agent can invoke.
//!
//! Tools are registered as plain function pointers (not closures), so they
//! live in flash and require no heap allocation.
use heapless::Vec;

use crate::observation::{Action, Observation};

/// A tool: a named sensor/actuator pair.
pub struct Tool {
    pub id: u8,
    pub name: &'static str,
    /// Read current hardware state and produce an Observation.
    pub sense: fn(id: u8, now_ms: u64) -> Observation,
    /// Execute an action on hardware. Returns true on success.
    pub act: fn(action: &Action) -> bool,
}

/// Holds up to 16 registered tools in static storage.
pub struct ToolRegistry {
    tools: Vec<Tool, 16>,
}

impl ToolRegistry {
    pub fn new() -> Self {
        Self { tools: Vec::new() }
    }

    /// Register a new tool. Panics if registry is full.
    pub fn register(&mut self, tool: Tool) {
        self.tools.push(tool).ok().expect("tool registry full");
    }

    /// Poll all sensors and return their latest observations.
    pub fn sense_all(&self, now_ms: u64) -> Vec<Observation, 16> {
        let mut obs = Vec::new();
        for tool in &self.tools {
            let _ = obs.push((tool.sense)(tool.id, now_ms));
        }
        obs
    }

    /// Dispatch an action to the matching tool. Returns true on success.
    pub fn dispatch(&self, action: &Action) -> bool {
        self.tools
            .iter()
            .find(|t| t.id == action.target)
            .map(|t| (t.act)(action))
            .unwrap_or(false)
    }

    pub fn count(&self) -> usize {
        self.tools.len()
    }
}

impl Default for ToolRegistry {
    fn default() -> Self {
        Self::new()
    }
}
