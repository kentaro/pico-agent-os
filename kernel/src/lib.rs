//! pico-agent-os kernel — AI agent runtime for embedded systems.
//!
//! ## Architecture
//! ```text
//! ┌─────────────────────────────────────────────────┐
//! │  scheduler::run_with_kv()   (observe→reason→act) │
//! │  ┌──────────┐ ┌───────────┐ ┌─────────────────┐ │
//! │  │ToolRegistry│ │RuleEngine│ │  FlashKv        │ │
//! │  │ fn ptrs  │ │ priority  │ │  log-structured  │ │
//! │  └──────────┘ └───────────┘ └─────────────────┘ │
//! │  ┌─────────────────────────────────────────────┐ │
//! │  │  JSON-over-UART protocol (LineReader)        │ │
//! │  └─────────────────────────────────────────────┘ │
//! └─────────────────────────────────────────────────┘
//!            ↕ HAL traits (zero-cost generics)
//! ┌──────────────┐            ┌──────────────────────┐
//! │  pico/       │            │  mac/                │
//! │  RP2040 HAL  │            │  std simulation HAL  │
//! └──────────────┘            └──────────────────────┘
//! ```
#![no_std]

pub mod flash_kv;
pub mod observation;
pub mod protocol;
pub mod rule;
pub mod scheduler;
pub mod tool;
