//! Rule engine — IF condition(observations) THEN action.
//!
//! Rules are stored in a heapless Vec, sorted by priority (high first).
//! The condition language covers >80% of embedded agent use-cases with
//! simple enum variants — no parser required.
use heapless::Vec;
use serde::{Deserialize, Serialize};

use crate::observation::{Action, Observation, Value};

/// Predicate evaluated against the current observation snapshot.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum Condition {
    /// observation[source].value.as_int() > threshold
    GreaterThan { source: u8, threshold: i32 },
    /// observation[source].value.as_int() < threshold
    LessThan { source: u8, threshold: i32 },
    /// observation[source].value == expected
    Equals { source: u8, expected: Value },
    /// Always fires (useful for periodic actions).
    Always,
}

/// A rule: IF condition THEN action, with priority and cooldown.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Rule {
    /// Higher priority rules are evaluated first.
    pub priority: u8,
    pub condition: Condition,
    pub action: Action,
    /// Minimum milliseconds between firings (0 = fire every tick).
    pub cooldown_ms: u64,
    /// Last time this rule fired (updated automatically).
    pub last_fired_ms: u64,
}

/// Evaluates rules against observations and produces a list of actions.
pub struct RuleEngine {
    rules: Vec<Rule, 32>,
}

impl RuleEngine {
    pub fn new() -> Self {
        Self { rules: Vec::new() }
    }

    /// Add a rule. Rules are kept sorted by priority descending.
    pub fn add(&mut self, rule: Rule) {
        self.rules.push(rule).ok().expect("rule engine full (max 32)");
        self.rules
            .sort_unstable_by(|a, b| b.priority.cmp(&a.priority));
    }

    /// Evaluate all rules; return actions whose conditions hold and whose
    /// cooldowns have elapsed.
    pub fn evaluate(
        &mut self,
        observations: &[Observation],
        now_ms: u64,
    ) -> Vec<Action, 16> {
        let mut actions: Vec<Action, 16> = Vec::new();
        for rule in self.rules.iter_mut() {
            if now_ms.saturating_sub(rule.last_fired_ms) < rule.cooldown_ms {
                continue;
            }
            if eval_condition(&rule.condition, observations) {
                let _ = actions.push(rule.action.clone());
                rule.last_fired_ms = now_ms;
            }
        }
        actions
    }

    pub fn rule_count(&self) -> u8 {
        self.rules.len() as u8
    }
}

impl Default for RuleEngine {
    fn default() -> Self {
        Self::new()
    }
}

fn eval_condition(cond: &Condition, obs: &[Observation]) -> bool {
    match cond {
        Condition::Always => true,
        Condition::GreaterThan { source, threshold } => obs
            .iter()
            .find(|o| o.source == *source)
            .and_then(|o| o.value.as_int())
            .map(|v| v > *threshold)
            .unwrap_or(false),
        Condition::LessThan { source, threshold } => obs
            .iter()
            .find(|o| o.source == *source)
            .and_then(|o| o.value.as_int())
            .map(|v| v < *threshold)
            .unwrap_or(false),
        Condition::Equals { source, expected } => obs
            .iter()
            .find(|o| o.source == *source)
            .map(|o| &o.value == expected)
            .unwrap_or(false),
    }
}
