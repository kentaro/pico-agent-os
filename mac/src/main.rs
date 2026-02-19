//! Mac simulation — runs the full agent kernel on macOS using std I/O.
//!
//! ## Demo scenario
//! Three rules are pre-loaded:
//!   1. `temp_sensor (id=0) > 30_000` (30.0°C in fixed-point ×1000)
//!        → LED ON (id=1, SetHigh)  — cooldown 2s
//!   2. `temp_sensor (id=0) < 20_000` (20.0°C)
//!        → LED OFF (id=1, SetLow)  — cooldown 2s
//!   3. Always, every 1s
//!        → print timestamp to UART (id=2, WriteByte('\n'))
//!
//! ## UART protocol (stdin/stdout)
//! Type JSON commands followed by Enter:
//!   {"cmd":"ping"}
//!   {"cmd":"obs"}
//!   {"cmd":"get","key":1}
//!   {"cmd":"put","key":1,"val":{"Int":42}}
//!   {"cmd":"rules"}

extern crate std;

use std::io::{self, BufRead, Write};
use std::sync::atomic::{AtomicBool, AtomicI32, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use hal::{
    Delay, FlashOps, Hal, InputPin, Instant as HalInstant, OutputPin, UartRead, UartWrite,
};
use kernel::{
    flash_kv::FlashKv,
    observation::{Action, Command, Observation, Value},
    rule::{Condition, Rule, RuleEngine},
    scheduler::run_with_kv,
    tool::{Tool, ToolRegistry},
};

// ── Shared state (simulated hardware) ────────────────────────────────────────

/// Simulated temperature sensor reading (fixed-point ×1000).
/// Updated by a background thread that generates a sine wave.
static SIM_TEMP: AtomicI32 = AtomicI32::new(25_000); // 25.0°C

/// Simulated LED state.
static SIM_LED: AtomicBool = AtomicBool::new(false);

// ── Mac HAL ───────────────────────────────────────────────────────────────────

pub struct MacFlash {
    data: std::vec::Vec<u8>,
}

impl MacFlash {
    fn new() -> Self {
        // Simulate 64KB of erased flash (all 0xFF)
        Self {
            data: std::vec![0xFF; 65536],
        }
    }
}

impl FlashOps for MacFlash {
    unsafe fn erase_sector(&mut self, sector_offset: usize) {
        let end = (sector_offset + Self::SECTOR_SIZE).min(self.data.len());
        self.data[sector_offset..end].fill(0xFF);
    }

    unsafe fn program_page(&mut self, page_offset: usize, buf: &[u8; 256]) {
        let end = (page_offset + 256).min(self.data.len());
        let len = end - page_offset;
        // RP2040 flash: can only clear bits (AND semantics during program)
        for (dst, &src) in self.data[page_offset..end].iter_mut().zip(buf[..len].iter()) {
            *dst &= src;
        }
    }

    fn read(&self, offset: usize, buf: &mut [u8]) {
        let end = (offset + buf.len()).min(self.data.len());
        let len = end - offset;
        buf[..len].copy_from_slice(&self.data[offset..end]);
    }
}

pub struct MacPin {
    id: u8,
    state: bool,
}

impl OutputPin for MacPin {
    fn set_high(&mut self) {
        self.state = true;
        if self.id == 1 {
            SIM_LED.store(true, Ordering::Relaxed);
            eprintln!("[LED] ON  (pin {})", self.id);
        }
    }
    fn set_low(&mut self) {
        self.state = false;
        if self.id == 1 {
            SIM_LED.store(false, Ordering::Relaxed);
            eprintln!("[LED] OFF (pin {})", self.id);
        }
    }
}

impl InputPin for MacPin {
    fn is_high(&self) -> bool {
        self.state
    }
}

pub struct MacUart {
    /// Bytes pending to be read by the kernel (filled by stdin thread)
    rx: std::sync::Arc<std::sync::Mutex<std::collections::VecDeque<u8>>>,
}

impl UartWrite for MacUart {
    fn write_byte(&mut self, b: u8) {
        std::io::stdout().write_all(&[b]).ok();
    }
    fn write_bytes(&mut self, buf: &[u8]) {
        std::io::stdout().write_all(buf).ok();
        std::io::stdout().flush().ok();
    }
}

impl UartRead for MacUart {
    fn read_byte(&mut self) -> Option<u8> {
        self.rx.lock().ok()?.pop_front()
    }
}

pub struct MacTimer {
    start: Instant,
}

impl Delay for MacTimer {
    fn delay_ms(&mut self, ms: u32) {
        thread::sleep(Duration::from_millis(ms as u64));
    }
}

impl HalInstant for MacTimer {
    fn now_us(&self) -> u64 {
        self.start.elapsed().as_micros() as u64
    }
}

pub struct MacHal {
    pins: [MacPin; 4],
    uart: MacUart,
    timer: MacTimer,
    flash: Option<MacFlash>,
}

impl Hal for MacHal {
    type Pin = MacPin;
    type Uart = MacUart;
    type Timer = MacTimer;
    type Flash = MacFlash;

    fn pin(&mut self, id: u8) -> &mut Self::Pin {
        &mut self.pins[(id as usize).min(3)]
    }

    fn uart(&mut self) -> &mut Self::Uart {
        &mut self.uart
    }

    fn timer(&mut self) -> &mut Self::Timer {
        &mut self.timer
    }

    fn flash(&mut self) -> &mut Self::Flash {
        self.flash.as_mut().expect("flash already taken")
    }
}

impl MacHal {
    fn new(rx: std::sync::Arc<std::sync::Mutex<std::collections::VecDeque<u8>>>) -> Self {
        Self {
            pins: [
                MacPin { id: 0, state: false },
                MacPin { id: 1, state: false },
                MacPin { id: 2, state: false },
                MacPin { id: 3, state: false },
            ],
            uart: MacUart { rx },
            timer: MacTimer { start: Instant::now() },
            flash: Some(MacFlash::new()),
        }
    }

    fn take_flash(&mut self) -> MacFlash {
        self.flash.take().expect("flash already taken")
    }
}

// ── Tool functions ────────────────────────────────────────────────────────────

/// Tool 0: temperature sensor (returns fixed-point i32 ×1000)
fn sense_temp(id: u8, now_ms: u64) -> Observation {
    let temp = SIM_TEMP.load(Ordering::Relaxed);
    Observation {
        source: id,
        timestamp_ms: now_ms,
        value: Value::Int(temp),
    }
}
fn act_temp(_: &Action) -> bool { false } // read-only sensor

/// Tool 1: LED actuator
fn sense_led(id: u8, now_ms: u64) -> Observation {
    Observation {
        source: id,
        timestamp_ms: now_ms,
        value: Value::Bool(SIM_LED.load(Ordering::Relaxed)),
    }
}
fn act_led(action: &Action) -> bool {
    match &action.command {
        Command::SetHigh => SIM_LED.store(true, Ordering::Relaxed),
        Command::SetLow  => SIM_LED.store(false, Ordering::Relaxed),
        _ => return false,
    }
    eprintln!("[LED] {}", if SIM_LED.load(Ordering::Relaxed) { "ON" } else { "OFF" });
    true
}

/// Tool 2: UART log — "act" prints a heartbeat line to stderr
fn sense_noop(id: u8, now_ms: u64) -> Observation {
    Observation { source: id, timestamp_ms: now_ms, value: Value::None }
}
fn act_heartbeat(action: &Action) -> bool {
    if let Command::WriteByte(_) = action.command {
        let temp = SIM_TEMP.load(Ordering::Relaxed);
        eprintln!(
            "[HEARTBEAT] temp={:.1}°C  led={}",
            temp as f64 / 1000.0,
            if SIM_LED.load(Ordering::Relaxed) { "on" } else { "off" }
        );
        return true;
    }
    false
}

// ── Main ──────────────────────────────────────────────────────────────────────

fn main() {
    eprintln!("pico-agent-os  (Mac simulation)");
    eprintln!("────────────────────────────────");
    eprintln!("Commands (type and press Enter):");
    eprintln!("  {{\"cmd\":\"ping\"}}");
    eprintln!("  {{\"cmd\":\"obs\"}}");
    eprintln!("  {{\"cmd\":\"get\",\"key\":1}}");
    eprintln!("  {{\"cmd\":\"put\",\"key\":1,\"val\":{{\"Int\":42}}}}");
    eprintln!("  {{\"cmd\":\"rules\"}}");
    eprintln!();

    // ── Shared RX queue (stdin → kernel) ─────────────────────────────────
    let rx_queue: std::sync::Arc<std::sync::Mutex<std::collections::VecDeque<u8>>> =
        std::sync::Arc::new(std::sync::Mutex::new(Default::default()));
    let rx_clone = rx_queue.clone();

    // Background thread: reads stdin lines and pushes to RX queue
    thread::spawn(move || {
        let stdin = io::stdin();
        for line in stdin.lock().lines() {
            if let Ok(line) = line {
                let mut q = rx_clone.lock().unwrap();
                for b in line.bytes() {
                    q.push_back(b);
                }
                q.push_back(b'\n');
            }
        }
    });

    // Background thread: simulates temperature as a sine wave
    thread::spawn(|| {
        let mut t = 0.0f64;
        loop {
            // Oscillate between 15°C and 35°C
            let temp = 25_000.0 + 10_000.0 * (t * 0.05).sin();
            SIM_TEMP.store(temp as i32, Ordering::Relaxed);
            t += 1.0;
            thread::sleep(Duration::from_millis(500));
        }
    });

    // ── Tool registry ─────────────────────────────────────────────────────
    let mut tools = ToolRegistry::new();
    tools.register(Tool { id: 0, name: "temp_sensor", sense: sense_temp, act: act_temp });
    tools.register(Tool { id: 1, name: "led",         sense: sense_led,  act: act_led });
    tools.register(Tool { id: 2, name: "heartbeat",   sense: sense_noop, act: act_heartbeat });

    // ── Rule engine ───────────────────────────────────────────────────────
    let mut engine = RuleEngine::new();

    // Rule 1: temp > 30°C → LED ON
    engine.add(Rule {
        priority: 10,
        condition: Condition::GreaterThan { source: 0, threshold: 30_000 },
        action: Action { target: 1, command: Command::SetHigh },
        cooldown_ms: 2000,
        last_fired_ms: 0,
    });

    // Rule 2: temp < 20°C → LED OFF
    engine.add(Rule {
        priority: 10,
        condition: Condition::LessThan { source: 0, threshold: 20_000 },
        action: Action { target: 1, command: Command::SetLow },
        cooldown_ms: 2000,
        last_fired_ms: 0,
    });

    // Rule 3: Always → heartbeat every 1s
    engine.add(Rule {
        priority: 1,
        condition: Condition::Always,
        action: Action { target: 2, command: Command::WriteByte(b'\n') },
        cooldown_ms: 1000,
        last_fired_ms: 0,
    });

    // ── HAL + KV ──────────────────────────────────────────────────────────
    let mut hal = MacHal::new(rx_queue);
    let flash = hal.take_flash();
    let kv = FlashKv::init(flash);

    // ── Run! ──────────────────────────────────────────────────────────────
    run_with_kv(hal, tools, engine, kv);
}
