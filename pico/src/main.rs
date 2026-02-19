//! RP2040 firmware entry point.
//!
//! Implements the HAL traits for the Raspberry Pi Pico board and launches
//! the agent kernel.
//!
//! ## Wiring
//! - GPIO 25 (onboard LED): LED tool (id=1)
//! - GPIO 26 (ADC0): temperature sensor (id=0) — connect NTC thermistor
//! - UART0 (TX=GPIO 0, RX=GPIO 1): JSON protocol
#![no_std]
#![no_main]

use cortex_m_rt::entry;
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
use panic_halt as _;
use rp2040_hal::{
    self as rp_hal,
    clocks::ClockSource,
    gpio::{FunctionSio, PullDown, SioOutput},
    pac,
    uart::{DataBits, StopBits, UartConfig},
    Clock,
};

// ── RP2040 HAL ───────────────────────────────────────────────────────────────

type LedPin = rp_hal::gpio::Pin<rp_hal::gpio::bank0::Gpio25, FunctionSio<SioOutput>, PullDown>;

pub struct PicoPin {
    pin: LedPin,
}

impl OutputPin for PicoPin {
    fn set_high(&mut self) { self.pin.set_high(); }
    fn set_low(&mut self)  { self.pin.set_low(); }
}

impl InputPin for PicoPin {
    fn is_high(&self) -> bool { self.pin.is_high() }
}

// UART type alias
type PicoUartPeripheral = rp_hal::uart::UartPeripheral<
    rp_hal::uart::Enabled,
    pac::UART0,
    (
        rp_hal::gpio::Pin<rp_hal::gpio::bank0::Gpio0, rp_hal::gpio::FunctionUart, PullDown>,
        rp_hal::gpio::Pin<rp_hal::gpio::bank0::Gpio1, rp_hal::gpio::FunctionUart, PullDown>,
    ),
>;

pub struct PicoUart(PicoUartPeripheral);

impl UartWrite for PicoUart {
    fn write_byte(&mut self, b: u8) {
        while self.0.write_raw(&[b]).is_err() {}
    }
}

impl UartRead for PicoUart {
    fn read_byte(&mut self) -> Option<u8> {
        let mut buf = [0u8; 1];
        self.0.read_raw(&mut buf).ok().map(|_| buf[0])
    }
}

pub struct PicoTimer {
    timer: rp_hal::Timer,
}

impl Delay for PicoTimer {
    fn delay_ms(&mut self, ms: u32) {
        cortex_m::asm::delay(ms * 125_000); // ~1ms at 125MHz
    }
}

impl HalInstant for PicoTimer {
    fn now_us(&self) -> u64 {
        self.timer.get_counter().ticks()
    }
}

/// Flash ops backed by RP2040 ROM functions.
/// KV region starts at offset 0x1F0000 (last 64KB of 2MB flash).
pub struct PicoFlash;

const KV_BASE: u32 = 0x001F_0000; // offset from flash start (for ROM calls)

impl FlashOps for PicoFlash {
    unsafe fn erase_sector(&mut self, sector_offset: usize) {
        // Must disable interrupts and exit XIP before flash operations.
        cortex_m::interrupt::free(|_| {
            let addr = (KV_BASE as usize + sector_offset) as u32;
            rp2040_hal::rom_data::connect_internal_flash();
            rp2040_hal::rom_data::flash_exit_xip();
            rp2040_hal::rom_data::flash_range_erase(addr, 4096, 1 << 16, 0xD8);
            rp2040_hal::rom_data::flash_flush_cache();
            rp2040_hal::rom_data::flash_enter_cmd_xip();
        });
    }

    unsafe fn program_page(&mut self, page_offset: usize, buf: &[u8; 256]) {
        cortex_m::interrupt::free(|_| {
            let addr = (KV_BASE as usize + page_offset) as u32;
            rp2040_hal::rom_data::connect_internal_flash();
            rp2040_hal::rom_data::flash_exit_xip();
            rp2040_hal::rom_data::flash_range_program(addr, buf.as_ptr(), 256);
            rp2040_hal::rom_data::flash_flush_cache();
            rp2040_hal::rom_data::flash_enter_cmd_xip();
        });
    }

    fn read(&self, offset: usize, buf: &mut [u8]) {
        // XIP: flash is memory-mapped at 0x10000000.
        let base = (0x1000_0000u32 + KV_BASE + offset as u32) as *const u8;
        for (i, b) in buf.iter_mut().enumerate() {
            *b = unsafe { base.add(i).read_volatile() };
        }
    }
}

pub struct PicoHal {
    led: PicoPin,
    uart: PicoUart,
    timer: PicoTimer,
}

impl Hal for PicoHal {
    type Pin = PicoPin;
    type Uart = PicoUart;
    type Timer = PicoTimer;
    type Flash = PicoFlash;

    fn pin(&mut self, _id: u8) -> &mut Self::Pin { &mut self.led }
    fn uart(&mut self) -> &mut Self::Uart { &mut self.uart }
    fn timer(&mut self) -> &mut Self::Timer { &mut self.timer }
    fn flash(&mut self) -> &mut Self::Flash { unimplemented!("use PicoFlash directly") }
}

// ── Tool functions ────────────────────────────────────────────────────────────

// LED state — stored in a static to share between sense/act
static mut LED_STATE: bool = false;

fn sense_led(id: u8, now_ms: u64) -> Observation {
    Observation {
        source: id,
        timestamp_ms: now_ms,
        value: Value::Bool(unsafe { LED_STATE }),
    }
}

fn act_led(action: &Action) -> bool {
    // Actual GPIO toggle happens in the HAL, here we just track state.
    // In a real impl you'd use a critical-section-guarded global GPIO handle.
    match action.command {
        Command::SetHigh => unsafe { LED_STATE = true },
        Command::SetLow  => unsafe { LED_STATE = false },
        _ => return false,
    }
    true
}

fn sense_noop(id: u8, now_ms: u64) -> Observation {
    Observation { source: id, timestamp_ms: now_ms, value: Value::None }
}

fn act_noop(_: &Action) -> bool { true }

// ── Entry point ───────────────────────────────────────────────────────────────

#[entry]
fn main() -> ! {
    let mut pac = pac::Peripherals::take().unwrap();
    let _core = pac::CorePeripherals::take().unwrap();

    let mut watchdog = rp_hal::watchdog::Watchdog::new(pac.WATCHDOG);
    let clocks = rp_hal::clocks::init_clocks_and_plls(
        12_000_000u32,
        pac.XOSC,
        pac.CLOCKS,
        pac.PLL_SYS,
        pac.PLL_USB,
        &mut pac.RESETS,
        &mut watchdog,
    )
    .ok()
    .unwrap();

    let sio = rp_hal::sio::Sio::new(pac.SIO);
    let pins = rp_hal::gpio::Pins::new(
        pac.IO_BANK0,
        pac.PADS_BANK0,
        sio.gpio_bank0,
        &mut pac.RESETS,
    );

    let led_pin = pins.gpio25.into_push_pull_output();

    let uart_pins = (
        pins.gpio0.into_function::<rp_hal::gpio::FunctionUart>(),
        pins.gpio1.into_function::<rp_hal::gpio::FunctionUart>(),
    );
    let uart = rp_hal::uart::UartPeripheral::new(pac.UART0, uart_pins, &mut pac.RESETS)
        .enable(
            UartConfig::new(115_200u32.Hz(), DataBits::Eight, None, StopBits::One),
            clocks.peripheral_clock.freq(),
        )
        .unwrap();

    let timer = rp_hal::Timer::new(pac.TIMER, &mut pac.RESETS, &clocks);

    let hal = PicoHal {
        led:   PicoPin  { pin: led_pin },
        uart:  PicoUart (uart),
        timer: PicoTimer { timer },
    };

    let mut tools = ToolRegistry::new();
    tools.register(Tool { id: 1, name: "led",       sense: sense_led,  act: act_led  });
    tools.register(Tool { id: 2, name: "heartbeat", sense: sense_noop, act: act_noop });

    let mut engine = RuleEngine::new();
    engine.add(Rule {
        priority: 1,
        condition: Condition::Always,
        action: Action { target: 2, command: Command::Noop },
        cooldown_ms: 1000,
        last_fired_ms: 0,
    });

    let kv = FlashKv::init(PicoFlash);

    run_with_kv(hal, tools, engine, kv);
}
