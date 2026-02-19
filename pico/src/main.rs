//! RP2040 firmware entry point.
//!
//! HAL implementation for Raspberry Pi Pico and agent kernel launcher.
//!
//! ## Wiring
//! - GPIO 25 (onboard LED): LED tool (id=1)
//! - UART0 TX=GPIO 0, RX=GPIO 1 @ 115200 baud: JSON protocol
#![no_std]
#![no_main]

use cortex_m_rt::entry;
use embedded_hal::digital::v2::{InputPin as EhInputPin, OutputPin as EhOutputPin};
use hal::{Delay, FlashOps, Hal, InputPin, Instant as HalInstant, OutputPin, UartRead, UartWrite};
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
    gpio::{FunctionSio, PullDown, SioOutput},
    pac,
    uart::{DataBits, StopBits, UartConfig},
    Clock,
};

// ── GPIO pin type alias ────────────────────────────────────────────────────

type LedPin =
    rp_hal::gpio::Pin<rp_hal::gpio::bank0::Gpio25, FunctionSio<SioOutput>, PullDown>;

pub struct PicoPin(LedPin);

impl OutputPin for PicoPin {
    fn set_high(&mut self) {
        let _ = EhOutputPin::set_high(&mut self.0);
    }
    fn set_low(&mut self) {
        let _ = EhOutputPin::set_low(&mut self.0);
    }
}

impl InputPin for PicoPin {
    fn is_high(&self) -> bool {
        EhInputPin::is_high(&self.0).unwrap_or(false)
    }
}

// ── UART ──────────────────────────────────────────────────────────────────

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

// ── Timer ─────────────────────────────────────────────────────────────────

pub struct PicoTimer(rp_hal::Timer);

impl Delay for PicoTimer {
    fn delay_ms(&mut self, ms: u32) {
        let end = self.0.get_counter().ticks() + (ms as u64) * 1000;
        while self.0.get_counter().ticks() < end {
            cortex_m::asm::nop();
        }
    }
}

impl HalInstant for PicoTimer {
    fn now_us(&self) -> u64 {
        self.0.get_counter().ticks()
    }
}

// ── Flash ─────────────────────────────────────────────────────────────────

/// KV region starts at flash offset 0x1F_0000 (last 64KB of 2MB).
const KV_BASE: u32 = 0x001F_0000;

pub struct PicoFlash;

impl FlashOps for PicoFlash {
    unsafe fn erase_sector(&mut self, sector_offset: usize) {
        let addr = KV_BASE + sector_offset as u32;
        cortex_m::interrupt::free(|_| {
            rp2040_hal::rom_data::connect_internal_flash();
            rp2040_hal::rom_data::flash_exit_xip();
            rp2040_hal::rom_data::flash_range_erase(addr, 4096, 1 << 16, 0xD8);
            rp2040_hal::rom_data::flash_flush_cache();
            rp2040_hal::rom_data::flash_enter_cmd_xip();
        });
    }

    unsafe fn program_page(&mut self, page_offset: usize, buf: &[u8; 256]) {
        let addr = KV_BASE + page_offset as u32;
        cortex_m::interrupt::free(|_| {
            rp2040_hal::rom_data::connect_internal_flash();
            rp2040_hal::rom_data::flash_exit_xip();
            rp2040_hal::rom_data::flash_range_program(addr, buf.as_ptr(), 256);
            rp2040_hal::rom_data::flash_flush_cache();
            rp2040_hal::rom_data::flash_enter_cmd_xip();
        });
    }

    fn read(&self, offset: usize, buf: &mut [u8]) {
        // Flash is memory-mapped (XIP) at 0x1000_0000
        let base = (0x1000_0000u32 + KV_BASE + offset as u32) as *const u8;
        for (i, b) in buf.iter_mut().enumerate() {
            *b = unsafe { base.add(i).read_volatile() };
        }
    }
}

// ── HAL ───────────────────────────────────────────────────────────────────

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

    fn pin(&mut self, _id: u8) -> &mut Self::Pin {
        &mut self.led
    }
    fn uart(&mut self) -> &mut Self::Uart {
        &mut self.uart
    }
    fn timer(&mut self) -> &mut Self::Timer {
        &mut self.timer
    }
    fn flash(&mut self) -> &mut Self::Flash {
        unimplemented!("use PicoFlash directly")
    }
}

// ── Tool functions ────────────────────────────────────────────────────────

static mut LED_STATE: bool = false;

fn sense_led(id: u8, now_ms: u64) -> Observation {
    Observation {
        source: id,
        timestamp_ms: now_ms,
        value: Value::Bool(unsafe { LED_STATE }),
    }
}

fn act_led(action: &Action) -> bool {
    match action.command {
        Command::SetHigh => unsafe { LED_STATE = true },
        Command::SetLow => unsafe { LED_STATE = false },
        _ => return false,
    }
    true
}

fn sense_noop(id: u8, now_ms: u64) -> Observation {
    Observation {
        source: id,
        timestamp_ms: now_ms,
        value: Value::None,
    }
}

fn act_noop(_: &Action) -> bool {
    true
}

// ── Entry ─────────────────────────────────────────────────────────────────

#[entry]
fn main() -> ! {
    let mut pac = pac::Peripherals::take().unwrap();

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
            UartConfig::new(
                fugit::HertzU32::from_raw(115_200),
                DataBits::Eight,
                None,
                StopBits::One,
            ),
            clocks.peripheral_clock.freq(),
        )
        .unwrap();

    let timer = rp_hal::Timer::new(pac.TIMER, &mut pac.RESETS, &clocks);

    let hal = PicoHal {
        led: PicoPin(led_pin),
        uart: PicoUart(uart),
        timer: PicoTimer(timer),
    };

    let mut tools = ToolRegistry::new();
    tools.register(Tool {
        id: 1,
        name: "led",
        sense: sense_led,
        act: act_led,
    });
    tools.register(Tool {
        id: 2,
        name: "heartbeat",
        sense: sense_noop,
        act: act_noop,
    });

    let mut engine = RuleEngine::new();
    engine.add(Rule {
        priority: 1,
        condition: Condition::Always,
        action: Action {
            target: 2,
            command: Command::Noop,
        },
        cooldown_ms: 1000,
        last_fired_ms: 0,
    });

    let kv = FlashKv::init(PicoFlash);

    run_with_kv(hal, tools, engine, kv);
}
