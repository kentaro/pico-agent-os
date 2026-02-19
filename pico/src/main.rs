//! RP2040 firmware — USB CDC serial + internal temp sensor + LED blink demo.
//!
//! ## What you'll see
//! - Onboard LED blinks every 500ms (rule engine driven)
//! - `cat /dev/ttyACM0` on pi02 → JSON status line every 1 second:
//!   {"ok":true,"data":{"Observations":[{"source":0,"ts":...,"val":{"Int":25123}},...]}
//!
//! ## Protocol (via pi02)
//!   echo '{"cmd":"ping"}' > /dev/ttyACM0 ; cat /dev/ttyACM0
//!   echo '{"cmd":"obs"}'  > /dev/ttyACM0 ; cat /dev/ttyACM0
#![no_std]
#![no_main]

// Second-stage bootloader — REQUIRED for RP2040 to boot from flash.
// Without this 256-byte section, the Pico crashes immediately and falls
// back to BOOTSEL (mass storage) mode.
#[link_section = ".boot2"]
#[used]
pub static BOOT2: [u8; 256] = rp2040_boot2::BOOT_LOADER_W25Q080;

use cortex_m_rt::entry;
use embedded_hal::{
    adc::OneShot,
    digital::v2::{InputPin as EhInput, OutputPin as EhOutput},
};
use fugit::HertzU32;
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
    usb::UsbBus,
    Clock,
};
use usb_device::{class_prelude::*, prelude::*};
use usbd_serial::{SerialPort, USB_CLASS_CDC};

// ── USB globals ('static required by UsbBusAllocator) ────────────────────

static mut USB_BUS: Option<UsbBusAllocator<UsbBus>> = None;
static mut USB_DEV: Option<UsbDevice<'static, UsbBus>> = None;
static mut USB_SERIAL: Option<SerialPort<'static, UsbBus>> = None;

// ── Sensor/actuator shared state ─────────────────────────────────────────

static mut LED_STATE: bool = false;
static mut LAST_TEMP_MC: i32 = 25_000; // millidegrees Celsius

// ── HAL: LED pin ─────────────────────────────────────────────────────────

type LedGpio = rp_hal::gpio::Pin<rp_hal::gpio::bank0::Gpio25, FunctionSio<SioOutput>, PullDown>;

pub struct PicoPin(LedGpio);

impl OutputPin for PicoPin {
    fn set_high(&mut self) {
        let _ = EhOutput::set_high(&mut self.0);
    }
    fn set_low(&mut self) {
        let _ = EhOutput::set_low(&mut self.0);
    }
}
impl InputPin for PicoPin {
    fn is_high(&self) -> bool {
        EhInput::is_high(&self.0).unwrap_or(false)
    }
}

// ── HAL: USB CDC serial ───────────────────────────────────────────────────
//
// Polling happens inside delay_ms so USB stays alive throughout the main loop.

pub struct PicoUsbUart;

/// Poll the USB device, flush pending writes.
fn usb_poll() {
    unsafe {
        if let (Some(dev), Some(serial)) = (USB_DEV.as_mut(), USB_SERIAL.as_mut()) {
            dev.poll(&mut [serial]);
        }
    }
}

impl UartWrite for PicoUsbUart {
    fn write_byte(&mut self, b: u8) {
        unsafe {
            if let Some(serial) = USB_SERIAL.as_mut() {
                // Retry until the byte is accepted by the USB buffer.
                loop {
                    usb_poll();
                    match serial.write(&[b]) {
                        Ok(0) | Err(_) => usb_poll(),
                        Ok(_) => break,
                    }
                }
            }
        }
    }
}

impl UartRead for PicoUsbUart {
    fn read_byte(&mut self) -> Option<u8> {
        unsafe {
            usb_poll();
            if let Some(serial) = USB_SERIAL.as_mut() {
                let mut buf = [0u8; 1];
                if serial.read(&mut buf).map(|n| n > 0).unwrap_or(false) {
                    return Some(buf[0]);
                }
            }
        }
        None
    }
}

// ── HAL: Timer ────────────────────────────────────────────────────────────

pub struct PicoTimer(rp_hal::Timer);

impl Delay for PicoTimer {
    fn delay_ms(&mut self, ms: u32) {
        let end = self.0.get_counter().ticks() + (ms as u64) * 1_000;
        while self.0.get_counter().ticks() < end {
            usb_poll(); // keep USB alive during waits
        }
    }
}

impl HalInstant for PicoTimer {
    fn now_us(&self) -> u64 {
        self.0.get_counter().ticks()
    }
}

// ── HAL: Flash ────────────────────────────────────────────────────────────

const KV_BASE: u32 = 0x001F_0000; // last 64KB of 2MB flash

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
        let base = (0x1000_0000u32 + KV_BASE + offset as u32) as *const u8;
        for (i, b) in buf.iter_mut().enumerate() {
            *b = unsafe { base.add(i).read_volatile() };
        }
    }
}

// ── HAL struct ────────────────────────────────────────────────────────────

pub struct PicoHal {
    led: PicoPin,
    uart: PicoUsbUart,
    timer: PicoTimer,
}

impl Hal for PicoHal {
    type Pin = PicoPin;
    type Uart = PicoUsbUart;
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

// ADC globals — initialized in main, read in sense_temp
static mut ADC_HANDLE: Option<rp_hal::Adc> = None;
static mut TEMP_SENSE: Option<rp_hal::adc::TempSense> = None;

/// Convert 12-bit ADC reading to millidegrees Celsius (×1000).
/// Formula from RP2040 datasheet: T = 27 - (Vbe - 0.706) / 0.001721
fn adc_to_temp_mc(raw: u16) -> i32 {
    let vbe_mv = raw as i64 * 3300 / 4096;
    (27_000 - (vbe_mv - 706) * 1_000_000 / 1721) as i32
}

/// Tool 0: RP2040 internal temperature sensor
fn sense_temp(id: u8, now_ms: u64) -> Observation {
    let temp = unsafe {
        if let (Some(adc), Some(sens)) = (ADC_HANDLE.as_mut(), TEMP_SENSE.as_mut()) {
            let raw: u16 = OneShot::read(adc, sens).unwrap_or(2048);
            let mc = adc_to_temp_mc(raw);
            LAST_TEMP_MC = mc;
            mc
        } else {
            LAST_TEMP_MC
        }
    };
    Observation {
        source: id,
        timestamp_ms: now_ms,
        value: Value::Int(temp),
    }
}
fn act_temp(_: &Action) -> bool {
    false // read-only
}

/// Tool 1: onboard LED (GPIO 25)
fn sense_led(id: u8, now_ms: u64) -> Observation {
    Observation {
        source: id,
        timestamp_ms: now_ms,
        value: Value::Bool(unsafe { LED_STATE }),
    }
}
fn act_led(action: &Action) -> bool {
    let new_state = match action.command {
        Command::SetHigh => true,
        Command::SetLow => false,
        _ => return false,
    };
    unsafe {
        LED_STATE = new_state;
        // Drive GPIO25 directly
        if let Some(sio) = (0xd000_0000usize as *mut u32).as_mut() {
            // Use SIO GPIO_OUT_SET / GPIO_OUT_CLR (offset 0x14 / 0x18)
            let gpio_base = 0xd000_0000usize;
            let set_ptr = (gpio_base + 0x14) as *mut u32;
            let clr_ptr = (gpio_base + 0x18) as *mut u32;
            let mask: u32 = 1 << 25;
            if new_state {
                set_ptr.write_volatile(mask);
            } else {
                clr_ptr.write_volatile(mask);
            }
        }
    }
    true
}

/// Tool 2: heartbeat — writes JSON status to USB serial every 1s
fn sense_hb(id: u8, now_ms: u64) -> Observation {
    Observation {
        source: id,
        timestamp_ms: now_ms,
        value: Value::None,
    }
}
fn act_heartbeat(_: &Action) -> bool {
    // Write a compact status line to USB CDC serial
    let temp = unsafe { LAST_TEMP_MC };
    let led = unsafe { LED_STATE };

    // Format: {"temp":25.123,"led":true}\n
    let mut buf = [0u8; 64];
    let mut pos = 0usize;

    macro_rules! push_str {
        ($s:expr) => {
            for b in $s.as_bytes() {
                if pos < buf.len() {
                    buf[pos] = *b;
                    pos += 1;
                }
            }
        };
    }

    push_str!("{\"temp\":");
    // temp is millidegrees; print as XX.XXX
    let sign = if temp < 0 { -1i32 } else { 1i32 };
    let abs = (temp * sign) as u32;
    let int_part = abs / 1000;
    let frac_part = abs % 1000;

    // integer part
    if sign < 0 {
        if pos < buf.len() {
            buf[pos] = b'-';
            pos += 1;
        }
    }
    let int_str = uint_to_buf(int_part);
    for &c in int_str.iter().filter(|&&c| c != 0) {
        if pos < buf.len() {
            buf[pos] = c;
            pos += 1;
        }
    }
    if pos < buf.len() {
        buf[pos] = b'.';
        pos += 1;
    }
    let frac_str = uint_to_buf_3(frac_part);
    for &c in &frac_str {
        if pos < buf.len() {
            buf[pos] = c;
            pos += 1;
        }
    }

    push_str!(",\"led\":");
    push_str!(if led { "true" } else { "false" });
    push_str!("}\n");

    unsafe {
        if let Some(serial) = USB_SERIAL.as_mut() {
            let _ = serial.write(&buf[..pos]);
        }
        usb_poll();
    }
    true
}

/// Format u32 as decimal digits (up to 5 digits), zero-padded unused slots = 0.
fn uint_to_buf(mut n: u32) -> [u8; 5] {
    let mut buf = [0u8; 5];
    let mut i = 4i32;
    if n == 0 {
        buf[4] = b'0';
        return buf;
    }
    while n > 0 && i >= 0 {
        buf[i as usize] = b'0' + (n % 10) as u8;
        n /= 10;
        i -= 1;
    }
    buf
}

/// Format u32 as exactly 3 decimal digits (for fractional part).
fn uint_to_buf_3(n: u32) -> [u8; 3] {
    [
        b'0' + ((n / 100) % 10) as u8,
        b'0' + ((n / 10) % 10) as u8,
        b'0' + (n % 10) as u8,
    ]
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

    // ── Timer (must init before clocks.usb_clock is moved) ───────────
    let timer = rp_hal::Timer::new(pac.TIMER, &mut pac.RESETS, &clocks);

    // ── USB CDC setup ─────────────────────────────────────────────────
    unsafe {
        USB_BUS = Some(UsbBusAllocator::new(UsbBus::new(
            pac.USBCTRL_REGS,
            pac.USBCTRL_DPRAM,
            clocks.usb_clock, // moves usb_clock — must be after timer init
            true,
            &mut pac.RESETS,
        )));
        let bus = USB_BUS.as_ref().unwrap();
        USB_SERIAL = Some(SerialPort::new(bus));
        USB_DEV = Some(
            UsbDeviceBuilder::new(bus, UsbVidPid(0x16c0, 0x27dd))
                .device_class(USB_CLASS_CDC)
                .build(),
        );
    }

    // ── ADC (internal temp sensor) ────────────────────────────────────
    let mut adc = rp_hal::Adc::new(pac.ADC, &mut pac.RESETS);
    let temp_sensor = adc.take_temp_sensor().unwrap();
    unsafe {
        ADC_HANDLE = Some(adc);
        TEMP_SENSE = Some(temp_sensor);
    }

    let hal = PicoHal {
        led: PicoPin(led_pin),
        uart: PicoUsbUart,
        timer: PicoTimer(timer),
    };

    // ── Tool registry ─────────────────────────────────────────────────
    let mut tools = ToolRegistry::new();
    tools.register(Tool {
        id: 0,
        name: "temp",
        sense: sense_temp,
        act: act_temp,
    });
    tools.register(Tool {
        id: 1,
        name: "led",
        sense: sense_led,
        act: act_led,
    });
    tools.register(Tool {
        id: 2,
        name: "heartbeat",
        sense: sense_hb,
        act: act_heartbeat,
    });

    // ── Rule engine ───────────────────────────────────────────────────

    let mut engine = RuleEngine::new();

    // LED blink: OFF → ON every 500ms
    engine.add(Rule {
        priority: 5,
        condition: Condition::Equals {
            source: 1,
            expected: Value::Bool(false),
        },
        action: Action {
            target: 1,
            command: Command::SetHigh,
        },
        cooldown_ms: 500,
        last_fired_ms: 0,
    });

    // LED blink: ON → OFF every 500ms
    engine.add(Rule {
        priority: 5,
        condition: Condition::Equals {
            source: 1,
            expected: Value::Bool(true),
        },
        action: Action {
            target: 1,
            command: Command::SetLow,
        },
        cooldown_ms: 500,
        last_fired_ms: 250, // offset by 250ms so they don't fire simultaneously
    });

    // Heartbeat: print status JSON every 1 second
    engine.add(Rule {
        priority: 1,
        condition: Condition::Always,
        action: Action {
            target: 2,
            command: Command::WriteByte(b'\n'),
        },
        cooldown_ms: 1000,
        last_fired_ms: 0,
    });

    // ── KV store ──────────────────────────────────────────────────────
    let kv = FlashKv::init(PicoFlash);

    // ── Go! ───────────────────────────────────────────────────────────
    run_with_kv(hal, tools, engine, kv);
}
