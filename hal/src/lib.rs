//! Hardware Abstraction Layer traits for pico-agent-os.
//!
//! The kernel is generic over `H: Hal`. All calls are monomorphized at
//! compile time — zero vtables, zero heap.
#![no_std]

/// Unified HAL trait. Implement this for each platform (RP2040, Mac, …).
pub trait Hal {
    type Pin: OutputPin + InputPin;
    type Uart: UartWrite + UartRead;
    type Timer: Delay + Instant;
    type Flash: FlashOps;

    fn pin(&mut self, id: u8) -> &mut Self::Pin;
    fn uart(&mut self) -> &mut Self::Uart;
    fn timer(&mut self) -> &mut Self::Timer;
    fn flash(&mut self) -> &mut Self::Flash;
}

/// Digital output.
pub trait OutputPin {
    fn set_high(&mut self);
    fn set_low(&mut self);
    fn set(&mut self, high: bool) {
        if high {
            self.set_high();
        } else {
            self.set_low();
        }
    }
}

/// Digital input.
pub trait InputPin {
    fn is_high(&self) -> bool;
    fn is_low(&self) -> bool {
        !self.is_high()
    }
}

/// Blocking byte-level UART write.
pub trait UartWrite {
    fn write_byte(&mut self, b: u8);
    fn write_bytes(&mut self, buf: &[u8]) {
        for &b in buf {
            self.write_byte(b);
        }
    }
}

/// Non-blocking UART read (None = no byte available).
pub trait UartRead {
    fn read_byte(&mut self) -> Option<u8>;
}

/// Blocking millisecond delay.
pub trait Delay {
    fn delay_ms(&mut self, ms: u32);
}

/// Microsecond-resolution monotonic clock.
pub trait Instant {
    fn now_us(&self) -> u64;
    fn now_ms(&self) -> u64 {
        self.now_us() / 1000
    }
}

/// Raw flash sector operations.
/// All offsets are relative to the start of the KV region, not absolute flash.
pub trait FlashOps {
    const SECTOR_SIZE: usize = 4096;
    const REGION_SECTORS: usize = 16; // 64KB
    const PAGE_SIZE: usize = 256;
    const REGION_SIZE: usize = Self::SECTOR_SIZE * Self::REGION_SECTORS;

    /// Erase one 4KB sector. `sector_offset` must be sector-aligned.
    ///
    /// # Safety
    /// On RP2040, caller must disable XIP and interrupts.
    unsafe fn erase_sector(&mut self, sector_offset: usize);

    /// Program one 256-byte page. `page_offset` must be page-aligned.
    ///
    /// # Safety
    /// On RP2040, caller must disable XIP and interrupts.
    unsafe fn program_page(&mut self, page_offset: usize, buf: &[u8; 256]);

    /// Read arbitrary bytes (always safe — no side effects).
    fn read(&self, offset: usize, buf: &mut [u8]);
}
