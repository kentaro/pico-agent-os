//! Log-structured key-value store backed by flash memory.
//!
//! ## Flash Layout
//! The KV region is 64KB (16 × 4KB sectors) at the end of flash.
//! FlashOps offsets are relative to the start of this region.
//!
//! ## Record Wire Format
//! ```text
//! [0]        MAGIC   = 0xA5
//! [1]        key     : u8        (application-defined ID 0–254)
//! [2]        type    : u8        (0=Bool, 1=Int, 2=Float, 3=Str, 0xFF=Tombstone)
//! [3]        val_len : u8        (0–128)
//! [4]        crc8    : u8        (CRC-8/MAXIM over bytes 0..4+val_len)
//! [5..5+len] value bytes
//! ```
//!
//! ## Algorithm
//! - Writes always append to `write_head`.
//! - On boot, scan all records to build an in-RAM `key → offset` index.
//! - When a sector is full, erase it (simple, no compaction for minimality).
use heapless::LinearMap;

use hal::FlashOps;

use crate::observation::Value;

const MAGIC: u8 = 0xA5;

// Value type tags
const TYPE_BOOL: u8 = 0;
const TYPE_INT: u8 = 1;
const TYPE_FLOAT: u8 = 2;
const TYPE_STR: u8 = 3;
const TYPE_TOMBSTONE: u8 = 0xFF;

/// Errors from KV operations.
#[derive(Debug)]
pub enum KvError {
    RegionFull,
    EncodingError,
}

/// Log-structured KV store. `F` is the platform's flash implementation.
pub struct FlashKv<F: FlashOps> {
    flash: F,
    /// Maps key_id → byte offset of latest record (within KV region).
    index: LinearMap<u8, usize, 64>,
    /// Byte offset where the next record will be written.
    write_head: usize,
}

impl<F: FlashOps> FlashKv<F> {
    /// Initialize from flash, scanning all existing records.
    pub fn init(flash: F) -> Self {
        let mut kv = Self {
            flash,
            index: LinearMap::new(),
            write_head: 0,
        };
        kv.scan();
        kv
    }

    /// Scan all records from offset 0, rebuilding the index.
    fn scan(&mut self) {
        let mut offset = 0usize;
        loop {
            if offset + 5 > F::REGION_SIZE {
                break;
            }
            let mut hdr = [0u8; 5];
            self.flash.read(offset, &mut hdr);
            if hdr[0] != MAGIC {
                break; // end of written area (erased flash = 0xFF)
            }
            let key = hdr[1];
            let vtype = hdr[2];
            let vlen = hdr[3] as usize;
            // Skip CRC validation for simplicity (add if production use)
            if vtype == TYPE_TOMBSTONE {
                self.index.remove(&key);
            } else {
                let _ = self.index.insert(key, offset);
            }
            offset += 5 + vlen;
        }
        self.write_head = offset;
    }

    /// Read the value for a key. Returns None if not found.
    pub fn get(&self, key: u8) -> Option<Value> {
        let offset = *self.index.get(&key)?;
        let mut hdr = [0u8; 5];
        self.flash.read(offset, &mut hdr);
        let vtype = hdr[2];
        let vlen = hdr[3] as usize;
        let mut vbuf = [0u8; 128];
        self.flash.read(offset + 5, &mut vbuf[..vlen]);
        decode_value(vtype, &vbuf[..vlen])
    }

    /// Write (or overwrite) a key-value pair.
    pub fn put(&mut self, key: u8, value: &Value) -> Result<(), KvError> {
        let mut payload = [0u8; 128];
        let vlen = encode_value(value, &mut payload).ok_or(KvError::EncodingError)?;
        let vtype = value_type_byte(value);
        self.write_record(key, vtype, &payload[..vlen])
    }

    /// Delete a key by writing a tombstone record.
    pub fn delete(&mut self, key: u8) -> Result<(), KvError> {
        self.write_record(key, TYPE_TOMBSTONE, &[])
    }

    fn write_record(&mut self, key: u8, vtype: u8, payload: &[u8]) -> Result<(), KvError> {
        let record_len = 5 + payload.len();
        if self.write_head + record_len > F::REGION_SIZE {
            return Err(KvError::RegionFull);
        }

        // If we cross a sector boundary, erase the new sector first.
        let cur_sector = self.write_head / F::SECTOR_SIZE;
        let end_sector = (self.write_head + record_len - 1) / F::SECTOR_SIZE;
        if end_sector > cur_sector {
            let sector_base = end_sector * F::SECTOR_SIZE;
            unsafe { self.flash.erase_sector(sector_base) };
        }

        // Build the full record in a 256-byte page buffer (RP2040 requires
        // page-aligned writes, so we pad with 0xFF and write one full page).
        let page_base = (self.write_head / F::PAGE_SIZE) * F::PAGE_SIZE;
        let within_page = self.write_head % F::PAGE_SIZE;

        // We may span two pages if the record straddles a page boundary.
        // For simplicity, write each affected page separately.
        let mut remaining_offset = 0usize;
        let mut flash_offset = self.write_head;

        // Assemble full record bytes
        let mut record = [0u8; 133]; // 5 header + 128 max payload
        record[0] = MAGIC;
        record[1] = key;
        record[2] = vtype;
        record[3] = payload.len() as u8;
        record[4] = crc8(&record[..4 + payload.len()]);
        record[5..5 + payload.len()].copy_from_slice(payload);
        let record = &record[..record_len];

        let mut bytes_written = 0usize;
        while bytes_written < record_len {
            let page_off = (flash_offset / F::PAGE_SIZE) * F::PAGE_SIZE;
            let in_page = flash_offset % F::PAGE_SIZE;

            let mut page = [0xFFu8; 256];
            // Read existing page content (may already have valid data)
            self.flash.read(page_off, &mut page);

            let chunk = (F::PAGE_SIZE - in_page).min(record_len - bytes_written);
            page[in_page..in_page + chunk]
                .copy_from_slice(&record[bytes_written..bytes_written + chunk]);

            unsafe { self.flash.program_page(page_off, &page) };

            bytes_written += chunk;
            flash_offset += chunk;
        }

        let record_start = self.write_head;
        self.write_head += record_len;

        if vtype == TYPE_TOMBSTONE {
            self.index.remove(&key);
        } else {
            let _ = self.index.insert(key, record_start);
        }

        Ok(())
    }

    pub fn used_bytes(&self) -> usize {
        self.write_head
    }
}

// ── Encoding helpers ─────────────────────────────────────────────────────────

fn value_type_byte(v: &Value) -> u8 {
    match v {
        Value::Bool(_) => TYPE_BOOL,
        Value::Int(_) => TYPE_INT,
        Value::Float(_) => TYPE_FLOAT,
        Value::Str(_) => TYPE_STR,
        Value::None => TYPE_TOMBSTONE,
    }
}

fn encode_value(v: &Value, buf: &mut [u8]) -> Option<usize> {
    match v {
        Value::Bool(b) => {
            buf[0] = *b as u8;
            Some(1)
        }
        Value::Int(i) => {
            buf[..4].copy_from_slice(&i.to_le_bytes());
            Some(4)
        }
        Value::Float(f) => {
            buf[..4].copy_from_slice(&f.to_le_bytes());
            Some(4)
        }
        Value::Str(s) => {
            let bytes = s.as_bytes();
            if bytes.len() > buf.len() {
                return None;
            }
            buf[..bytes.len()].copy_from_slice(bytes);
            Some(bytes.len())
        }
        Value::None => Some(0),
    }
}

fn decode_value(vtype: u8, buf: &[u8]) -> Option<Value> {
    match vtype {
        TYPE_BOOL => Some(Value::Bool(buf[0] != 0)),
        TYPE_INT => {
            let b: [u8; 4] = buf[..4].try_into().ok()?;
            Some(Value::Int(i32::from_le_bytes(b)))
        }
        TYPE_FLOAT => {
            let b: [u8; 4] = buf[..4].try_into().ok()?;
            Some(Value::Float(i32::from_le_bytes(b)))
        }
        TYPE_STR => {
            let s = core::str::from_utf8(buf).ok()?;
            let mut hs = heapless::String::new();
            hs.push_str(s).ok()?;
            Some(Value::Str(hs))
        }
        _ => None,
    }
}

/// CRC-8 (polynomial 0x31, init 0x00) — compact, no external crate.
fn crc8(data: &[u8]) -> u8 {
    let mut crc: u8 = 0;
    for &byte in data {
        crc ^= byte;
        for _ in 0..8 {
            if crc & 0x80 != 0 {
                crc = (crc << 1) ^ 0x31;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}
