//! Cooperative observe→reason→act scheduler.
//!
//! This is the heart of the agent OS. It ties together the tool registry,
//! rule engine, KV store, and UART protocol into a single 10ms tick loop.
use hal::{Delay, Hal, Instant as HalInstant, UartRead, UartWrite};
use serde_json_core::{from_slice, to_slice};

use crate::{
    flash_kv::FlashKv,
    observation::{Action, Command},
    protocol::{LineReader, ObsDto, Request, Response, ResponseData},
    rule::RuleEngine,
    tool::ToolRegistry,
};

/// Run the agent forever. Never returns.
pub fn run<H: Hal>(
    mut hal: H,
    mut tools: ToolRegistry,
    mut engine: RuleEngine,
) -> ! {
    let flash = hal.flash();
    // Safety: we take ownership of flash here and pass it to FlashKv.
    // This is sound because Hal::flash() returns &mut which we reborrow.
    // On Mac, the flash is a Vec<u8> owned by the Hal struct.
    // We work around the lifetime issue by using a separate init call.
    // (On real hardware, flash init happens in a separate step.)
    let mut kv = init_kv(&mut hal);
    let mut reader = LineReader::new();

    loop {
        let now_ms = hal.timer().now_ms();

        // ── OBSERVE ──────────────────────────────────────────────────────
        let observations = tools.sense_all(now_ms);

        // ── REASON ───────────────────────────────────────────────────────
        let actions = engine.evaluate(&observations, now_ms);

        // ── ACT ──────────────────────────────────────────────────────────
        for action in &actions {
            dispatch_action(action, &tools, &mut kv);
        }

        // ── PROTOCOL (UART) ──────────────────────────────────────────────
        // Drain available bytes and process one complete line per tick.
        let mut line_data: Option<[u8; 256]> = None;
        let mut line_len = 0usize;
        {
            let uart = hal.uart();
            while let Some(b) = uart.read_byte() {
                if let Some(line) = reader.feed(b) {
                    // Copy line out before calling mutable uart methods
                    let mut tmp = [0u8; 256];
                    let len = line.len().min(256);
                    tmp[..len].copy_from_slice(&line[..len]);
                    line_data = Some(tmp);
                    line_len = len;
                    reader.clear();
                    break;
                }
            }
        }

        if let Some(data) = line_data {
            handle_request(
                &data[..line_len],
                &mut kv,
                &observations,
                &engine,
                hal.uart(),
            );
        }

        // ── YIELD ────────────────────────────────────────────────────────
        hal.timer().delay_ms(10);
    }
}

fn init_kv<H: Hal>(hal: &mut H) -> FlashKv<H::Flash>
where
    H::Flash: hal::FlashOps,
{
    // We can't easily borrow flash out of hal while hal is also borrowed.
    // The Mac impl handles this with interior mutability tricks in main.rs.
    // For the scheduler API, we pass flash ownership separately.
    // This function is a stub — actual init is done in platform main.rs.
    // See mac/src/main.rs for the real call pattern.
    unimplemented!("use run_with_kv instead")
}

/// Primary entry point — accepts an already-initialized KV store.
pub fn run_with_kv<H: Hal>(
    mut hal: H,
    mut tools: ToolRegistry,
    mut engine: RuleEngine,
    mut kv: FlashKv<H::Flash>,
) -> ! {
    let mut reader = LineReader::new();

    loop {
        let now_ms = hal.timer().now_ms();

        // ── OBSERVE ──────────────────────────────────────────────────────
        let observations = tools.sense_all(now_ms);

        // ── REASON ───────────────────────────────────────────────────────
        let actions = engine.evaluate(&observations, now_ms);

        // ── ACT ──────────────────────────────────────────────────────────
        for action in &actions {
            dispatch_action(action, &tools, &mut kv);
        }

        // ── PROTOCOL (UART) ──────────────────────────────────────────────
        let mut line_buf = [0u8; 256];
        let mut line_len = 0usize;
        {
            let uart = hal.uart();
            while let Some(b) = uart.read_byte() {
                if let Some(line) = reader.feed(b) {
                    let len = line.len().min(line_buf.len());
                    line_buf[..len].copy_from_slice(&line[..len]);
                    line_len = len;
                    reader.clear();
                    break;
                }
            }
        }

        if line_len > 0 {
            handle_request(
                &line_buf[..line_len],
                &mut kv,
                &observations,
                &engine,
                hal.uart(),
            );
        }

        // ── YIELD ────────────────────────────────────────────────────────
        hal.timer().delay_ms(10);
    }
}

fn dispatch_action<F: hal::FlashOps>(
    action: &Action,
    tools: &ToolRegistry,
    kv: &mut FlashKv<F>,
) {
    match &action.command {
        Command::StoreKv { key, value } => {
            let _ = kv.put(*key, value);
        }
        Command::LoadKv { .. } => {
            // KV reads are done via protocol or returned as observations.
        }
        _ => {
            tools.dispatch(action);
        }
    }
}

fn handle_request<F: hal::FlashOps, U: UartWrite>(
    line: &[u8],
    kv: &mut FlashKv<F>,
    observations: &[crate::observation::Observation],
    engine: &RuleEngine,
    uart: &mut U,
) {
    let response = match from_slice::<Request>(line) {
        Ok((req, _)) => {
            let cmd = req.cmd.as_str();
            match cmd {
                "ping" => Response::ok(ResponseData::Pong),
                "obs" => {
                    let dtos: heapless::Vec<ObsDto, 16> = observations
                        .iter()
                        .map(|o| ObsDto {
                            source: o.source,
                            ts: o.timestamp_ms,
                            val: o.value.clone(),
                        })
                        .collect();
                    Response::ok(ResponseData::Observations(dtos))
                }
                "get" => match req.key {
                    Some(k) => match kv.get(k) {
                        Some(v) => Response::ok(ResponseData::Value(v)),
                        None => Response::err("key not found"),
                    },
                    None => Response::err("missing key"),
                },
                "put" => match (req.key, req.val) {
                    (Some(k), Some(v)) => match kv.put(k, &v) {
                        Ok(_) => Response::ack(),
                        Err(_) => Response::err("write failed"),
                    },
                    _ => Response::err("missing key or val"),
                },
                "rules" => Response::ok(ResponseData::Rules(engine.rule_count())),
                _ => Response::err("unknown command"),
            }
        }
        Err(_) => Response::err("json parse error"),
    };

    let mut out = [0u8; 512];
    if let Ok(n) = to_slice(&response, &mut out) {
        uart.write_bytes(&out[..n]);
        uart.write_byte(b'\n');
    }
}
