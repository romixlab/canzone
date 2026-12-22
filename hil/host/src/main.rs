//! The PC as the other node of the ID sweep (FEATURES.md Q6, Y7), through SocketCAN: a USB-CAN adapter, or any other
//! CAN interface of Linux.
//!
//! Wiring: CAN_H, CAN_L and GND of the adapter to the board, 120 ohm at both ends of the bus, no other node. Classic
//! CAN at 1 Mbit/s: `ip link set can0 up type can bitrate 1000000`, as root.
//!
//! The board runs a test of `id_sweep_bus`, from `hil/b129` or `hil/b135`:
//!
//! | PC | Board | Start first |
//! |---|---|---|
//! | `cargo run -- receive can0` | `cargo test --test id_sweep_bus -- send_ids` | the PC |
//! | `cargo run -- send can0` | `cargo test --test id_sweep_bus -- receive_every_id` or `receive_through_filters` | either, within 30 s |
//!
//! Two of these programs on a `vcan` interface check each other without hardware, `receive` first.

mod frame;
mod socket;
mod sweep;

use clap::{Parser, Subcommand};
use hil_common::FIRST_FRAME_TIMEOUT_MS;
use hil_common::id_sweep::FRAME_COUNT;
use socket::{CanSocket, OpenError};
use std::error::Error;
use std::process::ExitCode;
use sweep::SweepError;

/// The PC as the other node of the ID sweep of canzone's boards, through a CAN interface at 1 Mbit/s
#[derive(Parser)]
#[command(version = env!("HIL_HOST_VERSION"))]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand)]
enum Command {
    /// Send every ID to a board that runs `receive_every_id` or `receive_through_filters`
    Send {
        /// The CAN interface, `can0` for example
        interface: String,
    },
    /// Check that every ID arrives from a board that runs `send_ids`, start this first
    Receive {
        /// The CAN interface, `can0` for example
        interface: String,
    },
}

/// Why there is no result.
#[derive(Debug, thiserror::Error)]
enum RunError {
    #[error("cannot use the CAN interface")]
    Open(#[from] OpenError),
    #[error("the sweep ended early")]
    Sweep(#[from] SweepError),
}

fn main() -> ExitCode {
    let command = Cli::parse().command;
    println!(
        "wiring: CAN_H, CAN_L, GND to the board, 120 ohm at both ends, no other node; classic CAN at 1 Mbit/s"
    );
    let result = match command {
        Command::Send { interface } => send(&interface),
        Command::Receive { interface } => receive(&interface),
    };
    match result {
        Ok((true, numbers)) => {
            println!("id sweep PASS: {numbers}");
            ExitCode::SUCCESS
        }
        Ok((false, numbers)) => {
            println!("id sweep FAIL: {numbers}");
            ExitCode::FAILURE
        }
        Err(error) => {
            println!("id sweep FAIL: {}", with_causes(&error));
            ExitCode::FAILURE
        }
    }
}

/// Returns whether the sweep passed, and its numbers.
fn send(interface: &str) -> Result<(bool, String), RunError> {
    let mut socket = CanSocket::open(interface)?;
    println!("sending {FRAME_COUNT} IDs on {interface}");
    let sent = sweep::send(&mut socket)?;
    let numbers = format!(
        "{} of {FRAME_COUNT} IDs sent and acknowledged, {} foreign frames",
        sent.frames, sent.foreign
    );
    Ok((sent.foreign == 0, numbers))
}

/// Returns whether the sweep passed, and its numbers.
fn receive(interface: &str) -> Result<(bool, String), RunError> {
    let mut socket = CanSocket::open(interface)?;
    println!(
        "listening on {interface}, start the board within {} s",
        FIRST_FRAME_TIMEOUT_MS / 1000
    );
    let report = sweep::receive(&mut socket)?;
    Ok((report.passed(), report.to_string()))
}

/// The error and what caused it, in one line.
fn with_causes(error: &dyn Error) -> String {
    let mut text = error.to_string();
    let mut cause = error.source();
    while let Some(error) = cause {
        text.push_str(": ");
        text.push_str(&error.to_string());
        cause = error.source();
    }
    text
}
