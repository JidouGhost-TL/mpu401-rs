//! Pure Rust, zero-dependency, `#![no_std]` model of the **Roland MPU-401 / NEC MPU-PC98II**
//! MIDI interface controller (`0xE0D0`/`0xE0D2` on NEC PC-98, `0x0330`/`0x0331` on IBM PC),
//! paired with a zero-allocation MIDI 1.0 byte-stream parser.
//!
//! # Features
//! - **Zero dependencies** (`[dependencies]` is empty).
//! - **`#![no_std]` compatible**: `default = ["std"]`, `std = ["alloc"]`, `alloc = []`.
//! - **`#![forbid(unsafe_code)]`**.
//! - **Dual operating modes**: full **UART** (`0x3F`) pass-through and **Intelligent** mode
//!   command/ACK/8-track sequencer/clock-to-host state machine.
//! - **Zero-alloc MIDI 1.0 parser** ([`MidiParser`]) handling Running Status, Real-Time
//!   message interleaving, and SysEx framing.
//!
//! # Quickstart
//! ```rust
//! use mpu401::{cmd, proto, status, MidiMessage, Mpu401};
//!
//! let mut mpu = Mpu401::new();
//! // Reset probe (matching NEC PC-98 MPU-PC98II 0xE0D2 / 0xE0D0 sequence)
//! assert_eq!(mpu.read_status() & status::DRR, 0);
//! mpu.write_command(cmd::RESET);
//! assert_eq!(mpu.read_status() & status::DSR, 0);
//! assert_eq!(mpu.read_data(), proto::ACK);
//!
//! // Enter UART mode and transmit a Note On
//! mpu.write_command(cmd::ENTER_UART_MODE);
//! assert_eq!(mpu.read_data(), proto::ACK);
//! mpu.write_data(0x90);
//! mpu.write_data(60);
//! mpu.write_data(100);
//! assert_eq!(
//!     mpu.pop_midi_message(),
//!     Some(MidiMessage::NoteOn { channel: 0, note: 60, velocity: 100 })
//! );
//! ```

#![cfg_attr(not(feature = "std"), no_std)]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

#[cfg(feature = "alloc")]
extern crate alloc;

pub mod commands;
pub mod midi;
pub mod mpu;
pub mod queue;

pub use commands::{cmd, ports, proto, status};
pub use midi::{
    expected_data_bytes, MidiMessage, MidiParser, MidiSink, NullSink, RealTimeMessage, SysExData,
    MAX_SYSEX_PAYLOAD,
};
pub use mpu::{
    ClockSource, MetronomeMode, Mode, Mpu401, FIRMWARE_REVISION, FIRMWARE_VERSION, NUM_TRACKS,
    RX_QUEUE_CAPACITY, TX_BYTE_CAPACITY, TX_MESSAGE_CAPACITY,
};
pub use queue::{ByteQueue, RingQueue};

#[cfg(feature = "alloc")]
pub use alloc_sink::VecSink;

#[cfg(feature = "alloc")]
mod alloc_sink {
    use alloc::vec::Vec;

    use crate::midi::{MidiMessage, MidiSink};

    /// An `alloc`-backed [`MidiSink`] that records all raw outbound MIDI bytes, parsed
    /// [`MidiMessage`] events, and System Exclusive payloads into [`Vec`] buffers.
    #[derive(Clone, Debug, Default, PartialEq, Eq)]
    pub struct VecSink {
        /// All raw bytes emitted to MIDI OUT.
        pub raw_bytes: Vec<u8>,
        /// All structured MIDI messages parsed from the MIDI OUT stream.
        pub messages: Vec<MidiMessage>,
        /// All completed System Exclusive payloads (excluding `0xF0` and `0xF7`).
        pub sysex: Vec<Vec<u8>>,
    }

    impl VecSink {
        /// Creates an empty [`VecSink`].
        #[must_use]
        pub fn new() -> Self {
            Self::default()
        }

        /// Clears the raw byte buffer, parsed message list, and SysEx payload list.
        pub fn clear(&mut self) {
            self.raw_bytes.clear();
            self.messages.clear();
            self.sysex.clear();
        }
    }

    impl MidiSink for VecSink {
        fn on_raw_byte(&mut self, byte: u8) {
            self.raw_bytes.push(byte);
        }

        fn on_message(&mut self, message: MidiMessage) {
            self.messages.push(message);
        }

        fn on_sysex(&mut self, data: &[u8]) {
            self.sysex.push(data.to_vec());
        }
    }
}
