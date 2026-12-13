//! Zero-allocation MIDI 1.0 byte-stream parser and typed message representation.
//!
//! Handles the complete MIDI 1.0 wire protocol:
//! - Channel Voice messages (`0x80`–`0xEF`) with full Running Status support.
//! - System Common messages (`0xF0`–`0xF7`), which clear Running Status.
//! - System Exclusive (`0xF0` … `0xF7`) framing, including implicit termination on any
//!   non-Real-Time status byte.
//! - System Real-Time messages (`0xF8`–`0xFF`), which may be interleaved at any point
//!   without disturbing Running Status or an in-progress Channel Voice / SysEx message.

use core::fmt;

/// Maximum number of SysEx payload bytes stored in a single zero-alloc [`SysExData`] frame
/// (excluding the leading `0xF0` and trailing `0xF7` framing bytes).
pub const MAX_SYSEX_PAYLOAD: usize = 256;

/// Fixed-capacity System Exclusive payload buffer (excluding `0xF0` and `0xF7`).
#[derive(Clone, Copy)]
pub struct SysExData {
    bytes: [u8; MAX_SYSEX_PAYLOAD],
    len: u16,
    truncated: bool,
}

impl SysExData {
    /// Creates an empty SysEx payload.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            bytes: [0; MAX_SYSEX_PAYLOAD],
            len: 0,
            truncated: false,
        }
    }

    /// Creates a [`SysExData`] from a byte slice, setting `truncated` if it exceeds
    /// [`MAX_SYSEX_PAYLOAD`].
    #[must_use]
    pub fn from_slice(src: &[u8]) -> Self {
        let mut out = Self::new();
        let copy_len = if src.len() > MAX_SYSEX_PAYLOAD {
            out.truncated = true;
            MAX_SYSEX_PAYLOAD
        } else {
            src.len()
        };
        out.bytes[..copy_len].copy_from_slice(&src[..copy_len]);
        out.len = copy_len as u16;
        out
    }

    /// Appends one payload data byte (`0x00..=0x7F`), marking the frame truncated if full.
    pub fn push(&mut self, byte: u8) {
        let len = self.len as usize;
        if len < MAX_SYSEX_PAYLOAD {
            self.bytes[len] = byte;
            self.len += 1;
        } else {
            self.truncated = true;
        }
    }

    /// Returns the captured payload bytes (without `0xF0` / `0xF7`).
    #[must_use]
    pub fn as_slice(&self) -> &[u8] {
        &self.bytes[..self.len as usize]
    }

    /// Returns the number of stored payload bytes.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.len as usize
    }

    /// Returns `true` if the payload is empty.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Returns `true` if the incoming SysEx exceeded [`MAX_SYSEX_PAYLOAD`] bytes.
    #[must_use]
    pub const fn is_truncated(&self) -> bool {
        self.truncated
    }
}

impl Default for SysExData {
    fn default() -> Self {
        Self::new()
    }
}

impl PartialEq for SysExData {
    fn eq(&self, other: &Self) -> bool {
        self.truncated == other.truncated && self.as_slice() == other.as_slice()
    }
}

impl Eq for SysExData {}

impl fmt::Debug for SysExData {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("SysExData")
            .field("bytes", &self.as_slice())
            .field("truncated", &self.truncated)
            .finish()
    }
}

/// MIDI 1.0 System Real-Time single-byte messages (`0xF8`–`0xFF`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RealTimeMessage {
    /// `0xF8`: Timing Clock (24 pulses per quarter note).
    TimingClock,
    /// `0xFA`: Start sequence.
    Start,
    /// `0xFB`: Continue sequence.
    Continue,
    /// `0xFC`: Stop sequence.
    Stop,
    /// `0xFE`: Active Sensing keep-alive.
    ActiveSensing,
    /// `0xFF`: System Reset.
    SystemReset,
    /// `0xF9` or `0xFD`: Undefined/reserved real-time status byte.
    Undefined(u8),
}

impl RealTimeMessage {
    /// Decodes a real-time status byte (`0xF8..=0xFF`).
    #[must_use]
    pub const fn from_status(byte: u8) -> Self {
        match byte {
            0xF8 => Self::TimingClock,
            0xFA => Self::Start,
            0xFB => Self::Continue,
            0xFC => Self::Stop,
            0xFE => Self::ActiveSensing,
            0xFF => Self::SystemReset,
            other => Self::Undefined(other),
        }
    }

    /// Encodes back into its MIDI 1.0 status byte.
    #[must_use]
    pub const fn to_status(self) -> u8 {
        match self {
            Self::TimingClock => 0xF8,
            Self::Start => 0xFA,
            Self::Continue => 0xFB,
            Self::Stop => 0xFC,
            Self::ActiveSensing => 0xFE,
            Self::SystemReset => 0xFF,
            Self::Undefined(b) => b,
        }
    }
}

/// A compact, parsed MIDI 1.0 message (`<= 8` bytes).
///
/// System Exclusive payloads are not stored inline in the enum; they are delivered via
/// [`MidiSink::on_sysex`] and remain accessible via [`MidiParser::last_sysex`] or
/// [`crate::Mpu401::last_sysex`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MidiMessage {
    /// `0x8n kk vv`: Note Off on channel `0..=15`.
    NoteOff {
        /// MIDI channel (`0..=15`).
        channel: u8,
        /// Key / note number (`0..=127`).
        note: u8,
        /// Release velocity (`0..=127`).
        velocity: u8,
    },
    /// `0x9n kk vv`: Note On on channel `0..=15` (velocity `0` is conventionally Note Off).
    NoteOn {
        /// MIDI channel (`0..=15`).
        channel: u8,
        /// Key / note number (`0..=127`).
        note: u8,
        /// Attack velocity (`0..=127`).
        velocity: u8,
    },
    /// `0xAn kk pp`: Polyphonic Key Pressure (Aftertouch).
    PolyAftertouch {
        /// MIDI channel (`0..=15`).
        channel: u8,
        /// Key / note number (`0..=127`).
        note: u8,
        /// Pressure value (`0..=127`).
        pressure: u8,
    },
    /// `0xBn cc vv`: Control Change.
    ControlChange {
        /// MIDI channel (`0..=15`).
        channel: u8,
        /// Controller number (`0..=127`).
        controller: u8,
        /// Controller value (`0..=127`).
        value: u8,
    },
    /// `0xCn pp`: Program Change.
    ProgramChange {
        /// MIDI channel (`0..=15`).
        channel: u8,
        /// Program / patch number (`0..=127`).
        program: u8,
    },
    /// `0xDn pp`: Channel Pressure (Aftertouch).
    ChannelAftertouch {
        /// MIDI channel (`0..=15`).
        channel: u8,
        /// Pressure value (`0..=127`).
        pressure: u8,
    },
    /// `0xEn ll mm`: Pitch Bend Change (`0..=16383`, center `8192`).
    PitchBend {
        /// MIDI channel (`0..=15`).
        channel: u8,
        /// 14-bit unsigned pitch bend value `((msb as u16) << 7) | (lsb as u16)`.
        value: u16,
    },
    /// `0xF0 ... 0xF7`: System Exclusive message metadata.
    ///
    /// Inspect the payload bytes via [`MidiSink::on_sysex`], [`MidiParser::last_sysex`],
    /// or [`crate::Mpu401::last_sysex`].
    SysEx {
        /// Number of payload bytes captured (up to [`MAX_SYSEX_PAYLOAD`]).
        len: u16,
        /// `true` if the incoming SysEx exceeded [`MAX_SYSEX_PAYLOAD`] bytes.
        truncated: bool,
    },
    /// `0xF1 dd`: MIDI Time Code Quarter Frame.
    MtcQuarterFrame(u8),
    /// `0xF2 ll mm`: Song Position Pointer (14-bit MIDI beats).
    SongPositionPointer(u16),
    /// `0xF3 ss`: Song Select (`0..=127`).
    SongSelect(u8),
    /// `0xF6`: Tune Request.
    TuneRequest,
    /// `0xF8`–`0xFF`: System Real-Time message.
    RealTime(RealTimeMessage),
}

/// Consumer of outbound MIDI bytes, parsed [`MidiMessage`] events, and SysEx payloads.
pub trait MidiSink {
    /// Called for every raw MIDI byte transmitted to MIDI OUT.
    fn on_raw_byte(&mut self, byte: u8) {
        let _ = byte;
    }

    /// Called whenever a complete [`MidiMessage`] is parsed from the MIDI OUT stream.
    fn on_message(&mut self, message: MidiMessage) {
        let _ = message;
    }

    /// Called whenever a complete System Exclusive (`0xF0` … `0xF7`) payload is parsed.
    ///
    /// `data` contains the captured payload bytes excluding `0xF0` and `0xF7` (up to
    /// [`MAX_SYSEX_PAYLOAD`] bytes).
    fn on_sysex(&mut self, data: &[u8]) {
        let _ = data;
    }
}

/// A no-op [`MidiSink`] that discards all bytes and messages.
#[derive(Clone, Copy, Debug, Default)]
pub struct NullSink;

impl MidiSink for NullSink {}

/// Returns the expected number of data bytes for a non-SysEx, non-Real-Time MIDI status byte,
/// or `None` if the status byte is SysEx (`0xF0`/`0xF7`), Real-Time (`0xF8..=0xFF`), or
/// undefined (`0xF4`/`0xF5`).
#[must_use]
pub const fn expected_data_bytes(status: u8) -> Option<u8> {
    match status & 0xF0 {
        0x80 | 0x90 | 0xA0 | 0xB0 | 0xE0 => Some(2),
        0xC0 | 0xD0 => Some(1),
        0xF0 => match status {
            0xF1 | 0xF3 => Some(1),
            0xF2 => Some(2),
            0xF6 => Some(0),
            _ => None,
        },
        _ => None,
    }
}

/// Zero-allocation MIDI 1.0 byte-stream state machine.
#[derive(Clone, Debug)]
pub struct MidiParser {
    /// Active Channel Voice running status (`0x80..=0xEF`), or `0` if cleared.
    running_status: u8,
    /// Status byte of the message currently being assembled (Channel Voice or System Common).
    active_status: u8,
    /// Number of data bytes expected for `active_status`.
    expected_len: u8,
    /// Number of data bytes collected so far.
    data_len: u8,
    /// Collected data bytes (at most 2 for non-SysEx messages).
    data: [u8; 2],
    /// Whether the parser is currently inside a `0xF0 ... 0xF7` SysEx message.
    in_sysex: bool,
    /// Accumulated SysEx payload.
    sysex: SysExData,
}

impl Default for MidiParser {
    fn default() -> Self {
        Self::new()
    }
}

impl MidiParser {
    /// Creates a new MIDI byte-stream parser in its initial reset state.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            running_status: 0,
            active_status: 0,
            expected_len: 0,
            data_len: 0,
            data: [0; 2],
            in_sysex: false,
            sysex: SysExData::new(),
        }
    }

    /// Resets the parser, clearing running status and any in-progress message.
    pub fn reset(&mut self) {
        self.running_status = 0;
        self.active_status = 0;
        self.expected_len = 0;
        self.data_len = 0;
        self.data = [0; 2];
        self.in_sysex = false;
        self.sysex = SysExData::new();
    }

    /// Returns the current Channel Voice running status byte, or `None` if cleared.
    #[must_use]
    pub const fn running_status(&self) -> Option<u8> {
        if self.running_status >= 0x80 {
            Some(self.running_status)
        } else {
            None
        }
    }

    /// Returns `true` if currently accumulating a System Exclusive (`0xF0` … `0xF7`) frame.
    #[must_use]
    pub const fn in_sysex(&self) -> bool {
        self.in_sysex
    }

    /// Returns the payload bytes (excluding `0xF0` and `0xF7`) of the most recently completed
    /// System Exclusive frame, or an empty slice if none has completed or a new SysEx is in
    /// progress.
    #[must_use]
    pub fn last_sysex(&self) -> &[u8] {
        if self.in_sysex {
            &[]
        } else {
            self.sysex.as_slice()
        }
    }

    /// Returns `true` if the most recently completed System Exclusive frame was truncated.
    #[must_use]
    pub const fn last_sysex_truncated(&self) -> bool {
        !self.in_sysex && self.sysex.is_truncated()
    }

    /// Feeds one raw MIDI byte into the parser, invoking `emit` for every completed message.
    ///
    /// A single byte normally emits 0 or 1 message, but an implicit SysEx termination by a
    /// 0-data-byte System Common status (`0xF6` Tune Request) can emit both the terminated
    /// [`MidiMessage::SysEx`] and [`MidiMessage::TuneRequest`].
    pub fn feed_with<F>(&mut self, byte: u8, mut emit: F)
    where
        F: FnMut(MidiMessage),
    {
        self.feed_with_sysex(byte, |msg, _| emit(msg));
    }

    /// Feeds one raw MIDI byte into the parser, invoking `emit` with each completed
    /// [`MidiMessage`] and, for [`MidiMessage::SysEx`], its captured payload slice.
    pub fn feed_with_sysex<F>(&mut self, byte: u8, mut emit: F)
    where
        F: FnMut(MidiMessage, Option<&[u8]>),
    {
        // System Real-Time (0xF8..=0xFF): emit immediately without altering parser state.
        if byte >= 0xF8 {
            emit(
                MidiMessage::RealTime(RealTimeMessage::from_status(byte)),
                None,
            );
            return;
        }

        // Status byte (bit 7 set, 0x80..=0xF7).
        if byte >= 0x80 {
            // If we were inside SysEx, any non-Real-Time status byte terminates it.
            if self.in_sysex {
                self.in_sysex = false;
                let msg = MidiMessage::SysEx {
                    len: self.sysex.len() as u16,
                    truncated: self.sysex.is_truncated(),
                };
                emit(msg, Some(self.sysex.as_slice()));
                if byte == 0xF7 {
                    // Explicit EOX consumed; running status remains cleared.
                    self.running_status = 0;
                    self.active_status = 0;
                    self.expected_len = 0;
                    self.data_len = 0;
                    return;
                }
            }

            if byte == 0xF0 {
                // Start of System Exclusive: clears running status.
                self.running_status = 0;
                self.active_status = 0;
                self.expected_len = 0;
                self.data_len = 0;
                self.in_sysex = true;
                self.sysex = SysExData::new();
                return;
            }

            if byte == 0xF7 {
                // Stray EOX outside SysEx: clear running status and ignore.
                self.running_status = 0;
                self.active_status = 0;
                self.expected_len = 0;
                self.data_len = 0;
                return;
            }

            // Channel Voice (0x80..=0xEF) sets running status; System Common (0xF1..=0xF6) clears it.
            if byte < 0xF0 {
                self.running_status = byte;
            } else {
                self.running_status = 0;
            }

            self.data_len = 0;
            match expected_data_bytes(byte) {
                Some(0) => {
                    self.active_status = 0;
                    self.expected_len = 0;
                    if byte == 0xF6 {
                        emit(MidiMessage::TuneRequest, None);
                    }
                }
                Some(n) => {
                    self.active_status = byte;
                    self.expected_len = n;
                }
                None => {
                    // Undefined status bytes (0xF4, 0xF5): ignore.
                    self.active_status = 0;
                    self.expected_len = 0;
                }
            }
            return;
        }

        // Data byte (0x00..=0x7F).
        if self.in_sysex {
            self.sysex.push(byte);
            return;
        }

        // If no active message, adopt Running Status if present.
        if self.active_status == 0 {
            if self.running_status >= 0x80 && self.running_status < 0xF0 {
                self.active_status = self.running_status;
                self.expected_len = expected_data_bytes(self.running_status).unwrap_or(0);
                self.data_len = 0;
            } else {
                // Orphan data byte with no status: discard.
                return;
            }
        }

        if self.expected_len == 0 {
            return;
        }

        self.data[self.data_len as usize] = byte;
        self.data_len += 1;

        if self.data_len >= self.expected_len {
            let status = self.active_status;
            let d0 = self.data[0];
            let d1 = self.data[1];
            self.data_len = 0;
            // System Common messages do not repeat via running status.
            if status >= 0xF0 {
                self.active_status = 0;
                self.expected_len = 0;
            }
            if let Some(msg) = decode_message(status, d0, d1) {
                emit(msg, None);
            }
        }
    }

    /// Convenience wrapper around [`feed_with`](Self::feed_with) returning the last message
    /// completed by this byte (if any).
    pub fn feed(&mut self, byte: u8) -> Option<MidiMessage> {
        let mut last = None;
        self.feed_with(byte, |msg| last = Some(msg));
        last
    }
}

fn decode_message(status: u8, d0: u8, d1: u8) -> Option<MidiMessage> {
    let channel = status & 0x0F;
    match status & 0xF0 {
        0x80 => Some(MidiMessage::NoteOff {
            channel,
            note: d0,
            velocity: d1,
        }),
        0x90 => Some(MidiMessage::NoteOn {
            channel,
            note: d0,
            velocity: d1,
        }),
        0xA0 => Some(MidiMessage::PolyAftertouch {
            channel,
            note: d0,
            pressure: d1,
        }),
        0xB0 => Some(MidiMessage::ControlChange {
            channel,
            controller: d0,
            value: d1,
        }),
        0xC0 => Some(MidiMessage::ProgramChange {
            channel,
            program: d0,
        }),
        0xD0 => Some(MidiMessage::ChannelAftertouch {
            channel,
            pressure: d0,
        }),
        0xE0 => Some(MidiMessage::PitchBend {
            channel,
            value: ((d1 as u16) << 7) | (d0 as u16),
        }),
        0xF0 => match status {
            0xF1 => Some(MidiMessage::MtcQuarterFrame(d0)),
            0xF2 => Some(MidiMessage::SongPositionPointer(
                ((d1 as u16) << 7) | (d0 as u16),
            )),
            0xF3 => Some(MidiMessage::SongSelect(d0)),
            0xF6 => Some(MidiMessage::TuneRequest),
            _ => None,
        },
        _ => None,
    }
}
