//! Roland MPU-401 / NEC MPU-PC98II controller state machine.

use crate::commands::{cmd, proto, status};
use crate::midi::{expected_data_bytes, MidiMessage, MidiParser, MidiSink, NullSink};
use crate::queue::{ByteQueue, RingQueue};

/// Number of Intelligent-mode playback tracks supported by the MPU-401.
pub const NUM_TRACKS: usize = 8;

/// Capacity of the host-bound RX queue (bytes readable from `0xE0D0` / `0x0330`).
pub const RX_QUEUE_CAPACITY: usize = 256;

/// Capacity of the outbound raw MIDI byte queue.
pub const TX_BYTE_CAPACITY: usize = 256;

/// Capacity of the outbound parsed [`MidiMessage`] queue.
pub const TX_MESSAGE_CAPACITY: usize = 16;

/// Default firmware version returned by command `0xAC` (v1.5).
pub const FIRMWARE_VERSION: u8 = 0x15;

/// Default firmware revision returned by command `0xAD` (rev 1).
pub const FIRMWARE_REVISION: u8 = 0x01;

/// Denominator for exact rational sequencer clock accumulation: `60_000_000 us/min * 64`.
const TICK_DENOMINATOR: u64 = 60_000_000 * 64;

/// Operating mode of the MPU-401 controller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Intelligent mode: command/ACK protocol, 8-track sequencer, tempo/timebase clocks.
    Intelligent,
    /// UART (dumb pass-through) mode: all data-port writes stream straight to MIDI OUT
    /// until Reset (`0xFF`) is written to the command port.
    Uart,
}

/// Metronome mode configured via commands `0x83`, `0x84`, `0x85`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MetronomeMode {
    /// Metronome disabled (`0x84`).
    Off,
    /// Metronome enabled without accents (`0x83`).
    OnWithoutAccents,
    /// Metronome enabled with accents (`0x85`).
    OnWithAccents,
}

/// Clock synchronization source configured via commands `0x80`–`0x82`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ClockSource {
    /// Internal crystal-derived clock (`0x80`).
    Internal,
    /// FSK tape sync (`0x81`).
    Fsk,
    /// External MIDI clock sync (`0x82`).
    Midi,
}

/// Internal state of data-port (`0xE0D0` / `0x0330`) writes in Intelligent mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum DataInputState {
    /// Not expecting command parameters or track/system data.
    Idle,
    /// Expecting a single parameter byte for an `0xE0`–`0xEF` command.
    CommandParam(u8),
    /// Expecting a MIDI message for track `track` after `0xD0`–`0xD7` (Want to Send Data).
    WantToSendTrack {
        track: usize,
        remaining: u8,
        awaiting_first: bool,
    },
    /// Expecting a System Message (typically SysEx `0xF0 ... 0xF7`) after `0xDF`.
    WantToSendSystem {
        in_sysex: bool,
        remaining: u8,
        awaiting_first: bool,
    },
    /// Expecting a timing byte (`0x00`–`0xF7`, `0xF8` overflow, or `0xFC` end) after a
    /// `0xF0`–`0xF7` Track Data Request was read by the host.
    TrackTiming { track: usize },
    /// Expecting the MIDI message body following a track timing byte.
    TrackMessage {
        track: usize,
        remaining: u8,
        awaiting_first: bool,
    },
}

/// Entry stored in the host-bound RX queue, tagging whether it originated from an
/// Intelligent-mode Track Data Request (`0xF0`..=`0xF7`) rather than external MIDI IN.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct RxEntry {
    byte: u8,
    is_track_request: bool,
}

/// Inline buffer for a pending Intelligent-mode track MIDI event waiting on its delta counter.
#[derive(Clone, Copy, Debug, Default)]
struct PendingTrackEvent {
    bytes: [u8; 3],
    len: u8,
    /// Track running status if `bytes` omits the leading status byte, else `0`.
    running_status: u8,
}

impl PendingTrackEvent {
    const fn empty() -> Self {
        Self {
            bytes: [0; 3],
            len: 0,
            running_status: 0,
        }
    }

    const fn is_empty(&self) -> bool {
        self.len == 0
    }

    fn push(&mut self, byte: u8) {
        let idx = self.len as usize;
        if idx < self.bytes.len() {
            self.bytes[idx] = byte;
            self.len += 1;
        }
    }
}

/// Roland MPU-401 / NEC MPU-PC98II MIDI Interface Controller.
///
/// Zero-dependency, `#![no_std]` hardware state machine supporting both **UART** (`0x3F`)
/// and **Intelligent** modes, 8-track timing counters, clock-to-host IRQs, and a built-in
/// MIDI 1.0 byte-stream parser.
#[derive(Clone, Debug)]
pub struct Mpu401 {
    mode: Mode,
    rx_queue: RingQueue<RxEntry, RX_QUEUE_CAPACITY>,
    tx_bytes: ByteQueue<TX_BYTE_CAPACITY>,
    tx_messages: RingQueue<MidiMessage, TX_MESSAGE_CAPACITY>,
    midi_parser: MidiParser,
    wire_running_status: Option<u8>,

    // Intelligent-mode sequencer & timing configuration
    playing: bool,
    recording: bool,
    tempo_bpm: u8,
    relative_tempo: u8,
    graduation: u8,
    timebase_ppqn: u16,
    active_tracks: u8,
    send_play_counter_mask: u8,
    thru_mask_lo: u8,
    thru_mask_hi: u8,

    // Mode toggles
    clock_source: ClockSource,
    metronome: MetronomeMode,
    metronome_clocks: u8,
    beats_per_measure: u8,
    conductor_enabled: bool,
    bender_enabled: bool,
    midi_thru_enabled: bool,
    clock_to_host_enabled: bool,
    exclusive_to_host_enabled: bool,

    // Clock-to-host divider
    clock_to_host_rate: u8,
    clock_to_host_counter: u16,

    // Per-track counters & state
    track_counters: [u16; NUM_TRACKS],
    track_request_pending: [bool; NUM_TRACKS],
    track_running_status: [u8; NUM_TRACKS],
    pending_track_events: [PendingTrackEvent; NUM_TRACKS],
    record_counter: u8,

    // Exact rational microsecond-to-tick accumulator
    tick_accum: u64,
    total_ticks: u64,

    // Data port input parser for Intelligent mode
    data_input: DataInputState,

    // Last byte latched on the host-facing data bus (returned when RX queue is empty)
    last_rx_byte: u8,

    // Whether an unread command ACK is pending in the RX queue (asserts DRR until read)
    ack_pending: bool,
}

impl Default for Mpu401 {
    fn default() -> Self {
        Self::new()
    }
}

impl Mpu401 {
    /// Creates a new MPU-401 controller in its power-on Intelligent mode state.
    ///
    /// At power-on the RX queue is empty (`DSR = 1`, `DRR = 0`, `read_status() == 0x80`).
    #[must_use]
    pub const fn new() -> Self {
        Self {
            mode: Mode::Intelligent,
            rx_queue: RingQueue::new(),
            tx_bytes: ByteQueue::new(),
            tx_messages: RingQueue::new(),
            midi_parser: MidiParser::new(),
            wire_running_status: None,
            playing: false,
            recording: false,
            tempo_bpm: 100,
            relative_tempo: 0x40,
            graduation: 0,
            timebase_ppqn: 120,
            active_tracks: 0,
            send_play_counter_mask: 0,
            thru_mask_lo: 0xFF,
            thru_mask_hi: 0xFF,
            clock_source: ClockSource::Internal,
            metronome: MetronomeMode::Off,
            metronome_clocks: 24,
            beats_per_measure: 4,
            conductor_enabled: false,
            bender_enabled: false,
            midi_thru_enabled: true,
            clock_to_host_enabled: false,
            exclusive_to_host_enabled: false,
            clock_to_host_rate: 120,
            clock_to_host_counter: 120,
            track_counters: [0; NUM_TRACKS],
            track_request_pending: [false; NUM_TRACKS],
            track_running_status: [0; NUM_TRACKS],
            pending_track_events: [PendingTrackEvent::empty(); NUM_TRACKS],
            record_counter: 0,
            tick_accum: 0,
            total_ticks: 0,
            data_input: DataInputState::Idle,
            last_rx_byte: 0xFF,
            ack_pending: false,
        }
    }

    /// Performs a hardware power-on reset, clearing all queues and returning to Intelligent mode.
    ///
    /// Unlike [`write_command(0xFF)`](Self::write_command), a hardware reset does **not**
    /// enqueue an `0xFE` ACK byte.
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Returns the current operating mode ([`Mode::Intelligent`] or [`Mode::Uart`]).
    #[must_use]
    pub const fn mode(&self) -> Mode {
        self.mode
    }

    /// Returns `true` if Intelligent-mode playback is currently active.
    #[must_use]
    pub const fn is_playing(&self) -> bool {
        self.playing
    }

    /// Returns the configured base tempo in BPM (power-on default: `100`).
    #[must_use]
    pub const fn tempo_bpm(&self) -> u8 {
        self.tempo_bpm
    }

    /// Returns the configured relative tempo multiplier (`0x40` = 1.0x).
    #[must_use]
    pub const fn relative_tempo(&self) -> u8 {
        self.relative_tempo
    }

    /// Returns the configured tempo graduation rate.
    #[must_use]
    pub const fn graduation(&self) -> u8 {
        self.graduation
    }

    /// Returns the configured internal timebase in PPQN (48, 72, 96, 120, 144, 168, or 192).
    #[must_use]
    pub const fn timebase_ppqn(&self) -> u16 {
        self.timebase_ppqn
    }

    /// Returns the 8-bit active tracks mask (`0xEC`).
    #[must_use]
    pub const fn active_tracks(&self) -> u8 {
        self.active_tracks
    }

    /// Returns the current metronome mode.
    #[must_use]
    pub const fn metronome(&self) -> MetronomeMode {
        self.metronome
    }

    /// Returns `true` if the conductor track is enabled (`0x8F`).
    #[must_use]
    pub const fn conductor_enabled(&self) -> bool {
        self.conductor_enabled
    }

    /// Returns `true` if Clock-to-Host (`0xFD`) notifications are enabled (`0x95`).
    #[must_use]
    pub const fn clock_to_host_enabled(&self) -> bool {
        self.clock_to_host_enabled
    }

    /// Returns the current play counter for track `0..8`.
    #[must_use]
    pub const fn track_counter(&self, track: usize) -> u16 {
        if track < NUM_TRACKS {
            self.track_counters[track]
        } else {
            0
        }
    }

    /// Returns the total number of internal sequencer clock ticks elapsed since reset.
    #[must_use]
    pub const fn total_ticks(&self) -> u64 {
        self.total_ticks
    }

    /// Returns the number of unread bytes currently in the host RX queue.
    #[must_use]
    pub const fn rx_len(&self) -> usize {
        self.rx_queue.len()
    }

    /// Returns the number of RX queue overflow events since the last reset.
    #[must_use]
    pub const fn rx_overflow_count(&self) -> u32 {
        self.rx_queue.overflow_count()
    }

    /// Reads the MPU-401 Status port (`0xE0D2` on PC-98, `0x0331` on IBM PC).
    ///
    /// - Bit 7 ([`status::DSR`], `0x80`): `0` when host-readable data is waiting in RX queue,
    ///   `1` when empty.
    /// - Bit 6 ([`status::DRR`], `0x40`): `0` when ready to accept command/data,
    ///   `1` when busy (RX queue full).
    #[must_use]
    pub const fn read_status(&self) -> u8 {
        let mut s = 0u8;
        if self.rx_queue.is_empty() {
            s |= status::DSR;
        }
        if self.rx_queue.is_full() || self.ack_pending {
            s |= status::DRR;
        }
        s
    }

    /// Returns `true` when the MPU-401 is asserting its host IRQ line (unread RX data present).
    #[must_use]
    pub const fn irq_pending(&self) -> bool {
        !self.rx_queue.is_empty()
    }

    /// Reads one byte from the MPU-401 Data port (`0xE0D0` on PC-98, `0x0330` on IBM PC).
    ///
    /// Returns the last latched data-port byte (`0xFF` after power-on reset, or the most
    /// recently popped RX byte such as `0xFE` ACK) when the RX queue is empty. In Intelligent
    /// mode, reading an internally generated track-request byte (`0xF0`–`0xF7`) arms the data
    /// port to receive that track's timing byte and event; external MIDI IN bytes never trigger
    /// track-request state transitions.
    pub fn read_data(&mut self) -> u8 {
        let Some(entry) = self.rx_queue.pop() else {
            return self.last_rx_byte;
        };

        self.last_rx_byte = entry.byte;
        if self.ack_pending && entry.byte == proto::ACK {
            self.ack_pending = false;
        }

        if entry.is_track_request && self.mode == Mode::Intelligent {
            let track = (entry.byte - proto::TRACK_REQUEST_BASE) as usize;
            if track < NUM_TRACKS {
                self.data_input = DataInputState::TrackTiming { track };
            }
        }

        entry.byte
    }

    /// Writes a command byte to the MPU-401 Command port (`0xE0D2` on PC-98, `0x0331` on IBM PC).
    pub fn write_command(&mut self, command: u8) {
        let mut sink = NullSink;
        self.write_command_with(command, &mut sink);
    }

    /// Writes a command byte to the Command port, forwarding any generated MIDI OUT traffic
    /// to `sink` in addition to the internal outbound queues.
    pub fn write_command_with(&mut self, command: u8, sink: &mut impl MidiSink) {
        // Reset (0xFF) is honored in both Intelligent and UART modes.
        if command == cmd::RESET {
            self.reset();
            self.push_rx(proto::ACK);
            return;
        }

        // In UART mode, all commands other than Reset (0xFF) are ignored.
        if self.mode == Mode::Uart {
            return;
        }

        // Cancel any incomplete Intelligent-mode parameter input when a new command arrives.
        if let DataInputState::TrackMessage { track, .. } = self.data_input {
            self.pending_track_events[track] = PendingTrackEvent::empty();
        }
        self.data_input = DataInputState::Idle;

        match command {
            // Enter UART mode
            cmd::ENTER_UART_MODE => {
                self.playing = false;
                self.recording = false;
                self.mode = Mode::Uart;
                self.push_rx(proto::ACK);
            }

            // Play / Record transport controls
            cmd::STOP_PLAY => {
                self.playing = false;
                self.push_rx(proto::ACK);
            }
            cmd::START_PLAY => {
                self.playing = true;
                self.tick_accum = 0;
                self.track_request_pending = [false; NUM_TRACKS];
                self.pending_track_events = [PendingTrackEvent::empty(); NUM_TRACKS];
                self.push_rx(proto::ACK);
            }
            cmd::CONTINUE_PLAY => {
                self.playing = true;
                self.push_rx(proto::ACK);
            }
            cmd::STOP_PLAY_AND_RECORD => {
                self.playing = false;
                self.recording = false;
                self.push_rx(proto::ACK);
            }
            cmd::START_RECORD => {
                self.recording = true;
                self.push_rx(proto::ACK);
            }
            cmd::START_PLAY_AND_RECORD => {
                self.playing = true;
                self.recording = true;
                self.tick_accum = 0;
                self.track_request_pending = [false; NUM_TRACKS];
                self.pending_track_events = [PendingTrackEvent::empty(); NUM_TRACKS];
                self.push_rx(proto::ACK);
            }

            // All Play Notes Off (0x30): emit CC 123 (All Notes Off) on all 16 channels
            cmd::ALL_NOTES_OFF => {
                for ch in 0u8..16 {
                    self.emit_midi_byte(0xB0 | ch, sink);
                    self.emit_midi_byte(123, sink);
                    self.emit_midi_byte(0, sink);
                }
                self.push_rx(proto::ACK);
            }

            // Clock sync source
            cmd::CLOCK_INTERNAL => {
                self.clock_source = ClockSource::Internal;
                self.push_rx(proto::ACK);
            }
            cmd::CLOCK_FSK => {
                self.clock_source = ClockSource::Fsk;
                self.push_rx(proto::ACK);
            }
            cmd::CLOCK_MIDI => {
                self.clock_source = ClockSource::Midi;
                self.push_rx(proto::ACK);
            }

            // Metronome
            cmd::METRONOME_ON_NO_ACCENT => {
                self.metronome = MetronomeMode::OnWithoutAccents;
                self.push_rx(proto::ACK);
            }
            cmd::METRONOME_OFF => {
                self.metronome = MetronomeMode::Off;
                self.push_rx(proto::ACK);
            }
            cmd::METRONOME_ON_ACCENT => {
                self.metronome = MetronomeMode::OnWithAccents;
                self.push_rx(proto::ACK);
            }

            // Mode toggles
            cmd::BENDER_OFF => {
                self.bender_enabled = false;
                self.push_rx(proto::ACK);
            }
            cmd::BENDER_ON => {
                self.bender_enabled = true;
                self.push_rx(proto::ACK);
            }
            cmd::MIDI_THRU_OFF => {
                self.midi_thru_enabled = false;
                self.push_rx(proto::ACK);
            }
            cmd::MIDI_THRU_ON => {
                self.midi_thru_enabled = true;
                self.push_rx(proto::ACK);
            }
            cmd::CONDUCTOR_OFF => {
                self.conductor_enabled = false;
                self.push_rx(proto::ACK);
            }
            cmd::CONDUCTOR_ON => {
                self.conductor_enabled = true;
                self.push_rx(proto::ACK);
            }
            cmd::CLOCK_TO_HOST_OFF => {
                self.clock_to_host_enabled = false;
                self.push_rx(proto::ACK);
            }
            cmd::CLOCK_TO_HOST_ON => {
                self.clock_to_host_enabled = true;
                self.clock_to_host_counter = self.effective_clock_to_host_rate();
                self.push_rx(proto::ACK);
            }
            cmd::EXCLUSIVE_TO_HOST_OFF => {
                self.exclusive_to_host_enabled = false;
                self.push_rx(proto::ACK);
            }
            cmd::EXCLUSIVE_TO_HOST_ON => {
                self.exclusive_to_host_enabled = true;
                self.push_rx(proto::ACK);
            }

            // Query commands (ACK followed by 1 response byte)
            0xA0..=0xA7 => {
                let track = (command - cmd::READ_PLAY_COUNTER_BASE) as usize;
                let counter = self.track_counters[track].min(0xFF) as u8;
                self.push_rx(proto::ACK);
                self.push_rx(counter);
            }
            cmd::READ_RECORD_COUNTER => {
                let counter = self.record_counter;
                self.record_counter = 0;
                self.push_rx(proto::ACK);
                self.push_rx(counter);
            }
            cmd::REQUEST_VERSION => {
                self.push_rx(proto::ACK);
                self.push_rx(FIRMWARE_VERSION);
            }
            cmd::REQUEST_REVISION => {
                self.push_rx(proto::ACK);
                self.push_rx(FIRMWARE_REVISION);
            }
            cmd::REQUEST_TEMPO => {
                self.push_rx(proto::ACK);
                self.push_rx(self.tempo_bpm);
            }

            // Clear commands
            cmd::CLEAR_PLAY_COUNTERS => {
                self.track_counters = [0; NUM_TRACKS];
                self.track_request_pending = [false; NUM_TRACKS];
                self.pending_track_events = [PendingTrackEvent::empty(); NUM_TRACKS];
                self.push_rx(proto::ACK);
            }
            cmd::CLEAR_PLAY_MAP => {
                self.track_running_status = [0; NUM_TRACKS];
                self.push_rx(proto::ACK);
            }
            cmd::CLEAR_RECORD_COUNTER => {
                self.record_counter = 0;
                self.push_rx(proto::ACK);
            }

            // Timebase selection (0xC2..=0xC8)
            cmd::TIMEBASE_48 => {
                self.timebase_ppqn = 48;
                self.push_rx(proto::ACK);
            }
            cmd::TIMEBASE_72 => {
                self.timebase_ppqn = 72;
                self.push_rx(proto::ACK);
            }
            cmd::TIMEBASE_96 => {
                self.timebase_ppqn = 96;
                self.push_rx(proto::ACK);
            }
            cmd::TIMEBASE_120 => {
                self.timebase_ppqn = 120;
                self.push_rx(proto::ACK);
            }
            cmd::TIMEBASE_144 => {
                self.timebase_ppqn = 144;
                self.push_rx(proto::ACK);
            }
            cmd::TIMEBASE_168 => {
                self.timebase_ppqn = 168;
                self.push_rx(proto::ACK);
            }
            cmd::TIMEBASE_192 => {
                self.timebase_ppqn = 192;
                self.push_rx(proto::ACK);
            }

            // Want to Send Data on track 0..=7
            0xD0..=0xD7 => {
                let track = (command - cmd::WANT_TO_SEND_TRACK_BASE) as usize;
                self.data_input = DataInputState::WantToSendTrack {
                    track,
                    remaining: 0,
                    awaiting_first: true,
                };
                self.push_rx(proto::ACK);
            }

            // Want to Send System Message (SysEx / system command)
            cmd::WANT_TO_SEND_SYSTEM => {
                self.data_input = DataInputState::WantToSendSystem {
                    in_sysex: false,
                    remaining: 0,
                    awaiting_first: true,
                };
                self.push_rx(proto::ACK);
            }

            // 1-parameter commands (0xE0..=0xEF)
            0xE0..=0xEF => {
                self.data_input = DataInputState::CommandParam(command);
                self.push_rx(proto::ACK);
            }

            // Unimplemented / reserved commands: acknowledge cleanly in Intelligent mode
            _ => {
                self.push_rx(proto::ACK);
            }
        }
    }

    /// Writes a data byte to the MPU-401 Data port (`0xE0D0` on PC-98, `0x0330` on IBM PC).
    pub fn write_data(&mut self, byte: u8) {
        let mut sink = NullSink;
        self.write_data_with(byte, &mut sink);
    }

    /// Writes a data byte to the Data port, forwarding any outbound MIDI bytes and parsed
    /// [`MidiMessage`] events to `sink` in addition to the internal queues.
    pub fn write_data_with(&mut self, byte: u8, sink: &mut impl MidiSink) {
        if self.mode == Mode::Uart {
            self.emit_midi_byte(byte, sink);
            return;
        }

        match self.data_input {
            DataInputState::Idle => {
                // Stray data write outside a command/track transaction is ignored in Intelligent mode.
            }

            DataInputState::CommandParam(command) => {
                self.data_input = DataInputState::Idle;
                match command {
                    cmd::SET_TEMPO => {
                        self.tempo_bpm = byte.clamp(8, 250);
                    }
                    cmd::SET_RELATIVE_TEMPO => {
                        self.relative_tempo = byte.max(1);
                    }
                    cmd::SET_GRADUATION => {
                        self.graduation = byte;
                    }
                    cmd::SET_METRONOME_CLOCKS => {
                        self.metronome_clocks = byte;
                    }
                    cmd::SET_BEATS_PER_MEASURE => {
                        self.beats_per_measure = byte;
                    }
                    cmd::SET_CLOCK_TO_HOST_RATE => {
                        self.clock_to_host_rate = byte;
                        self.clock_to_host_counter = self.effective_clock_to_host_rate();
                    }
                    cmd::SET_ACTIVE_TRACKS => {
                        self.active_tracks = byte;
                    }
                    cmd::SET_SEND_PLAY_COUNTER => {
                        self.send_play_counter_mask = byte;
                    }
                    cmd::SET_THRU_MASK_LO => {
                        self.thru_mask_lo = byte;
                    }
                    cmd::SET_THRU_MASK_HI => {
                        self.thru_mask_hi = byte;
                    }
                    _ => {}
                }
            }

            DataInputState::WantToSendTrack {
                track,
                remaining,
                awaiting_first,
            } => {
                self.handle_track_midi_byte(track, remaining, awaiting_first, byte, false, sink);
            }

            DataInputState::WantToSendSystem {
                in_sysex,
                remaining,
                awaiting_first,
            } => {
                if awaiting_first {
                    self.emit_midi_byte(byte, sink);
                    if byte == 0xF0 {
                        self.data_input = DataInputState::WantToSendSystem {
                            in_sysex: true,
                            remaining: 0,
                            awaiting_first: false,
                        };
                    } else if byte >= 0xF8 {
                        // Single-byte Real-Time message completes immediately.
                        self.data_input = DataInputState::Idle;
                    } else if let Some(n) = expected_data_bytes(byte) {
                        if n == 0 {
                            self.data_input = DataInputState::Idle;
                        } else {
                            self.data_input = DataInputState::WantToSendSystem {
                                in_sysex: false,
                                remaining: n,
                                awaiting_first: false,
                            };
                        }
                    } else {
                        self.data_input = DataInputState::Idle;
                    }
                } else if in_sysex {
                    self.emit_midi_byte(byte, sink);
                    if (0x80..0xF8).contains(&byte) {
                        self.data_input = DataInputState::Idle;
                    }
                } else {
                    self.emit_midi_byte(byte, sink);
                    let next_rem = remaining.saturating_sub(1);
                    if next_rem == 0 {
                        self.data_input = DataInputState::Idle;
                    } else {
                        self.data_input = DataInputState::WantToSendSystem {
                            in_sysex: false,
                            remaining: next_rem,
                            awaiting_first: false,
                        };
                    }
                }
            }

            DataInputState::TrackTiming { track } => match byte {
                proto::TIMING_OVERFLOW => {
                    self.track_counters[track] = self.track_counters[track].saturating_add(240);
                    self.track_request_pending[track] = false;
                    self.data_input = DataInputState::Idle;
                }
                proto::ALL_END => {
                    self.finish_track(track);
                }
                delta => {
                    self.track_counters[track] = u16::from(delta);
                    self.pending_track_events[track] = PendingTrackEvent::empty();
                    self.data_input = DataInputState::TrackMessage {
                        track,
                        remaining: 0,
                        awaiting_first: true,
                    };
                }
            },

            DataInputState::TrackMessage {
                track,
                remaining,
                awaiting_first,
            } => {
                if awaiting_first && byte == proto::ALL_END {
                    self.finish_track(track);
                    return;
                }
                self.handle_track_midi_byte(track, remaining, awaiting_first, byte, true, sink);
            }
        }
    }

    /// Advances the internal Intelligent-mode clock by `microseconds`.
    ///
    /// Returns the number of internal sequencer clock ticks that elapsed during this call.
    /// In Intelligent mode:
    /// - When [`clock_to_host_enabled`](Self::clock_to_host_enabled) is `true`, emits
    ///   [`proto::CLOCK_TO_HOST`] (`0xFD`) into the RX queue at the configured divider rate.
    /// - When [`is_playing`](Self::is_playing) is `true`, decrements active track play counters,
    ///   emits any buffered track MIDI event when its counter reaches `0`, and queues
    ///   track-request bytes (`0xF0`–`0xF7`) into the RX queue.
    ///
    /// In UART mode, the internal sequencer clock is inactive and this returns `0`.
    pub fn tick_microseconds(&mut self, microseconds: u32) -> u32 {
        let mut sink = NullSink;
        self.tick_microseconds_with(microseconds, &mut sink)
    }

    /// Advances the internal Intelligent-mode clock by `microseconds`, forwarding any
    /// scheduled track MIDI OUT events to `sink` in addition to the internal outbound queues.
    pub fn tick_microseconds_with(&mut self, microseconds: u32, sink: &mut impl MidiSink) -> u32 {
        if self.mode != Mode::Intelligent || microseconds == 0 {
            return 0;
        }
        if !self.playing && !self.clock_to_host_enabled {
            return 0;
        }

        let rate_num = u64::from(self.tempo_bpm)
            * u64::from(self.relative_tempo)
            * u64::from(self.timebase_ppqn);
        let total_accum = self
            .tick_accum
            .saturating_add(u64::from(microseconds).saturating_mul(rate_num));
        let elapsed_ticks = total_accum / TICK_DENOMINATOR;
        self.tick_accum = total_accum % TICK_DENOMINATOR;
        self.total_ticks = self.total_ticks.saturating_add(elapsed_ticks);

        let mut remaining = elapsed_ticks;
        while remaining > 0 {
            let mut next_event = remaining;
            let mut any_event_possible = false;

            if self.clock_to_host_enabled {
                any_event_possible = true;
                let c = u64::from(self.clock_to_host_counter.max(1));
                if c < next_event {
                    next_event = c;
                }
            }

            let mut any_track_can_fire = false;
            if self.playing {
                for track in 0..NUM_TRACKS {
                    if (self.active_tracks & (1 << track)) != 0
                        && !self.track_request_pending[track]
                    {
                        any_event_possible = true;
                        any_track_can_fire = true;
                        let c = u64::from(self.track_counters[track].max(1));
                        if c < next_event {
                            next_event = c;
                        }
                    }
                }
            }

            if !any_event_possible {
                break;
            }

            // O(1) fast-path when only Clock-to-Host can fire and the RX queue is already full.
            if self.clock_to_host_enabled && !any_track_can_fire && self.rx_queue.is_full() {
                let first = u64::from(self.clock_to_host_counter.max(1));
                if remaining < first {
                    self.clock_to_host_counter = (first - remaining) as u16;
                } else {
                    let rate = u64::from(self.effective_clock_to_host_rate());
                    let after_first = remaining - first;
                    let firings = 1 + after_first / rate;
                    let rem_after_last = after_first % rate;
                    self.rx_queue
                        .record_overflow(firings.min(u64::from(u32::MAX)) as u32);
                    self.clock_to_host_counter = (rate - rem_after_last) as u16;
                }
                break;
            }

            // Bulk fast-forward across quiet ticks where no counter can reach zero.
            let skip = next_event - 1;
            if skip > 0 {
                let skip_u16 = skip as u16;
                if self.clock_to_host_enabled {
                    self.clock_to_host_counter =
                        self.clock_to_host_counter.saturating_sub(skip_u16);
                }
                if self.playing {
                    for track in 0..NUM_TRACKS {
                        if (self.active_tracks & (1 << track)) != 0
                            && !self.track_request_pending[track]
                        {
                            self.track_counters[track] =
                                self.track_counters[track].saturating_sub(skip_u16);
                        }
                    }
                }
                remaining -= skip;
            }

            self.step_one_tick_with(sink);
            remaining -= 1;
        }

        elapsed_ticks.min(u64::from(u32::MAX)) as u32
    }

    /// Pops the next raw MIDI byte emitted to MIDI OUT, if any.
    pub fn pop_midi_byte(&mut self) -> Option<u8> {
        self.tx_bytes.pop()
    }

    /// Pops the next parsed [`MidiMessage`] emitted to MIDI OUT, if any.
    pub fn pop_midi_message(&mut self) -> Option<MidiMessage> {
        self.tx_messages.pop()
    }

    /// Returns the payload bytes (excluding `0xF0` and `0xF7`) of the most recently completed
    /// outbound System Exclusive frame.
    #[must_use]
    pub fn last_sysex(&self) -> &[u8] {
        self.midi_parser.last_sysex()
    }

    /// Returns `true` if the most recently completed outbound System Exclusive frame was
    /// truncated to [`crate::MAX_SYSEX_PAYLOAD`] bytes.
    #[must_use]
    pub const fn last_sysex_truncated(&self) -> bool {
        self.midi_parser.last_sysex_truncated()
    }

    /// Drains all buffered outbound raw bytes and parsed [`MidiMessage`] events into `sink`.
    pub fn drain_to_sink(&mut self, sink: &mut impl MidiSink) {
        while let Some(b) = self.tx_bytes.pop() {
            sink.on_raw_byte(b);
        }
        while let Some(msg) = self.tx_messages.pop() {
            sink.on_message(msg);
        }
    }

    /// Injects an incoming MIDI byte (from an external MIDI IN device) into the host RX queue.
    ///
    /// Returns `true` if queued, or `false` if the RX queue was full.
    pub fn receive_midi_in(&mut self, byte: u8) -> bool {
        self.rx_queue.push(RxEntry {
            byte,
            is_track_request: false,
        })
    }

    fn effective_clock_to_host_rate(&self) -> u16 {
        if self.clock_to_host_rate == 0 {
            256
        } else {
            u16::from(self.clock_to_host_rate)
        }
    }

    fn push_rx(&mut self, byte: u8) {
        if byte == proto::ACK {
            self.ack_pending = true;
        }
        let _ = self.rx_queue.push(RxEntry {
            byte,
            is_track_request: false,
        });
    }

    fn push_rx_track_request(&mut self, track: usize) {
        let _ = self.rx_queue.push(RxEntry {
            byte: proto::TRACK_REQUEST_BASE + track as u8,
            is_track_request: true,
        });
    }

    fn emit_midi_byte(&mut self, byte: u8, sink: &mut impl MidiSink) {
        if (0x80..0xF8).contains(&byte) {
            if byte < 0xF0 {
                self.wire_running_status = Some(byte);
            } else {
                self.wire_running_status = None;
            }
        }
        let _ = self.tx_bytes.push(byte);
        sink.on_raw_byte(byte);
        let tx_messages = &mut self.tx_messages;
        self.midi_parser.feed_with_sysex(byte, |msg, sysex| {
            let _ = tx_messages.push(msg);
            if let Some(data) = sysex {
                sink.on_sysex(data);
            }
            sink.on_message(msg);
        });
    }

    fn flush_pending_track_event(&mut self, track: usize, sink: &mut impl MidiSink) {
        let event = self.pending_track_events[track];
        if event.is_empty() {
            return;
        }
        self.pending_track_events[track] = PendingTrackEvent::empty();
        if event.running_status >= 0x80 && self.wire_running_status != Some(event.running_status) {
            self.emit_midi_byte(event.running_status, sink);
        }
        for i in 0..usize::from(event.len) {
            self.emit_midi_byte(event.bytes[i], sink);
        }
    }

    fn finish_track(&mut self, track: usize) {
        self.active_tracks &= !(1 << track);
        self.track_request_pending[track] = false;
        self.pending_track_events[track] = PendingTrackEvent::empty();
        self.data_input = DataInputState::Idle;
        if self.active_tracks == 0 && self.playing {
            self.playing = false;
            self.push_rx(proto::ALL_END);
        }
    }

    fn handle_track_midi_byte(
        &mut self,
        track: usize,
        remaining: u8,
        awaiting_first: bool,
        byte: u8,
        is_sequencer_track: bool,
        sink: &mut impl MidiSink,
    ) {
        if awaiting_first {
            if byte >= 0xF8 {
                // Real-time single byte
                if is_sequencer_track {
                    self.pending_track_events[track].push(byte);
                } else {
                    self.emit_midi_byte(byte, sink);
                }
                self.complete_track_input(track, is_sequencer_track, sink);
            } else if byte >= 0x80 {
                // Explicit status byte
                if byte < 0xF0 {
                    self.track_running_status[track] = byte;
                }
                if is_sequencer_track {
                    self.pending_track_events[track].push(byte);
                } else {
                    self.emit_midi_byte(byte, sink);
                }
                let expected = expected_data_bytes(byte).unwrap_or(0);
                if expected == 0 {
                    self.complete_track_input(track, is_sequencer_track, sink);
                } else {
                    self.data_input = if is_sequencer_track {
                        DataInputState::TrackMessage {
                            track,
                            remaining: expected,
                            awaiting_first: false,
                        }
                    } else {
                        DataInputState::WantToSendTrack {
                            track,
                            remaining: expected,
                            awaiting_first: false,
                        }
                    };
                }
            } else {
                // Data byte using track running status
                let status = self.track_running_status[track];
                if status >= 0x80 {
                    if is_sequencer_track {
                        self.pending_track_events[track].running_status = status;
                        self.pending_track_events[track].push(byte);
                    } else {
                        if self.wire_running_status != Some(status) {
                            self.emit_midi_byte(status, sink);
                        }
                        self.emit_midi_byte(byte, sink);
                    }
                    let expected = expected_data_bytes(status).unwrap_or(1);
                    let next_rem = expected.saturating_sub(1);
                    if next_rem == 0 {
                        self.complete_track_input(track, is_sequencer_track, sink);
                    } else {
                        self.data_input = if is_sequencer_track {
                            DataInputState::TrackMessage {
                                track,
                                remaining: next_rem,
                                awaiting_first: false,
                            }
                        } else {
                            DataInputState::WantToSendTrack {
                                track,
                                remaining: next_rem,
                                awaiting_first: false,
                            }
                        };
                    }
                } else {
                    self.complete_track_input(track, is_sequencer_track, sink);
                }
            }
        } else {
            if is_sequencer_track {
                self.pending_track_events[track].push(byte);
            } else {
                self.emit_midi_byte(byte, sink);
            }
            let next_rem = remaining.saturating_sub(1);
            if next_rem == 0 {
                self.complete_track_input(track, is_sequencer_track, sink);
            } else {
                self.data_input = if is_sequencer_track {
                    DataInputState::TrackMessage {
                        track,
                        remaining: next_rem,
                        awaiting_first: false,
                    }
                } else {
                    DataInputState::WantToSendTrack {
                        track,
                        remaining: next_rem,
                        awaiting_first: false,
                    }
                };
            }
        }
    }

    fn complete_track_input(
        &mut self,
        track: usize,
        is_sequencer_track: bool,
        sink: &mut impl MidiSink,
    ) {
        if is_sequencer_track {
            self.track_request_pending[track] = false;
            if self.track_counters[track] == 0 {
                self.flush_pending_track_event(track, sink);
            }
        }
        self.data_input = DataInputState::Idle;
    }

    fn step_one_tick_with(&mut self, sink: &mut impl MidiSink) {
        // Clock-to-host notification (0xFD)
        if self.clock_to_host_enabled {
            if self.clock_to_host_counter <= 1 {
                self.clock_to_host_counter = self.effective_clock_to_host_rate();
                self.push_rx(proto::CLOCK_TO_HOST);
            } else {
                self.clock_to_host_counter -= 1;
            }
        }

        if !self.playing {
            return;
        }

        // Active track play counters & track requests (0xF0..=0xF7)
        for track in 0..NUM_TRACKS {
            if (self.active_tracks & (1 << track)) == 0 {
                continue;
            }
            if self.track_request_pending[track] {
                continue;
            }
            if self.track_counters[track] > 0 {
                self.track_counters[track] -= 1;
            }
            if self.track_counters[track] == 0 {
                self.flush_pending_track_event(track, sink);
                self.track_request_pending[track] = true;
                self.push_rx_track_request(track);
            }
        }
    }
}
