//! Roland MPU-401 / NEC MPU-PC98II port addresses, status bits, protocol bytes, and command opcodes.

/// Standard I/O port addresses for MPU-401 interfaces.
pub mod ports {
    /// NEC PC-98 MPU-PC98II default Data port (Read/Write).
    pub const PC98_DATA: u16 = 0xE0D0;
    /// NEC PC-98 MPU-PC98II default Status (Read) / Command (Write) port.
    pub const PC98_STATUS: u16 = 0xE0D2;
    /// NEC PC-98 MPU-PC98II alternate jumper #1 Data port.
    pub const PC98_ALT1_DATA: u16 = 0x80D0;
    /// NEC PC-98 MPU-PC98II alternate jumper #1 Status/Command port.
    pub const PC98_ALT1_STATUS: u16 = 0x80D2;
    /// NEC PC-98 MPU-PC98II alternate jumper #2 Data port.
    pub const PC98_ALT2_DATA: u16 = 0xC0D0;
    /// NEC PC-98 MPU-PC98II alternate jumper #2 Status/Command port.
    pub const PC98_ALT2_STATUS: u16 = 0xC0D2;
    /// IBM PC / ISA default MPU-401 Data port (Read/Write).
    pub const IBM_DATA: u16 = 0x0330;
    /// IBM PC / ISA default MPU-401 Status (Read) / Command (Write) port.
    pub const IBM_STATUS: u16 = 0x0331;
}

/// Status register (`0xE0D2` / `0x0331`) bit masks.
pub mod status {
    /// Bit 7 (`0x80`): Data Set Ready (active low).
    ///
    /// - `0`: Host-readable data is waiting in the RX queue.
    /// - `1`: RX queue is empty.
    pub const DSR: u8 = 0x80;

    /// Bit 6 (`0x40`): Data Read Ready (active low).
    ///
    /// - `0`: Interface is ready to accept a command or data write.
    /// - `1`: Interface is busy (e.g. RX queue full).
    pub const DRR: u8 = 0x40;
}

/// Special MPU-401 host-bound protocol bytes returned via the Data port.
pub mod proto {
    /// `0xF0`..=`0xF7`: Track 0..=7 Data Request (Intelligent mode).
    pub const TRACK_REQUEST_BASE: u8 = 0xF0;
    /// `0xF8`: Timing overflow (240 ticks with no MIDI event).
    pub const TIMING_OVERFLOW: u8 = 0xF8;
    /// `0xF9`: Conductor Data Request.
    pub const CONDUCTOR_REQUEST: u8 = 0xF9;
    /// `0xFC`: All End / End of Track marker.
    pub const ALL_END: u8 = 0xFC;
    /// `0xFD`: Clock-to-Host tick notification.
    pub const CLOCK_TO_HOST: u8 = 0xFD;
    /// `0xFE`: Command Acknowledge (`ACK`).
    pub const ACK: u8 = 0xFE;
    /// `0xFF`: System Message prefix.
    pub const SYSTEM_MESSAGE: u8 = 0xFF;
}

/// Roland MPU-401 command opcodes written to the Command port (`0xE0D2` / `0x0331`).
pub mod cmd {
    /// `0x05`: Stop Play.
    pub const STOP_PLAY: u8 = 0x05;
    /// `0x0A`: Start Play.
    pub const START_PLAY: u8 = 0x0A;
    /// `0x0B`: Continue Play.
    pub const CONTINUE_PLAY: u8 = 0x0B;
    /// `0x15`: Stop Play & Record.
    pub const STOP_PLAY_AND_RECORD: u8 = 0x15;
    /// `0x22`: Start Record.
    pub const START_RECORD: u8 = 0x22;
    /// `0x2A`: Start Play & Record.
    pub const START_PLAY_AND_RECORD: u8 = 0x2A;
    /// `0x30`: All Play Notes Off.
    pub const ALL_NOTES_OFF: u8 = 0x30;
    /// `0x3F`: Enter UART (dumb pass-through) mode.
    pub const ENTER_UART_MODE: u8 = 0x3F;

    /// `0x80`: Internal Clock sync.
    pub const CLOCK_INTERNAL: u8 = 0x80;
    /// `0x81`: FSK Sync.
    pub const CLOCK_FSK: u8 = 0x81;
    /// `0x82`: MIDI Sync.
    pub const CLOCK_MIDI: u8 = 0x82;
    /// `0x83`: Metronome ON (without accents).
    pub const METRONOME_ON_NO_ACCENT: u8 = 0x83;
    /// `0x84`: Metronome OFF.
    pub const METRONOME_OFF: u8 = 0x84;
    /// `0x85`: Metronome ON (with accents).
    pub const METRONOME_ON_ACCENT: u8 = 0x85;
    /// `0x86`: Bender (continuous controllers) to host OFF.
    pub const BENDER_OFF: u8 = 0x86;
    /// `0x87`: Bender (continuous controllers) to host ON.
    pub const BENDER_ON: u8 = 0x87;
    /// `0x88`: MIDI Thru OFF.
    pub const MIDI_THRU_OFF: u8 = 0x88;
    /// `0x89`: MIDI Thru ON.
    pub const MIDI_THRU_ON: u8 = 0x89;
    /// `0x8E`: Conductor OFF.
    pub const CONDUCTOR_OFF: u8 = 0x8E;
    /// `0x8F`: Conductor ON.
    pub const CONDUCTOR_ON: u8 = 0x8F;
    /// `0x94`: Clock-to-Host OFF.
    pub const CLOCK_TO_HOST_OFF: u8 = 0x94;
    /// `0x95`: Clock-to-Host ON.
    pub const CLOCK_TO_HOST_ON: u8 = 0x95;
    /// `0x96`: Exclusive-to-Host OFF.
    pub const EXCLUSIVE_TO_HOST_OFF: u8 = 0x96;
    /// `0x97`: Exclusive-to-Host ON.
    pub const EXCLUSIVE_TO_HOST_ON: u8 = 0x97;

    /// `0xA0`..=`0xA7`: Read Play Counter for track 0..=7.
    pub const READ_PLAY_COUNTER_BASE: u8 = 0xA0;
    /// `0xAB`: Read & Clear Record Counter.
    pub const READ_RECORD_COUNTER: u8 = 0xAB;
    /// `0xAC`: Request MPU-401 Firmware Version (returns `0x15`).
    pub const REQUEST_VERSION: u8 = 0xAC;
    /// `0xAD`: Request MPU-401 Firmware Revision (returns `0x01`).
    pub const REQUEST_REVISION: u8 = 0xAD;
    /// `0xAF`: Request Current Tempo (BPM).
    pub const REQUEST_TEMPO: u8 = 0xAF;

    /// `0xB8`: Clear Play Counters.
    pub const CLEAR_PLAY_COUNTERS: u8 = 0xB8;
    /// `0xB9`: Clear Play Map (resets active note tracking).
    pub const CLEAR_PLAY_MAP: u8 = 0xB9;
    /// `0xBA`: Clear Record Counter.
    pub const CLEAR_RECORD_COUNTER: u8 = 0xBA;

    /// `0xC2`: Set Internal Timebase to 48 PPQN.
    pub const TIMEBASE_48: u8 = 0xC2;
    /// `0xC3`: Set Internal Timebase to 72 PPQN.
    pub const TIMEBASE_72: u8 = 0xC3;
    /// `0xC4`: Set Internal Timebase to 96 PPQN.
    pub const TIMEBASE_96: u8 = 0xC4;
    /// `0xC5`: Set Internal Timebase to 120 PPQN (power-on default).
    pub const TIMEBASE_120: u8 = 0xC5;
    /// `0xC6`: Set Internal Timebase to 144 PPQN.
    pub const TIMEBASE_144: u8 = 0xC6;
    /// `0xC7`: Set Internal Timebase to 168 PPQN.
    pub const TIMEBASE_168: u8 = 0xC7;
    /// `0xC8`: Set Internal Timebase to 192 PPQN.
    pub const TIMEBASE_192: u8 = 0xC8;

    /// `0xD0`..=`0xD7`: Want to Send Data on track 0..=7.
    pub const WANT_TO_SEND_TRACK_BASE: u8 = 0xD0;
    /// `0xDF`: Want to Send System Message (SysEx).
    pub const WANT_TO_SEND_SYSTEM: u8 = 0xDF;

    /// `0xE0 <bpm>`: Set Tempo (BPM).
    pub const SET_TEMPO: u8 = 0xE0;
    /// `0xE1 <rel>`: Set Relative Tempo (`0x40` = 1.0x).
    pub const SET_RELATIVE_TEMPO: u8 = 0xE1;
    /// `0xE2 <grad>`: Set Tempo Graduation.
    pub const SET_GRADUATION: u8 = 0xE2;
    /// `0xE4 <clocks>`: Set MIDI Clocks per Metronome Click.
    pub const SET_METRONOME_CLOCKS: u8 = 0xE4;
    /// `0xE6 <beats>`: Set Beats per Measure.
    pub const SET_BEATS_PER_MEASURE: u8 = 0xE6;
    /// `0xE7 <rate>`: Set Internal Clock-to-Host Rate.
    pub const SET_CLOCK_TO_HOST_RATE: u8 = 0xE7;
    /// `0xEC <mask>`: Set Active Tracks Bitmask (bits 0..=7).
    pub const SET_ACTIVE_TRACKS: u8 = 0xEC;
    /// `0xED <mask>`: Set Send-Play-Counter Bitmask.
    pub const SET_SEND_PLAY_COUNTER: u8 = 0xED;
    /// `0xEE <mask>`: Set MIDI-Thru Channel Mask (channels 0..=7).
    pub const SET_THRU_MASK_LO: u8 = 0xEE;
    /// `0xEF <mask>`: Set MIDI-Thru Channel Mask (channels 8..=15).
    pub const SET_THRU_MASK_HI: u8 = 0xEF;

    /// `0xFF`: Reset MPU-401 to Intelligent mode.
    pub const RESET: u8 = 0xFF;
}
