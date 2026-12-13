use mpu401::{
    cmd, proto, status, ByteQueue, MetronomeMode, MidiMessage, MidiParser, Mode, Mpu401,
    RealTimeMessage, RingQueue, FIRMWARE_REVISION, FIRMWARE_VERSION, MAX_SYSEX_PAYLOAD,
    RX_QUEUE_CAPACITY,
};

#[test]
fn pc98_reset_probe_and_version_revision() {
    let mut mpu = Mpu401::new();

    // Power-on state: RX empty (DSR=1), ready to accept writes (DRR=0), no IRQ.
    assert_eq!(mpu.read_status(), status::DSR);
    assert!(!mpu.irq_pending());
    assert_eq!(mpu.mode(), Mode::Intelligent);

    // Retail PC-98 probe (e.g. Shuukan From H): check DRR==0, send 0xFF, expect 0xFE.
    assert_eq!(mpu.read_status() & status::DRR, 0);
    mpu.write_command(cmd::RESET);
    assert_eq!(mpu.read_status() & status::DSR, 0);
    assert!(mpu.irq_pending());
    assert_eq!(mpu.read_data(), proto::ACK);
    assert_eq!(mpu.read_status(), status::DSR);
    assert!(!mpu.irq_pending());

    // Version query (0xAC -> 0xFE, 0x15)
    mpu.write_command(cmd::REQUEST_VERSION);
    assert_eq!(mpu.read_data(), proto::ACK);
    assert_eq!(mpu.read_data(), FIRMWARE_VERSION);
    assert_eq!(FIRMWARE_VERSION, 0x15);

    // Revision query (0xAD -> 0xFE, 0x01)
    mpu.write_command(cmd::REQUEST_REVISION);
    assert_eq!(mpu.read_data(), proto::ACK);
    assert_eq!(mpu.read_data(), FIRMWARE_REVISION);
    assert_eq!(FIRMWARE_REVISION, 0x01);

    // Default tempo query (0xAF -> 0xFE, 100)
    mpu.write_command(cmd::REQUEST_TEMPO);
    assert_eq!(mpu.read_data(), proto::ACK);
    assert_eq!(mpu.read_data(), 100);
}

#[test]
fn uart_mode_streaming_running_status_and_sysex() {
    let mut mpu = Mpu401::new();

    // Enter UART mode (0x3F -> 0xFE ACK)
    mpu.write_command(cmd::ENTER_UART_MODE);
    assert_eq!(mpu.mode(), Mode::Uart);
    assert_eq!(mpu.read_data(), proto::ACK);

    // Non-reset commands are ignored in UART mode
    mpu.write_command(cmd::REQUEST_VERSION);
    assert_eq!(mpu.read_status() & status::DSR, status::DSR);
    assert!(!mpu.irq_pending());

    // Stream NoteOn with Running Status + interleaved Real-Time clock + NoteOff + CC + PitchBend + SysEx
    let stream: &[u8] = &[
        0x90, 60, 100, // NoteOn ch0 C4 vel 100
        64, 0xF8, 90, // Running status NoteOn ch0 E4 vel 90, interleaved TimingClock!
        0x80, 60, 64, // NoteOff ch0 C4 vel 64
        0xB2, 7, 120, // CC ch2 volume=120
        0xC3, 42, // ProgramChange ch3 prog 42
        0xD4, 80, // ChannelAftertouch ch4 pressure 80
        0xA5, 62, 50, // PolyAftertouch ch5 note 62 pressure 50
        0xE1, 0x00, 0x40, // PitchBend ch1 center (8192)
        0xF0, 0x41, 0x10, 0xF8, 0x42, 0x12, 0xF7, // SysEx with interleaved TimingClock
    ];

    for &b in stream {
        mpu.write_data(b);
    }

    assert_eq!(
        mpu.pop_midi_message(),
        Some(MidiMessage::NoteOn {
            channel: 0,
            note: 60,
            velocity: 100,
        })
    );
    assert_eq!(
        mpu.pop_midi_message(),
        Some(MidiMessage::RealTime(RealTimeMessage::TimingClock))
    );
    assert_eq!(
        mpu.pop_midi_message(),
        Some(MidiMessage::NoteOn {
            channel: 0,
            note: 64,
            velocity: 90,
        })
    );
    assert_eq!(
        mpu.pop_midi_message(),
        Some(MidiMessage::NoteOff {
            channel: 0,
            note: 60,
            velocity: 64,
        })
    );
    assert_eq!(
        mpu.pop_midi_message(),
        Some(MidiMessage::ControlChange {
            channel: 2,
            controller: 7,
            value: 120,
        })
    );
    assert_eq!(
        mpu.pop_midi_message(),
        Some(MidiMessage::ProgramChange {
            channel: 3,
            program: 42,
        })
    );
    assert_eq!(
        mpu.pop_midi_message(),
        Some(MidiMessage::ChannelAftertouch {
            channel: 4,
            pressure: 80,
        })
    );
    assert_eq!(
        mpu.pop_midi_message(),
        Some(MidiMessage::PolyAftertouch {
            channel: 5,
            note: 62,
            pressure: 50,
        })
    );
    assert_eq!(
        mpu.pop_midi_message(),
        Some(MidiMessage::PitchBend {
            channel: 1,
            value: 8192,
        })
    );
    assert_eq!(
        mpu.pop_midi_message(),
        Some(MidiMessage::RealTime(RealTimeMessage::TimingClock))
    );
    assert_eq!(
        mpu.pop_midi_message(),
        Some(MidiMessage::SysEx {
            len: 4,
            truncated: false,
        })
    );
    assert_eq!(mpu.last_sysex(), &[0x41, 0x10, 0x42, 0x12]);
    assert!(!mpu.last_sysex_truncated());
    assert_eq!(mpu.pop_midi_message(), None);

    // Raw bytes match stream byte-for-byte
    for &expected in stream {
        assert_eq!(mpu.pop_midi_byte(), Some(expected));
    }
    assert_eq!(mpu.pop_midi_byte(), None);

    // Reset (0xFF) exits UART mode back to Intelligent mode with ACK
    mpu.write_command(cmd::RESET);
    assert_eq!(mpu.mode(), Mode::Intelligent);
    assert_eq!(mpu.read_data(), proto::ACK);
}

#[test]
fn intelligent_mode_tempo_timebase_and_track_requests() {
    let mut mpu = Mpu401::new();

    // Verify all 7 timebases (0xC2..=0xC8)
    let timebases = [
        (cmd::TIMEBASE_48, 48u16),
        (cmd::TIMEBASE_72, 72),
        (cmd::TIMEBASE_96, 96),
        (cmd::TIMEBASE_120, 120),
        (cmd::TIMEBASE_144, 144),
        (cmd::TIMEBASE_168, 168),
        (cmd::TIMEBASE_192, 192),
    ];
    for (c, ppqn) in timebases {
        mpu.write_command(c);
        assert_eq!(mpu.read_data(), proto::ACK);
        assert_eq!(mpu.timebase_ppqn(), ppqn);
    }

    // Configure 120 BPM, 120 PPQN => 240 ticks/sec (1 tick = 4166.666... us, 60 ticks = 250,000 us)
    mpu.write_command(cmd::TIMEBASE_120);
    assert_eq!(mpu.read_data(), proto::ACK);
    mpu.write_command(cmd::SET_TEMPO);
    assert_eq!(mpu.read_data(), proto::ACK);
    mpu.write_data(120);
    assert_eq!(mpu.tempo_bpm(), 120);

    // Activate tracks 0 and 2 (bitmask 0x05)
    mpu.write_command(cmd::SET_ACTIVE_TRACKS);
    assert_eq!(mpu.read_data(), proto::ACK);
    mpu.write_data(0b0000_0101);
    assert_eq!(mpu.active_tracks(), 0b0000_0101);

    // Start play
    mpu.write_command(cmd::START_PLAY);
    assert_eq!(mpu.read_data(), proto::ACK);
    assert!(mpu.is_playing());

    // Advance 5,000 us -> 1 tick -> track 0 and track 2 counters are 0, so 0xF0 and 0xF2 are queued
    assert_eq!(mpu.tick_microseconds(5_000), 1);
    assert!(mpu.irq_pending());
    assert_eq!(mpu.read_data(), 0xF0);

    // Host responds to track 0 request: delta = 10 ticks, NoteOn ch0 note 60 vel 110
    mpu.write_data(10);
    mpu.write_data(0x90);
    mpu.write_data(60);
    mpu.write_data(110);
    assert_eq!(mpu.track_counter(0), 10);
    // Note must NOT fire yet because delta = 10 ticks!
    assert_eq!(mpu.pop_midi_message(), None);

    // Host reads track 2 request (0xF2) and responds with 0xF8 timing overflow (+240 ticks)
    assert_eq!(mpu.read_data(), 0xF2);
    mpu.write_data(proto::TIMING_OVERFLOW);
    assert_eq!(mpu.track_counter(2), 240);
    assert!(!mpu.irq_pending());

    // Query track 0 play counter via 0xA0 -> ACK, 10
    mpu.write_command(cmd::READ_PLAY_COUNTER_BASE);
    assert_eq!(mpu.read_data(), proto::ACK);
    assert_eq!(mpu.read_data(), 10);

    // Advance 10 ticks (10 * 4166.67 us -> 42,000 us from previous remainder)
    // Total elapsed so far: 5,000 + 41,000 = 46,000 us -> floor(46_000 * 240 / 1_000_000) = 11 ticks total (10 new)
    assert_eq!(mpu.tick_microseconds(41_000), 10);
    assert_eq!(mpu.track_counter(0), 0);
    assert_eq!(mpu.track_counter(2), 230);
    // Track 0 note fires on tick 10 and Track 0 requests its next event (0xF0)
    assert_eq!(
        mpu.pop_midi_message(),
        Some(MidiMessage::NoteOn {
            channel: 0,
            note: 60,
            velocity: 110,
        })
    );
    assert_eq!(mpu.read_data(), 0xF0);

    // End track 0 with 0xFC
    mpu.write_data(proto::ALL_END);
    assert_eq!(mpu.active_tracks(), 0b0000_0100);
    assert!(mpu.is_playing());

    // Stop and Continue play
    mpu.write_command(cmd::STOP_PLAY);
    assert_eq!(mpu.read_data(), proto::ACK);
    assert!(!mpu.is_playing());
    assert_eq!(mpu.tick_microseconds(100_000), 0);

    mpu.write_command(cmd::CONTINUE_PLAY);
    assert_eq!(mpu.read_data(), proto::ACK);
    assert!(mpu.is_playing());

    // Advance 230 ticks (1,000,000 us = 240 ticks) -> track 2 fires 0xF2
    assert!(mpu.tick_microseconds(1_000_000) >= 230);
    assert_eq!(mpu.read_data(), 0xF2);

    // End track 2 -> all tracks ended -> 0xFC (All End) queued and playback stops
    mpu.write_data(proto::ALL_END);
    assert_eq!(mpu.active_tracks(), 0);
    assert!(!mpu.is_playing());
    assert_eq!(mpu.read_data(), proto::ALL_END);
}

#[test]
fn intelligent_mode_clock_to_host_and_relative_tempo() {
    let mut mpu = Mpu401::new();

    // 120 BPM, 96 PPQN, relative tempo 0x80 (2.0x) => 384 ticks/sec
    // 250,000 us => exactly 96 ticks
    mpu.write_command(cmd::TIMEBASE_96);
    assert_eq!(mpu.read_data(), proto::ACK);
    mpu.write_command(cmd::SET_TEMPO);
    assert_eq!(mpu.read_data(), proto::ACK);
    mpu.write_data(120);
    mpu.write_command(cmd::SET_RELATIVE_TEMPO);
    assert_eq!(mpu.read_data(), proto::ACK);
    mpu.write_data(0x80);
    assert_eq!(mpu.relative_tempo(), 0x80);

    // Clock-to-host every 24 ticks -> 96 / 24 = 4 notifications
    mpu.write_command(cmd::SET_CLOCK_TO_HOST_RATE);
    assert_eq!(mpu.read_data(), proto::ACK);
    mpu.write_data(24);
    mpu.write_command(cmd::CLOCK_TO_HOST_ON);
    assert_eq!(mpu.read_data(), proto::ACK);
    assert!(mpu.clock_to_host_enabled());

    assert_eq!(mpu.tick_microseconds(250_000), 96);
    for _ in 0..4 {
        assert_eq!(mpu.read_data(), proto::CLOCK_TO_HOST);
    }
    assert!(!mpu.irq_pending());
}

#[test]
fn intelligent_mode_want_to_send_controls_and_all_notes_off() {
    let mut mpu = Mpu401::new();

    // Conductor & Metronome & Graduation & Clear Play Counters / Map
    mpu.write_command(cmd::CONDUCTOR_ON);
    assert_eq!(mpu.read_data(), proto::ACK);
    assert!(mpu.conductor_enabled());
    mpu.write_command(cmd::CONDUCTOR_OFF);
    assert_eq!(mpu.read_data(), proto::ACK);
    assert!(!mpu.conductor_enabled());

    mpu.write_command(cmd::METRONOME_ON_NO_ACCENT);
    assert_eq!(mpu.read_data(), proto::ACK);
    assert_eq!(mpu.metronome(), MetronomeMode::OnWithoutAccents);
    mpu.write_command(cmd::METRONOME_ON_ACCENT);
    assert_eq!(mpu.read_data(), proto::ACK);
    assert_eq!(mpu.metronome(), MetronomeMode::OnWithAccents);
    mpu.write_command(cmd::METRONOME_OFF);
    assert_eq!(mpu.read_data(), proto::ACK);
    assert_eq!(mpu.metronome(), MetronomeMode::Off);

    mpu.write_command(cmd::SET_GRADUATION);
    assert_eq!(mpu.read_data(), proto::ACK);
    mpu.write_data(12);
    assert_eq!(mpu.graduation(), 12);

    mpu.write_command(cmd::CLEAR_PLAY_COUNTERS);
    assert_eq!(mpu.read_data(), proto::ACK);
    mpu.write_command(cmd::CLEAR_PLAY_MAP);
    assert_eq!(mpu.read_data(), proto::ACK);

    // Want-to-Send-Data on track 0 (0xD0)
    mpu.write_command(cmd::WANT_TO_SEND_TRACK_BASE);
    assert_eq!(mpu.read_data(), proto::ACK);
    mpu.write_data(0x90);
    mpu.write_data(67);
    mpu.write_data(100);
    assert_eq!(
        mpu.pop_midi_message(),
        Some(MidiMessage::NoteOn {
            channel: 0,
            note: 67,
            velocity: 100,
        })
    );

    // Want-to-Send System Message (0xDF) with GM System On SysEx
    mpu.write_command(cmd::WANT_TO_SEND_SYSTEM);
    assert_eq!(mpu.read_data(), proto::ACK);
    for &b in &[0xF0, 0x7E, 0x7F, 0x09, 0x01, 0xF7] {
        mpu.write_data(b);
    }
    assert_eq!(
        mpu.pop_midi_message(),
        Some(MidiMessage::SysEx {
            len: 4,
            truncated: false,
        })
    );
    assert_eq!(mpu.last_sysex(), &[0x7E, 0x7F, 0x09, 0x01]);

    // All Play Notes Off (0x30) emits CC 123 on channels 0..=15
    mpu.write_command(cmd::ALL_NOTES_OFF);
    assert_eq!(mpu.read_data(), proto::ACK);
    for ch in 0u8..16 {
        assert_eq!(
            mpu.pop_midi_message(),
            Some(MidiMessage::ControlChange {
                channel: ch,
                controller: 123,
                value: 0,
            })
        );
    }
    assert_eq!(mpu.pop_midi_message(), None);
}

#[test]
fn rx_queue_overflow_and_status_flags() {
    let mut mpu = Mpu401::new();

    // Empty queue
    assert_eq!(mpu.read_status(), status::DSR);
    assert!(!mpu.irq_pending());
    assert_eq!(mpu.read_data(), 0xFF);

    // Fill to capacity - 1
    for i in 0..(RX_QUEUE_CAPACITY - 1) {
        assert!(mpu.receive_midi_in(i as u8));
        assert_eq!(mpu.read_status(), 0x00); // DSR=0 (data waiting), DRR=0 (not full)
        assert!(mpu.irq_pending());
    }

    // Fill final slot -> DRR becomes 1 (busy / full)
    assert!(mpu.receive_midi_in((RX_QUEUE_CAPACITY - 1) as u8));
    assert_eq!(mpu.rx_len(), RX_QUEUE_CAPACITY);
    assert_eq!(mpu.read_status(), status::DRR);
    assert!(mpu.irq_pending());

    // Overflow push fails and increments overflow counter
    assert!(!mpu.receive_midi_in(0xAA));
    assert_eq!(mpu.rx_overflow_count(), 1);

    // Reading one byte clears DRR while DSR stays 0
    assert_eq!(mpu.read_data(), 0);
    assert_eq!(mpu.read_status(), 0x00);

    // Drain remaining bytes in FIFO order
    for i in 1..RX_QUEUE_CAPACITY {
        assert_eq!(mpu.read_data(), i as u8);
    }

    // Empty again
    assert_eq!(mpu.read_status(), status::DSR);
    assert!(!mpu.irq_pending());
}

#[test]
fn midi_parser_edge_cases() {
    let mut parser = MidiParser::new();

    // Orphan data bytes before any status are ignored
    assert_eq!(parser.feed(0x40), None);
    assert_eq!(parser.running_status(), None);

    // System Common clears running status
    assert_eq!(parser.feed(0x90), None);
    assert_eq!(parser.running_status(), Some(0x90));
    assert_eq!(parser.feed(0xF3), None); // Song Select
    assert_eq!(parser.running_status(), None);
    assert_eq!(parser.feed(5), Some(MidiMessage::SongSelect(5)));
    assert_eq!(parser.feed(0xF1), None);
    assert_eq!(parser.feed(0x2A), Some(MidiMessage::MtcQuarterFrame(0x2A)));
    assert_eq!(parser.feed(0xF2), None);
    assert_eq!(parser.feed(0x01), None);
    assert_eq!(
        parser.feed(0x02),
        Some(MidiMessage::SongPositionPointer(0x0101))
    );

    // Implicit SysEx termination by TuneRequest (0xF6) emits both SysEx and TuneRequest
    assert_eq!(parser.feed(0xF0), None);
    assert!(parser.in_sysex());
    assert_eq!(parser.feed(0x7D), None);
    let mut emitted = [None, None];
    let mut count = 0;
    parser.feed_with(0xF6, |msg| {
        emitted[count] = Some(msg);
        count += 1;
    });
    assert_eq!(count, 2);
    assert_eq!(
        emitted[0],
        Some(MidiMessage::SysEx {
            len: 1,
            truncated: false,
        })
    );
    assert_eq!(parser.last_sysex(), &[0x7D]);
    assert_eq!(emitted[1], Some(MidiMessage::TuneRequest));
    assert!(!parser.in_sysex());

    // SysEx truncation beyond MAX_SYSEX_PAYLOAD
    parser.feed(0xF0);
    for i in 0..(MAX_SYSEX_PAYLOAD + 10) {
        assert_eq!(parser.feed((i & 0x7F) as u8), None);
    }
    let msg = parser.feed(0xF7);
    assert_eq!(
        msg,
        Some(MidiMessage::SysEx {
            len: MAX_SYSEX_PAYLOAD as u16,
            truncated: true,
        })
    );
    assert_eq!(parser.last_sysex().len(), MAX_SYSEX_PAYLOAD);
    assert!(parser.last_sysex_truncated());
}

#[cfg(feature = "alloc")]
#[test]
fn vec_sink_streaming_and_drain() {
    use mpu401::VecSink;

    let mut mpu = Mpu401::new();
    let mut sink = VecSink::new();

    mpu.write_command(cmd::ENTER_UART_MODE);
    assert_eq!(mpu.read_data(), proto::ACK);

    for &b in &[0x91, 72, 127] {
        mpu.write_data_with(b, &mut sink);
    }

    assert_eq!(sink.raw_bytes, &[0x91, 72, 127]);
    assert_eq!(
        sink.messages,
        &[MidiMessage::NoteOn {
            channel: 1,
            note: 72,
            velocity: 127,
        }]
    );

    // Internal queues also buffered the same stream and can be drained to another sink
    let mut drained = VecSink::new();
    mpu.drain_to_sink(&mut drained);
    assert_eq!(drained, sink);

    // SysEx delivery via VecSink::on_sysex
    let mut sysex_sink = VecSink::new();
    for &b in &[0xF0, 0x41, 0x10, 0x42, 0x12, 0xF7] {
        mpu.write_data_with(b, &mut sysex_sink);
    }
    assert_eq!(sysex_sink.sysex, vec![vec![0x41, 0x10, 0x42, 0x12]]);
    assert_eq!(
        sysex_sink.messages,
        vec![MidiMessage::SysEx {
            len: 4,
            truncated: false,
        }]
    );
}

#[test]
fn midi_message_and_mpu401_compact_sizes() {
    assert!(
        core::mem::size_of::<MidiMessage>() <= 8,
        "MidiMessage must stay <= 8 bytes, got {}",
        core::mem::size_of::<MidiMessage>()
    );
    assert!(
        core::mem::size_of::<Mpu401>() <= 2048,
        "Mpu401 should remain compact, got {}",
        core::mem::size_of::<Mpu401>()
    );
}

#[test]
fn multi_track_interleaved_running_status_reemits_wire_status() {
    let mut mpu = Mpu401::new();

    // 1. Test via WantToSendTrack (0xD0 / 0xD1) interleaving:
    // Track 0 establishes running status 0x90 (ch 0)
    mpu.write_command(cmd::WANT_TO_SEND_TRACK_BASE);
    assert_eq!(mpu.read_data(), proto::ACK);
    for &b in &[0x90, 60, 100] {
        mpu.write_data(b);
    }
    assert_eq!(
        mpu.pop_midi_message(),
        Some(MidiMessage::NoteOn {
            channel: 0,
            note: 60,
            velocity: 100,
        })
    );

    // Track 1 establishes running status 0x91 (ch 1) -> wire running status is now 0x91
    mpu.write_command(cmd::WANT_TO_SEND_TRACK_BASE + 1);
    assert_eq!(mpu.read_data(), proto::ACK);
    for &b in &[0x91, 72, 80] {
        mpu.write_data(b);
    }
    assert_eq!(
        mpu.pop_midi_message(),
        Some(MidiMessage::NoteOn {
            channel: 1,
            note: 72,
            velocity: 80,
        })
    );

    // Track 0 sends a running-status NoteOn (no status byte) -> must re-emit 0x90 on wire!
    mpu.write_command(cmd::WANT_TO_SEND_TRACK_BASE);
    assert_eq!(mpu.read_data(), proto::ACK);
    mpu.write_data(64);
    mpu.write_data(90);
    assert_eq!(
        mpu.pop_midi_message(),
        Some(MidiMessage::NoteOn {
            channel: 0,
            note: 64,
            velocity: 90,
        })
    );

    // 2. Test via Intelligent-mode sequencer tracks 0 and 1 with delta timing:
    mpu.reset();
    // 120 BPM, 120 PPQN => 240 ticks/sec (1 tick = 4166.67 us)
    mpu.write_command(cmd::TIMEBASE_120);
    assert_eq!(mpu.read_data(), proto::ACK);
    mpu.write_command(cmd::SET_TEMPO);
    assert_eq!(mpu.read_data(), proto::ACK);
    mpu.write_data(120);
    mpu.write_command(cmd::SET_ACTIVE_TRACKS);
    assert_eq!(mpu.read_data(), proto::ACK);
    mpu.write_data(0b0000_0011); // Tracks 0 and 1
    mpu.write_command(cmd::START_PLAY);
    assert_eq!(mpu.read_data(), proto::ACK);

    // Tick 1: requests for track 0 (0xF0) and track 1 (0xF1)
    assert_eq!(mpu.tick_microseconds(4_500), 1);
    assert_eq!(mpu.read_data(), 0xF0);
    // Track 0: delta=0, NoteOn ch0 note 60 vel 100 -> fires immediately
    for &b in &[0, 0x90, 60, 100] {
        mpu.write_data(b);
    }
    assert_eq!(
        mpu.pop_midi_message(),
        Some(MidiMessage::NoteOn {
            channel: 0,
            note: 60,
            velocity: 100,
        })
    );

    // Track 1: delta=2, NoteOn ch1 note 72 vel 80 -> buffered
    assert_eq!(mpu.read_data(), 0xF1);
    for &b in &[2, 0x91, 72, 80] {
        mpu.write_data(b);
    }
    assert_eq!(mpu.pop_midi_message(), None);

    // Tick 2: Track 0 requests again (delta was 0); respond with delta=3, running status note 64 vel 95
    assert_eq!(mpu.tick_microseconds(4_500), 1);
    assert_eq!(mpu.read_data(), 0xF0);
    for &b in &[3, 64, 95] {
        mpu.write_data(b);
    }
    assert_eq!(mpu.pop_midi_message(), None);

    // Tick 3: Track 1 counter hits 0 -> emits ch1 note 72 vel 80 (wire running status = 0x91)
    assert_eq!(mpu.tick_microseconds(4_000), 1);
    assert_eq!(
        mpu.pop_midi_message(),
        Some(MidiMessage::NoteOn {
            channel: 1,
            note: 72,
            velocity: 80,
        })
    );
    assert_eq!(mpu.read_data(), 0xF1);
    mpu.write_data(proto::ALL_END);

    // Advance 2 more ticks (ticks 4 and 5): Track 0 counter hits 0 -> must re-emit 0x90, NOT bleed onto ch1!
    assert_eq!(mpu.tick_microseconds(8_500), 2);
    assert_eq!(
        mpu.pop_midi_message(),
        Some(MidiMessage::NoteOn {
            channel: 0,
            note: 64,
            velocity: 95,
        })
    );
}

#[test]
fn intelligent_mode_track_event_fires_on_exact_delta_tick() {
    let mut mpu = Mpu401::new();

    // 100 BPM, 120 PPQN => 200 ticks/sec => exactly 5,000 us per tick
    mpu.write_command(cmd::SET_ACTIVE_TRACKS);
    assert_eq!(mpu.read_data(), proto::ACK);
    mpu.write_data(0b0000_0001); // Track 0
    mpu.write_command(cmd::START_PLAY);
    assert_eq!(mpu.read_data(), proto::ACK);

    // Tick 1 triggers initial track 0 request
    assert_eq!(mpu.tick_microseconds(5_000), 1);
    assert_eq!(mpu.read_data(), 0xF0);

    // Respond with delta = 10, NoteOn ch0 note 60 vel 100
    for &b in &[10, 0x90, 60, 100] {
        mpu.write_data(b);
    }
    // Must NOT fire at tick 0
    assert_eq!(mpu.pop_midi_message(), None);

    // Ticks 1..=9: still must NOT fire
    for tick in 1..=9 {
        assert_eq!(mpu.tick_microseconds(5_000), 1);
        assert_eq!(mpu.track_counter(0), 10 - tick);
        assert_eq!(
            mpu.pop_midi_message(),
            None,
            "note fired prematurely on tick {tick}"
        );
    }

    // Tick 10: note fires!
    assert_eq!(mpu.tick_microseconds(5_000), 1);
    assert_eq!(mpu.track_counter(0), 0);
    assert_eq!(
        mpu.pop_midi_message(),
        Some(MidiMessage::NoteOn {
            channel: 0,
            note: 60,
            velocity: 100,
        })
    );
    assert_eq!(mpu.read_data(), 0xF0);

    // Respond with delta = 0, NoteOff ch0 note 60 vel 0 -> fires immediately!
    for &b in &[0, 0x80, 60, 0] {
        mpu.write_data(b);
    }
    assert_eq!(
        mpu.pop_midi_message(),
        Some(MidiMessage::NoteOff {
            channel: 0,
            note: 60,
            velocity: 0,
        })
    );
}

#[test]
fn midi_in_f0_to_f7_never_hijacks_track_timing() {
    let mut mpu = Mpu401::new();

    // Activate track 0 (not playing yet, or even while playing)
    mpu.write_command(cmd::SET_ACTIVE_TRACKS);
    assert_eq!(mpu.read_data(), proto::ACK);
    mpu.write_data(0b0000_0001);

    // External MIDI IN receives a SysEx message starting with 0xF0 and ending with 0xF7
    for &b in &[0xF0, 0x41, 0x10, 0xF7] {
        assert!(mpu.receive_midi_in(b));
    }

    // Host reads the 0xF0 byte from MIDI IN
    assert_eq!(mpu.read_data(), 0xF0);

    // If 0xF0 had hijacked DataInputState into TrackTiming { track: 0 }, writing a byte
    // would overwrite track_counter(0) or enter TrackMessage and emit MIDI OUT!
    mpu.write_data(42);
    mpu.write_data(0x90);
    mpu.write_data(60);
    mpu.write_data(100);
    assert_eq!(mpu.track_counter(0), 0);
    assert_eq!(mpu.pop_midi_message(), None);

    // Remaining MIDI IN bytes read cleanly in order
    assert_eq!(mpu.read_data(), 0x41);
    assert_eq!(mpu.read_data(), 0x10);
    assert_eq!(mpu.read_data(), 0xF7);
}

#[test]
fn want_to_send_system_implicit_sysex_termination_resets_to_idle() {
    let mut mpu = Mpu401::new();

    // Start WantToSendSystem (0xDF) with a SysEx frame
    mpu.write_command(cmd::WANT_TO_SEND_SYSTEM);
    assert_eq!(mpu.read_data(), proto::ACK);
    mpu.write_data(0xF0);
    mpu.write_data(0x41);
    // Interleaved Real-Time (0xF8) must NOT terminate SysEx
    mpu.write_data(0xF8);
    mpu.write_data(0x10);
    // Implicitly terminate SysEx with TuneRequest (0xF6)
    mpu.write_data(0xF6);

    assert_eq!(
        mpu.pop_midi_message(),
        Some(MidiMessage::RealTime(RealTimeMessage::TimingClock))
    );
    assert_eq!(
        mpu.pop_midi_message(),
        Some(MidiMessage::SysEx {
            len: 2,
            truncated: false,
        })
    );
    assert_eq!(mpu.last_sysex(), &[0x41, 0x10]);
    assert_eq!(mpu.pop_midi_message(), Some(MidiMessage::TuneRequest));

    // DataInputState must now be Idle: stray data writes must be ignored, not emitted to MIDI OUT!
    while mpu.pop_midi_byte().is_some() {}
    mpu.write_data(0x7F);
    mpu.write_data(0xF7);
    assert_eq!(mpu.pop_midi_byte(), None);
    assert_eq!(mpu.pop_midi_message(), None);
}

#[test]
fn tick_microseconds_u32_max_is_bounded_and_exact() {
    let mut mpu = Mpu401::new();

    // Max tempo (250 BPM), max relative tempo (255), max timebase (192 PPQN)
    // with Clock-to-Host rate = 1 tick: worst-case ~13.7M ticks in a single call!
    mpu.write_command(cmd::TIMEBASE_192);
    assert_eq!(mpu.read_data(), proto::ACK);
    mpu.write_command(cmd::SET_TEMPO);
    assert_eq!(mpu.read_data(), proto::ACK);
    mpu.write_data(250);
    mpu.write_command(cmd::SET_RELATIVE_TEMPO);
    assert_eq!(mpu.read_data(), proto::ACK);
    mpu.write_data(255);
    mpu.write_command(cmd::SET_CLOCK_TO_HOST_RATE);
    assert_eq!(mpu.read_data(), proto::ACK);
    mpu.write_data(1);
    mpu.write_command(cmd::CLOCK_TO_HOST_ON);
    assert_eq!(mpu.read_data(), proto::ACK);

    let ticks = mpu.tick_microseconds(u32::MAX);
    // Expected: floor(u32::MAX * 250 * 255 * 192 / (60_000_000 * 64)) = 13_690_208
    let expected = (u64::from(u32::MAX) * 250 * 255 * 192 / (60_000_000 * 64)) as u32;
    assert_eq!(ticks, expected);
    assert_eq!(mpu.total_ticks(), u64::from(expected));
    assert_eq!(mpu.rx_len(), RX_QUEUE_CAPACITY);
    assert_eq!(mpu.rx_overflow_count(), expected - RX_QUEUE_CAPACITY as u32);
    assert_eq!(mpu.read_data(), proto::CLOCK_TO_HOST);
}

#[test]
fn zero_capacity_queues_are_safe() {
    let mut bq = ByteQueue::<0>::new();
    assert_eq!(bq.capacity(), 0);
    assert!(bq.is_empty());
    assert!(bq.is_full());
    assert_eq!(bq.peek(), None);
    assert_eq!(bq.pop(), None);
    assert!(!bq.push(0x42));
    assert_eq!(bq.overflow_count(), 1);
    assert_eq!(bq.len(), 0);

    let mut rq = RingQueue::<u8, 0>::new();
    assert_eq!(rq.capacity(), 0);
    assert!(rq.is_empty());
    assert!(rq.is_full());
    assert_eq!(rq.pop(), None);
    assert!(!rq.push(0x42));
    assert_eq!(rq.overflow_count(), 1);
    assert_eq!(rq.len(), 0);
}

#[test]
fn ack_drr_and_empty_data_port_latch() {
    let mut mpu = Mpu401::new();
    // Before any RX read, empty data port reads 0xFF and status is DSR=1, DRR=0.
    assert_eq!(mpu.read_status(), status::DSR);
    assert_eq!(mpu.read_data(), 0xFF);

    // Command write enqueues ACK and asserts DRR until the ACK is consumed.
    mpu.write_command(cmd::RESET);
    assert_eq!(mpu.read_status(), status::DRR);
    assert_eq!(mpu.read_data(), proto::ACK);
    assert_eq!(mpu.read_status(), status::DSR);

    // Subsequent empty reads return the last latched RX byte (0xFE).
    mpu.write_command(cmd::ENTER_UART_MODE);
    assert_eq!(mpu.read_status(), status::DRR);
    assert_eq!(mpu.read_data(), proto::ACK);
    assert_eq!(mpu.read_status(), status::DSR);
    assert_eq!(mpu.read_data(), proto::ACK);
}
