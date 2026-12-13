# mpu401

**Pure Rust, zero-dependency, `#![no_std]` model of the Roland MPU-401 / NEC MPU-PC98II MIDI interface controller (UART & Intelligent modes) with a zero-allocation MIDI 1.0 byte-stream parser.**

[![License](https://img.shields.io/badge/license-MIT%2FApache--2.0-blue.svg)](#license)
[![no_std](https://img.shields.io/badge/no__std-compatible-success.svg)](#features)

The Roland MPU-401 (and NEC's PC-98 bus implementation, the **MPU-PC98II** at ports `0xE0D0`/`0xE0D2`, plus the IBM PC ISA mapping at `0x330`/`0x331`) is a two-port MIDI controller supporting both **UART (dumb pass-through)** mode and **Intelligent** mode (an 8-track timing sequencer, tempo/timebase clock generator, and command/ACK protocol).

`mpu401` models the register interface, RX/TX queues, Intelligent-mode sequencer clock, and MIDI 1.0 wire parser with zero dependencies and zero `unsafe` code, making it reusable across PC-98, DOS/IBM PC, X68000, and standalone `.MID` / synthesizer toolchains.

---

## Features

- **Zero dependencies**: `[dependencies]` is empty.
- **`#![no_std]`**: `default = ["std"]`, `std = ["alloc"]`, `alloc = []`; the entire controller (`Mpu401`) and MIDI parser (`MidiParser`) require no allocator (`VecSink` is an optional convenience enabled by `alloc`).
- **`#![forbid(unsafe_code)]`**.
- **PC-98 & IBM PC register semantics**: active-low `DSR` (bit 7, `0x80`) and `DRR` (bit 6, `0x40`) status flags, `irq_pending()`, fixed-capacity 256-byte RX queue with overflow tracking.
- **Dual operating modes**:
  - **Reset (`0xFF`)**: returns to Intelligent mode and queues `0xFE` ACK.
  - **UART Mode (`0x3F`)**: queues `0xFE` ACK and streams all subsequent data-port writes straight to MIDI OUT until `0xFF` reset.
  - **Intelligent Mode**: tempo (`0xE0`), relative tempo (`0xE1`), graduation (`0xE2`), timebases (`0xC2`–`0xC8`: 48–192 PPQN), play start/stop/continue (`0x0A`/`0x05`/`0x0B`), active tracks (`0xEC`), track-request IRQs (`0xF0`–`0xF7`), clock-to-host (`0x94`/`0x95`/`0xE7` → `0xFD`), metronome (`0x83`–`0x85`), conductor (`0x8E`/`0x8F`), clear play counters/map (`0xB8`/`0xB9`), all-notes-off (`0x30`), want-to-send track/SysEx (`0xD0`–`0xD7`, `0xDF`), and version/revision/tempo queries (`0xAC`/`0xAD`/`0xAF`).
- **Clean-room MIDI 1.0 byte-stream parser** (`MidiParser`): handles Channel Voice messages with Running Status, System Common messages, SysEx framing (including implicit termination), and interleaved System Real-Time messages without heap allocation.

---

## Quickstart

```rust
use mpu401::{cmd, proto, status, MidiMessage, Mpu401};

let mut mpu = Mpu401::new();

// Retail PC-98 MPU-PC98II reset probe (ports 0xE0D2 / 0xE0D0):
assert_eq!(mpu.read_status() & status::DRR, 0);
mpu.write_command(cmd::RESET);
assert_eq!(mpu.read_status() & status::DSR, 0);
assert_eq!(mpu.read_data(), proto::ACK);

// Enter UART mode and send a Note On (Middle C, velocity 100)
mpu.write_command(cmd::ENTER_UART_MODE);
assert_eq!(mpu.read_data(), proto::ACK);

for byte in [0x90, 60, 100] {
    mpu.write_data(byte);
}

assert_eq!(
    mpu.pop_midi_message(),
    Some(MidiMessage::NoteOn { channel: 0, note: 60, velocity: 100 })
);
```

---

## Accuracy, honestly

| Part | Status | Source |
| --- | --- | --- |
| Status port bits (`DSR` bit 7 active-low, `DRR` bit 6 active-low) & `0xFF` → `0xFE` reset handshake | from the documentation & retail PC-98 driver probes | Roland MPU-401 Technical Reference Manual; PC-98 MPU-PC98II hardware spec |
| Firmware version (`0xAC` → `0x15`) & revision (`0xAD` → `0x01`) | from the documentation | Roland MPU-401 v1.5 standard response |
| Reset (`0xFF`) from UART mode queues `0xFE` ACK | modelled for broad game compatibility | Some original Roland MPU-401 ROMs omit `0xFE` when resetting from UART mode, while many PC-98/DOS drivers expect `0xFE` unconditionally |
| Intelligent-mode rational clock accumulator (`tempo * rel_tempo * ppqn / (60_000_000 * 64)`) | exact rational arithmetic (no float drift) | Derived from MIDI/MPU-401 tempo & PPQN specification |
| 8-track play counters, `0xF0`–`0xF7` track requests, `0xF8` timing overflow, `0xFC` all-end, `0xFD` clock-to-host | modelled from the specification | Roland MPU-401 Technical Reference Manual |
| Tempo graduation (`0xE2`) | parameter stored, ramp not yet applied per-tick | Documented; smooth ramp can be layered onto `step_one_tick` |
| Metronome (`0x83`–`0x85`) & Conductor (`0x8E`/`0x8F`) | mode flags stored and acknowledged; audible metronome beeper / conductor track `0xF9` events not emitted | Modeled as state flags |
| Recording / FSK sync / MIDI-Thru filtering | mode flags and record counter stored; inbound MIDI-IN passthrough filtering not synthesized | `receive_midi_in()` injects bytes directly into RX queue |
| MIDI 1.0 byte-stream parser (Running Status, Real-Time interleaving, SysEx up to 256 bytes) | exact per MIDI 1.0 specification (SysEx > 256 bytes sets `truncated = true`) | Complete MIDI 1.0 Detailed Specification |

Nothing here was measured on physical Roland/NEC silicon; all behavior is implemented clean-room from public specifications and verified by unit and integration tests.

---

## License

Licensed under either of:
- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE))
- MIT license ([LICENSE-MIT](LICENSE-MIT))
