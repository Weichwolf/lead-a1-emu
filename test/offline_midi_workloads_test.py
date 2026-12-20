#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only

import subprocess
import sys


def describe(binary, name):
    lines = subprocess.check_output([binary, "--describe-workload", name], text=True).splitlines()
    actual, rate, frames = lines[0].split()
    assert actual == name and int(rate) == 48_000
    return int(frames), [tuple(map(int, line.split())) for line in lines[1:]]


def verify_workload(binary, name, frames, note_count, peak, channels):
    count, events = describe(binary, name)
    assert count == frames, name
    held = set()
    seen_channels = set()
    notes = 0
    high_water = 0
    previous_frame = 0
    serial_end = 0
    for frame, status, data1, data2 in events:
        assert previous_frame <= frame < frames, (name, frame)
        previous_frame = frame
        assert 128 <= status <= 239 and 0 <= data1 <= 127 and 0 <= data2 <= 127
        # Compare in units of 1/3125 audio samples. Each UART packet has 30 serial bits.
        serial_end = max(serial_end, frame * 3125) + 3 * 48_000
        kind, channel = status & 0xF0, status & 0x0F
        identity = channel, data1
        if kind == 0x90:
            assert data2 and identity not in held
            held.add(identity)
            seen_channels.add(channel + 1)
            notes += 1
            high_water = max(high_water, len(held))
        elif kind == 0x80:
            held.remove(identity)
    assert serial_end < frames * 3125, name
    assert (notes, high_water, seen_channels, held) == (note_count, peak, channels, set()), name
    return events


def reference(binary):
    events = verify_workload(binary, "four-note", 8192, 4, 4, {1})
    pitches = (60, 64, 67, 72)
    assert events == ([(2048, 0xB0, 115, 8)]
                      + [(2176, 0x90, pitch, 111) for pitch in pitches]
                      + [(4736, 0x80, pitch, 0) for pitch in pitches])


def main(binary):
    reference(binary)
    verify_workload(binary, "single", 8192, 3, 1, {1})
    chords = verify_workload(binary, "chords-pedal", 12288, 6, 6, {1})
    assert [(frame, data2) for frame, status, data1, data2 in chords
            if status == 0xB0 and data1 == 64] == [(2176, 127), (6656, 0)]
    verify_workload(binary, "multi-four", 12288, 24, 24, {1, 2, 3, 4})
    verify_workload(binary, "voice-pressure", 12288, 32, 32, {1})
    stress = verify_workload(binary, "midi-stress", 49152, 13, 12, {1})
    controls = [(frame, status) for frame, status, _, _ in stress if 4096 <= frame < 20480]
    assert controls == [(4096 + n * 375 // 4, 0xB0 if n % 2 == 0 else 0xE0) for n in range(175)]
    assert stress[-2:] == [(40960, 0x90, 60, 111), (45056, 0x80, 60, 0)]
    bad = subprocess.run([binary, "--describe-workload", "unknown"], capture_output=True, text=True)
    assert bad.returncode and "Unknown MIDI workload" in bad.stderr


if __name__ == "__main__":
    main(sys.argv[1])
