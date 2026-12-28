#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only

from argparse import Namespace
from functools import cache
import hashlib
import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
from unittest.mock import patch
import wave

from original_four_note_reference import host_telemetry, native_objects_built, verify_trace
from offline_workload_matrix import (WORKLOADS, Workload, portable_midi, run_matrix,
                                     verify_blofeld_capture, verify_capture)


@cache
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


def verify_portable_midi(binary):
    for name in WORKLOADS:
        frames, events = describe(binary, name)
        midi = portable_midi(Workload(name, frames, tuple(events)))
        assert midi[:14] == b"MThd\x00\x00\x00\x06\x00\x00\x00\x01\x5d\xc0"
        assert midi[14:18] == b"MTrk"
        assert int.from_bytes(midi[18:22], "big") == len(midi) - 22
        assert midi[22:29] == b"\x00\xff\x51\x03\x07\xa1\x20"
        pos = 29
        tick = 0
        decoded = []
        while pos < len(midi):
            step = 0
            while True:
                byte = midi[pos]
                pos += 1
                step = (step << 7) | (byte & 127)
                if byte < 128:
                    break
            tick += step
            message = midi[pos:pos + 3]
            pos += 3
            if message == b"\xff\x2f\x00":
                break
            decoded.append((tick, *message))
        assert pos == len(midi) and tick == frames
        assert decoded == [event for event in events if event != (2048, 176, 115, 8)]


def verify_diagnostics(binary):
    def rejected(check, *args, **kwargs):
        try:
            check(*args, **kwargs)
        except ValueError:
            return
        raise AssertionError(f"Invalid input accepted by {check.__name__}")

    builds = ("Native objects built startup armv5=0 sharc=0\n"
              "Native objects built render armv5=0 sharc=0\n")
    native_objects_built(builds, require_warm=True)
    for bad in ("", builds + builds, builds.replace("startup armv5=0", "startup armv5=1"),
                builds.replace("render armv5=0 sharc=0", "render armv5=0 sharc=2")):
        rejected(native_objects_built, bad, require_warm=True)
    owners = ("DSP ownership startup control=9 deferred=2 link_intervals=3\n"
              "DSP ownership render control=1 deferred=0 link_intervals=4\n")
    result = host_telemetry(owners, 1)["dsp_ownership"]
    assert result["startup"] == {"control": 9, "deferred": 2, "link_intervals": 3}
    assert result["render"] == {"control": 1, "deferred": 0, "link_intervals": 4}
    for bad in (owners + owners, owners.splitlines()[0], owners.replace("control=1", "control=-1")):
        rejected(host_telemetry, bad, 1)

    # The final sample still admits a simultaneous pad event. A later FLAG is excluded.
    records = [(4, 0x123456789ABC, 0x92001, 2, 1, 48, 1), (8, 6, 0, 6, 0, 0, 0),
               (8, 2, 2, 4, 0, 0, 0), (8, 3, 0, 7, 0, 0, 0)]
    expected = b"A1TRACE1" + b"".join(struct.pack("<QQIBBBB", *row) for row in records)
    digest = hashlib.sha256(expected).hexdigest()
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / "cutoff.trace"
        subprocess.run([binary, "--check-trace-capture", path], check=True)
        assert path.read_bytes() == expected
        assert verify_trace(path, 3, digest) == {"events": 3, "sha256": digest}
        for bad in (b"", expected[:-1], expected + b"x", expected[:-1] + b"x",
                    expected[:32] + expected[56:80] + expected[32:56] + expected[80:]):
            path.write_bytes(bad)
            rejected(verify_trace, path, 3, digest)


def verify_fixture_capture():
    workload = Workload("fixture", 3, ((0, 144, 60, 111),))
    records = b"".join(struct.pack("<Q4I", at, sample, 3, 5, 0)
                       for at, sample in ((100, 7), (9600, 32768), (19100, 1)))
    output = ("OS 1.36 foreground and MIDI listener ready at board cycle 99\n"
              "UART1 read byte 144\nUART1 read byte 60\nUART1 read byte 111\n"
              "Captured 3 stamped DAC frames with 3 original UART1 reads in 0.1 s after readiness\n"
              "Workload fixture pcm_seconds=6.25e-05 startup_seconds=1 realtime_factor=0.000625\n"
              "SHARC reference serial dispatches startup=11 render=22\n"
              "Scheduled inter-SHARC TDM slots startup=33 render=44\n")
    with tempfile.TemporaryDirectory() as directory:
        dac, log = Path(directory) / "fixture.dac", Path(directory) / "fixture.log"
        dac.write_bytes(records)
        log.write_text(output)
        result = verify_capture(workload, dac, log)
        assert result["nonzero_frames_by_pair"] == [1, 0]
        assert result["realtime_factor"] == 0.000625
        assert result["sharc_reference_serial_dispatches"] == {"startup": 11, "render": 22}
        assert result["scheduled_sharc_tdm_slots"] == {"startup": 33, "render": 44}
        log.write_text(output + "Native objects built startup armv5=5 sharc=7\n"
                       "Native objects built render armv5=0 sharc=2\n")
        assert verify_capture(workload, dac, log)["native_objects_built"] == {
            "startup": {"armv5": 5, "sharc": 7}, "render": {"armv5": 0, "sharc": 2},
        }

        counters = "Host process render cycles=6000000 instructions=1500000\n"
        waits = ("Host waits dsp=0 collection_count=2 collection_ns=500 peer_count=0 peer_ns=0 idle_ns=40\n"
                 "Host waits dsp=1 collection_count=0 collection_ns=0 peer_count=1 peer_ns=50 idle_ns=80\n")
        guests = "Guest instructions render arm=10000 dsp0=7000 dsp1=8000 dma_grants=33\n"
        callers = "SHARC caller windows render total=9 clocks=2000\n"
        log.write_text(output + counters + waits + guests + callers)
        result = verify_capture(workload, dac, log)
        assert result["guest_instructions"] == {"arm": 10000, "dsp0": 7000, "dsp1": 8000}
        assert result["instructions_per_audio_second"]["dsp0"] == 112_000_000
        assert result["dma_grants"] == 33
        assert result["process_instructions_per_guest"] == 60
        assert result["process_cycles_per_guest"] == 240
        assert result["sharc_caller"] == {"windows": 9, "clocks": 2000}
        log.write_text(output + guests)
        assert "process_cycles_per_guest" not in verify_capture(workload, dac, log)
        log.write_text(output + counters + waits)
        result = verify_capture(workload, dac, log)
        assert result["host_work"]["frames_per_million_instructions"] == 2
        assert result["host_work"]["frames_per_billion_cycles"] == 500
        assert result["host_waits"][0]["collection_ns"] == 500
        assert result["host_waits"][1]["peer_ns"] == 50
        log.write_text(output + "Host process render counters unavailable\n" + waits)
        assert "host_work" not in verify_capture(workload, dac, log)
        for malformed in (guests + guests, guests.replace("7000", "0"), guests.replace("dsp0", "dsp1"),
                          callers + callers, callers.replace("total=", "count="),
                          counters + counters, counters.replace("6000000", "0"),
                          waits.replace("dsp=1", "dsp=0"), waits.splitlines()[0]):
            log.write_text(output + malformed)
            try:
                verify_capture(workload, dac, log)
            except ValueError:
                continue
            raise AssertionError("Invalid host telemetry was accepted")

        zero_periodic = ("Periodic dispatches startup sharc=0 serial=0 pru=0 auxclk=0\n"
                         "Periodic dispatches render sharc=0 serial=0 pru=0 auxclk=0\n")
        log.write_text(output + zero_periodic)
        result = verify_capture(workload, dac, log, require_zero_periodic_dispatches=True)
        zero_counts = {"sharc": 0, "serial": 0, "pru": 0, "auxclk": 0}
        assert result["periodic_dispatches"] == {"startup": zero_counts, "render": zero_counts}
        for report in ("", zero_periodic + zero_periodic,
                       zero_periodic.replace("startup sharc=0", "startup sharc=1"),
                       zero_periodic.replace("render sharc=0 serial=0", "render sharc=0 serial=1")):
            log.write_text(output + report)
            try:
                verify_capture(workload, dac, log, require_zero_periodic_dispatches=True)
            except ValueError as error:
                assert "periodic" in str(error).lower()
            else:
                raise AssertionError("Invalid periodic dispatch report was accepted")
        log.write_text(output.replace("startup=11 render=22", "startup=0 render=0"))
        verify_capture(workload, dac, log, require_zero_sharc_reference_dispatches=True)
        for dispatches in ("startup=11 render=0", "startup=0 render=22"):
            log.write_text(output.replace("startup=11 render=22", dispatches))
            try:
                verify_capture(workload, dac, log, require_zero_sharc_reference_dispatches=True)
            except ValueError as error:
                assert "SHARC reference serial dispatches" in str(error)
            else:
                raise AssertionError("A reference serial dispatch was accepted")
        for data, text in ((records[:-1], output), (records[:24] * 3, output),
                           (records, output.replace("byte 60", "byte 61"))):
            dac.write_bytes(data)
            log.write_text(text)
            try:
                verify_capture(workload, dac, log)
            except ValueError:
                continue
            raise AssertionError("Invalid fixture capture was accepted")

        idle = Workload("idle", 3, ())
        silence = b"".join(struct.pack("<Q4I", at, 0, 0, 0, 0) for at in (100, 9600, 19100))
        idle_log = output.replace("UART1 read byte 144\nUART1 read byte 60\nUART1 read byte 111\n", "")
        log.write_text(idle_log.replace("with 3 original", "with 0 original").replace("fixture", "idle"))
        dac.write_bytes(silence)
        assert verify_capture(idle, dac, log)["nonzero_frames_by_pair"] == [0, 0]
        dac.write_bytes(records)
        try:
            verify_capture(idle, dac, log)
        except ValueError as error:
            assert "expected silence" in str(error)
        else:
            raise AssertionError("Audible idle fixture was accepted")


def verify_blofeld_fixture_capture():
    workload = Workload("fixture", 8, ((0, 144, 60, 111),))
    samples = b"\0" * 36 + b"\1\0\0\0\0\0"
    output = ("Ready: original MIDI identity and PCM; musical origin=456000000 ticks\n"
              "Rendered: 7 stereo frames, 0.000s at 44100Hz; preparation=0.716s "
              "startup=0.903s startup-execution=0.903s active=0.021s total=1.640s; "
              "frames/s=333.333 RTF=0.008x total-RTF=0.000x; device-underruns=0; "
              "MIDI deadline deviation=unmeasured\n")
    with tempfile.TemporaryDirectory() as directory:
        wav, log = Path(directory) / "fixture.wav", Path(directory) / "fixture.log"
        with wave.open(str(wav), "wb") as audio:
            audio.setparams((2, 3, 44100, 0, "NONE", "not compressed"))
            audio.writeframes(samples)
        log.write_text(output)
        result = verify_blofeld_capture(workload, wav, log)
        assert result["pcm_frames"] == 7 and result["nonzero_stereo_frames"] == 1
        assert result["realtime_factor"] == 0.008 and result["ready_tick"] == 456000000
        for data, text in ((wav.read_bytes(), output.replace("device-underruns=0", "device-underruns=1")),
                           (wav.read_bytes()[:-1], output)):
            wav.write_bytes(data)
            log.write_text(text)
            try:
                verify_blofeld_capture(workload, wav, log)
            except ValueError:
                continue
            raise AssertionError("Invalid Blofeld fixture capture was accepted")


def verify_matrix_repeats():
    row = {"dac_sha256": "same", "pcm_seconds": 0.5, "ready_tick": 80,
           "startup_seconds": 1.0, "render_seconds": 0.25, "realtime_factor": 2.0}
    row["host_work"] = {"frames_per_million_instructions": 2, "frames_per_billion_cycles": 500}
    row["host_waits"] = [{"collection_ns": 12500000, "peer_ns": 1000, "idle_ns": 10000}] * 2
    faster = dict(row, render_seconds=0.125, realtime_factor=4.0)
    different = dict(faster, dac_sha256="changed")
    with tempfile.TemporaryDirectory() as directory:
        output = Path(directory)
        args = Namespace(run=True, blofeld=None, output=output, repeat=3)
        with patch("offline_workload_matrix.run_case", side_effect=[row, faster, different]):
            assert run_matrix(args, [Workload("fixture", 24000, ())], [{}]) == [
                "fixture (Lead A1, run 3)"]
        summary, = json.loads((output / "summary.json").read_text())
        assert (summary["verified"], summary["requested"], summary["median_realtime_factor"]
                ) == (2, 3, 3.0)
        assert summary["median_host_work"] == row["host_work"]
        assert summary["median_host_waits"] == row["host_waits"]
        assert abs(summary["median_collection_fraction"] - 0.15) < 1e-10
        assert json.loads((output / "repeats/3/fixture/result.json").read_text()) == different


def main(binary):
    reference(binary)
    assert verify_workload(binary, "idle", 8192, 0, 0, set()) == []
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
    combined = verify_workload(binary, "multi-midi-stress", 49152, 25, 24, {1, 2, 3, 4})
    combined_controls = [(frame, status) for frame, status, _, _ in combined
                         if 4096 <= frame < 20480]
    assert combined_controls == [(frame, status | ((n // 2) % 4))
                                 for n, (frame, status) in enumerate(controls)]
    assert combined[-2:] == stress[-2:]
    bad = subprocess.run([binary, "--describe-workload", "unknown"], capture_output=True, text=True)
    assert bad.returncode and "Unknown MIDI workload" in bad.stderr
    verify_portable_midi(binary)
    verify_diagnostics(binary)
    verify_fixture_capture()
    verify_blofeld_fixture_capture()
    verify_matrix_repeats()


if __name__ == "__main__":
    main(sys.argv[1])
