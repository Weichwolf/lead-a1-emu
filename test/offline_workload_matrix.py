#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Export matched Blofeld MIDI inputs and optionally measure Lead A1 firmware loads."""

import argparse
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import platform
import re
import struct
import subprocess
import sys

from original_four_note_reference import RATE, verify as verify_four_note


WORKLOADS = ("idle", "single", "four-note", "chords-pedal", "multi-four", "voice-pressure",
             "midi-stress", "multi-midi-stress")
MULTI_CHANNEL = ("multi-four", "multi-midi-stress")
SLOT_A_SETUP = (2048, 0xB0, 115, 8)
DAC_FRAME = struct.Struct("<Q4I")
DAC_PERIOD = 9500
DAC_SAMPLE_MASK = 0xFFFFFF00


@dataclass(frozen=True)
class Workload:
    name: str
    frames: int
    events: tuple


def describe(binary, name):
    head, *events = subprocess.check_output(
        [binary, "--describe-workload", name], text=True
    ).splitlines()
    actual, rate, frames = head.split()
    if actual != name or int(rate) != RATE:
        raise ValueError(f"Unexpected workload description for {name}")
    return Workload(name, int(frames), tuple(tuple(map(int, line.split())) for line in events))


def delta(value):
    if not 0 <= value <= 0x0FFFFFFF:
        raise ValueError("MIDI delta exceeds the SMF limit")
    encoded = bytearray([value & 127])
    while value > 127:
        value >>= 7
        encoded.append((value & 127) | 128)
    return bytes(reversed(encoded))


def portable_midi(workload):
    # At 120 BPM with 24,000 ticks per quarter, one tick is one Lead A1 PCM frame.
    track = bytearray(b"\x00\xff\x51\x03\x07\xa1\x20")
    previous = 0
    for frame, status, data1, data2 in workload.events:
        if (frame, status, data1, data2) == SLOT_A_SETUP:
            continue
        track.extend(delta(frame - previous) + bytes((status, data1, data2)))
        previous = frame
    track.extend(delta(workload.frames - previous) + b"\xff\x2f\x00")
    return (struct.pack(">4sI3H", b"MThd", 6, 0, 1, RATE // 2)
            + struct.pack(">4sI", b"MTrk", len(track)) + track)


def only_match(pattern, output):
    matches = re.findall(pattern, output, re.MULTILINE)
    if len(matches) != 1:
        raise ValueError(f"Expected exactly one log record matching {pattern}")
    return matches[0]


def verify_capture(workload, dac, log):
    data = dac.read_bytes()
    if len(data) != workload.frames * DAC_FRAME.size:
        raise ValueError(f"{workload.name}: incomplete stamped DAC data")
    first_tick, *_ = DAC_FRAME.unpack_from(data)
    active = [0, 0]
    for frame, (tick, left_a, right_a, left_b, right_b) in enumerate(DAC_FRAME.iter_unpack(data)):
        if tick != first_tick + frame * DAC_PERIOD:
            raise ValueError(f"{workload.name}: discontinuous DAC at frame {frame}")
        active[0] += bool((left_a | right_a) & DAC_SAMPLE_MASK)
        active[1] += bool((left_b | right_b) & DAC_SAMPLE_MASK)
    if workload.events and not any(active):
        raise ValueError(f"{workload.name}: no nonzero DAC samples")
    if workload.name == "idle" and any(active):
        raise ValueError("idle: expected silence on both DAC pairs")

    output = log.read_text()
    ready = int(only_match(r"^OS 1\.36 foreground and MIDI listener ready at board cycle (\d+)\b",
                           output))
    expected_midi = tuple(byte for _, *message in workload.events for byte in message)
    actual_midi = tuple(map(int, re.findall(r"^UART1 read byte (\d+)$", output, re.MULTILINE)))
    if first_tick < ready or actual_midi != expected_midi:
        raise ValueError(f"{workload.name}: DAC readiness or committed MIDI differs")
    frames, reads, render = only_match(
        r"^Captured (\d+) stamped DAC frames with (\d+) original UART1 reads in (\S+) s after readiness$",
        output)
    name, startup = only_match(r"^Workload (\S+) pcm_seconds=\S+ startup_seconds=(\S+) "
                               r"realtime_factor=\S+$", output)
    if (name, int(frames), int(reads)) != (workload.name, workload.frames, len(actual_midi)):
        raise ValueError(f"{workload.name}: incorrect completion record")
    elapsed, startup = float(render), float(startup)
    if not all(math.isfinite(seconds) and seconds > 0 for seconds in (elapsed, startup)):
        raise ValueError(f"{workload.name}: invalid host timing")
    start_dispatches, render_dispatches = map(int, only_match(
        r"^SHARC reference serial dispatches startup=(\d+) render=(\d+)$", output))
    start_slots, render_slots = map(int, only_match(
        r"^Scheduled inter-SHARC TDM slots startup=(\d+) render=(\d+)$", output))
    result = {"dac_sha256": hashlib.sha256(data).hexdigest(), "ready_tick": ready,
              "first_dac_tick": first_tick, "nonzero_frames_by_pair": active,
              "uart1_bytes": len(actual_midi), "render_seconds": elapsed,
              "startup_seconds": startup, "realtime_factor": workload.frames / RATE / elapsed,
              "sharc_reference_serial_dispatches": {"startup": start_dispatches,
                                                    "render": render_dispatches},
              "scheduled_sharc_tdm_slots": {"startup": start_slots, "render": render_slots}}
    if workload.name == "four-note":
        verify_four_note(dac, log)
    return result


def run_case(args, workload, case, eeprom):
    firmware = args.run[0]
    inputs = dict(case, firmware_sha256=hashlib.sha256(firmware.read_bytes()).hexdigest(),
                  eeprom_sha256=hashlib.sha256(eeprom.read_bytes()).hexdigest())
    reference = None
    if args.reference:
        reference = json.loads((args.reference / workload.name / "result.json").read_text())
        for field in ("firmware_sha256", "eeprom_sha256", "lead_schedule_sha256", "pcm_frames"):
            if inputs[field] != reference[field]:
                raise ValueError(f"{workload.name}: reference differs in {field}")
    directory = args.output / workload.name
    directory.mkdir()
    dac, log = directory / "render.dac", directory / "render.log"
    with log.open("x") as stream:
        subprocess.run([args.binary, "--workload", workload.name, firmware, eeprom, dac],
                       check=True, stdout=stream, stderr=subprocess.STDOUT)
    result = verify_capture(workload, dac, log)
    result.update(inputs)
    if reference is not None:
        for field in ("dac_sha256", "ready_tick"):
            if result[field] != reference[field]:
                raise ValueError(f"{workload.name}: reference differs in {field}")
        result["matches_reference"] = True
    (directory / "result.json").write_text(json.dumps(result, indent=2) + "\n")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path, help="Built original-offline-ram executable")
    parser.add_argument("--output", type=Path, required=True, help="New output directory")
    parser.add_argument("--workload", action="append", choices=WORKLOADS,
                        help="Select one or more fixtures (default: all)")
    parser.add_argument("--run", type=Path, nargs=2, metavar=("FIRMWARE", "EEPROM"))
    parser.add_argument("--multi-eeprom", type=Path, help="EEPROM mapping slots A–D to channels 1–4")
    parser.add_argument("--cache-state", choices=("cold", "warm", "mixed"),
                        help="Starting state of the native object cache")
    parser.add_argument("--reference", type=Path, help="Baseline matrix to match exactly")
    args = parser.parse_args()
    names = tuple(dict.fromkeys(args.workload or WORKLOADS))
    if args.run and not args.cache_state:
        parser.error("--run requires --cache-state")
    if args.run and any(name in MULTI_CHANNEL for name in names) and not args.multi_eeprom:
        parser.error("running four-slot workloads requires --multi-eeprom")
    if args.reference and not args.run:
        parser.error("--reference requires --run")
    args.binary = args.binary.resolve(strict=True)

    args.output.mkdir(parents=True)
    cases = []
    workloads = [describe(args.binary, name) for name in names]
    for workload in workloads:
        midi = portable_midi(workload)
        (args.output / f"{workload.name}.mid").write_bytes(midi)
        cases.append({"name": workload.name, "pcm_frames": workload.frames,
                      "pcm_seconds": workload.frames / RATE,
                      "midi_sha256": hashlib.sha256(midi).hexdigest(),
                      "lead_schedule_sha256": hashlib.sha256(
                          json.dumps(workload.events).encode()).hexdigest(),
                      "lead_uart_bytes": len(workload.events) * 3})
    manifest = {"lead_pcm_hz": RATE, "cases": cases}
    if args.run:
        manifest.update(platform=platform.platform(), cache_state_at_start=args.cache_state,
                        binary_sha256=hashlib.sha256(args.binary.read_bytes()).hexdigest())
    (args.output / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    if args.run:
        failures = []
        print("Workload          PCM (s)   Startup (s)   Render (s)   Real-time factor", flush=True)
        for workload, case in zip(workloads, cases):
            eeprom = args.multi_eeprom if workload.name in MULTI_CHANNEL else args.run[1]
            try:
                row = run_case(args, workload, case, eeprom)
            except (OSError, ValueError, subprocess.CalledProcessError) as error:
                failures.append(workload.name)
                print(f"{workload.name}: {error}", file=sys.stderr, flush=True)
                continue
            print(f"{workload.name:16} {row['pcm_seconds']:8.6f} {row['startup_seconds']:13.3f} "
                  f"{row['render_seconds']:12.3f} {row['realtime_factor']:18.8f}", flush=True)
        if failures:
            parser.exit(1, f"Failed workloads: {', '.join(failures)}\n")


if __name__ == "__main__":
    main()
