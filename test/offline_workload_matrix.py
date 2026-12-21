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
from statistics import median
import struct
import subprocess
import sys
import wave

from original_four_note_reference import (RATE, host_telemetry, native_objects_built,
                                          periodic_dispatches,
                                          verify as verify_four_note)


WORKLOADS = ("idle", "single", "four-note", "chords-pedal", "multi-four", "voice-pressure",
             "midi-stress", "multi-midi-stress")
MULTI_CHANNEL = ("multi-four", "multi-midi-stress")
SLOT_A_SETUP = (2048, 0xB0, 115, 8)
DAC_FRAME = struct.Struct("<Q4I")
DAC_PERIOD = 9500
DAC_SAMPLE_MASK = 0xFFFFFF00
BLOFELD_RATE = 44_100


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


def verify_capture(workload, dac, log, *, require_zero_sharc_reference_dispatches=False,
                   require_zero_periodic_dispatches=False):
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
    if require_zero_sharc_reference_dispatches and (start_dispatches or render_dispatches):
        raise ValueError(f"{workload.name}: SHARC reference serial dispatches during "
                         f"startup ({start_dispatches}) or rendering ({render_dispatches})")
    start_slots, render_slots = map(int, only_match(
        r"^Scheduled inter-SHARC TDM slots startup=(\d+) render=(\d+)$", output))
    result = {"dac_sha256": hashlib.sha256(data).hexdigest(), "ready_tick": ready,
              "first_dac_tick": first_tick, "nonzero_frames_by_pair": active,
              "uart1_bytes": len(actual_midi), "render_seconds": elapsed,
              "startup_seconds": startup, "realtime_factor": workload.frames / RATE / elapsed,
              "sharc_reference_serial_dispatches": {"startup": start_dispatches,
                                                    "render": render_dispatches},
              "scheduled_sharc_tdm_slots": {"startup": start_slots, "render": render_slots}}
    result.update(host_telemetry(output, workload.frames))
    periodic = periodic_dispatches(output, require_zero=require_zero_periodic_dispatches)
    if periodic:
        result["periodic_dispatches"] = periodic
    if builds := native_objects_built(output):
        result["native_objects_built"] = builds
    if workload.name == "four-note":
        verify_four_note(dac, log)
    return result


def verify_blofeld_capture(workload, wav, log):
    with wave.open(str(wav), "rb") as audio:
        frames = workload.frames * BLOFELD_RATE // RATE
        actual = (audio.getframerate(), audio.getnchannels(), audio.getsampwidth(),
                  audio.getnframes())
        if actual != (BLOFELD_RATE, 2, 3, frames):
            raise ValueError(f"{workload.name}: unexpected Blofeld WAV format or duration")
        samples = audio.readframes(frames)
    if len(samples) != frames * 6:
        raise ValueError(f"{workload.name}: incomplete Blofeld WAV")
    active = sum(any(samples[offset:offset + 6]) for offset in range(0, len(samples), 6))
    if bool(active) != bool(workload.events):
        raise ValueError(f"{workload.name}: unexpected Blofeld playback or silence")

    output = log.read_text()
    ready = int(only_match(r"^Ready: original MIDI identity and PCM; musical origin=(\d+) ticks\b",
                           output))
    reported, rate, prep, startup, elapsed, factor = only_match(
        r"^Rendered: (\d+) stereo frames, \S+s at (\d+)Hz; preparation=(\S+)s startup=(\S+)s "
        r"startup-execution=\S+s active=(\S+)s total=\S+s; frames/s=\S+ RTF=(\S+)x "
        r"total-RTF=\S+x; device-underruns=0;", output)
    if (int(reported), int(rate)) != (frames, BLOFELD_RATE):
        raise ValueError(f"{workload.name}: incorrect Blofeld completion record")
    prep, startup, elapsed, factor = map(float, (prep, startup, elapsed, factor))
    if not all(math.isfinite(value) and value > 0 for value in (prep, startup, elapsed, factor)):
        raise ValueError(f"{workload.name}: invalid Blofeld host timing")
    return {"wav_sha256": hashlib.sha256(wav.read_bytes()).hexdigest(), "ready_tick": ready,
            "pcm_frames": frames, "pcm_seconds": frames / BLOFELD_RATE,
            "nonzero_stereo_frames": active, "preparation_seconds": prep,
            "startup_seconds": startup, "render_seconds": elapsed, "realtime_factor": factor}


def run_logged(command, log):
    with log.open("x") as stream:
        subprocess.run(command, check=True, stdout=stream, stderr=subprocess.STDOUT)


def run_case(args, workload, case, directory):
    firmware = args.run[0]
    eeprom = args.multi_eeprom if workload.name in MULTI_CHANNEL else args.run[1]
    inputs = dict(case, firmware_sha256=hashlib.sha256(firmware.read_bytes()).hexdigest(),
                  eeprom_sha256=hashlib.sha256(eeprom.read_bytes()).hexdigest())
    reference = None
    if args.reference:
        reference = json.loads((args.reference / workload.name / "result.json").read_text())
        for field in ("firmware_sha256", "eeprom_sha256", "lead_schedule_sha256", "pcm_frames"):
            if inputs[field] != reference[field]:
                raise ValueError(f"{workload.name}: reference differs in {field}")
    dac, log = directory / "render.dac", directory / "render.log"
    run_logged([args.binary, "--workload", workload.name, firmware, eeprom, dac], log)
    result = verify_capture(
        workload, dac, log,
        require_zero_sharc_reference_dispatches=args.require_zero_sharc_reference_dispatches,
        require_zero_periodic_dispatches=args.require_zero_periodic_dispatches)
    result.update(inputs)
    if reference is not None:
        for field in ("dac_sha256", "ready_tick"):
            if result[field] != reference[field]:
                raise ValueError(f"{workload.name}: reference differs in {field}")
        result["matches_reference"] = True
    return result


def run_blofeld_case(args, workload, case, directory):
    binary, profile = args.blofeld
    if workload.name in MULTI_CHANNEL:
        profile = args.blofeld_multi_profile
    wav, log = directory / "render.wav", directory / "render.log"
    midi = args.output / f"{workload.name}.mid"
    run_logged([binary, "--profile", profile, "--midi", midi, "--wav", wav, "--tail", "0"], log)
    return dict(verify_blofeld_capture(workload, wav, log), midi_sha256=case["midi_sha256"],
                profile_sha256=hashlib.sha256(profile.read_bytes()).hexdigest())


def run_matrix(args, workloads, cases):
    engines = {}
    if args.run:
        engines["Lead A1"] = (run_case, args.output, "dac_sha256")
    if args.blofeld:
        engines["Blofeld"] = (run_blofeld_case, args.output / "blofeld", "wav_sha256")
    print("Workload          Engine   Verified   PCM (s)   Median startup (s)   "
          "Median render (s)   RTF median [min, max]",
          flush=True)
    failures = []
    summary = []
    for workload, case in zip(workloads, cases):
        for engine, (run, root, fingerprint) in engines.items():
            rows = []
            for attempt in range(1, args.repeat + 1):
                directory = root / workload.name
                if attempt > 1:
                    directory = root / "repeats" / str(attempt) / workload.name
                try:
                    directory.mkdir(parents=True)
                    result = run(args, workload, case, directory)
                    (directory / "result.json").write_text(json.dumps(result, indent=2) + "\n")
                    if rows and any(result[key] != rows[0][key]
                                    for key in (fingerprint, "ready_tick")):
                        raise ValueError("repeat differs in PCM or readiness")
                    rows.append(result)
                except (OSError, EOFError, ValueError, wave.Error, subprocess.CalledProcessError) as error:
                    label = f"{workload.name} ({engine}, run {attempt})"
                    failures.append(label)
                    print(f"{label}: {error}. See {directory}", file=sys.stderr, flush=True)
            if not rows:
                continue
            factors = [row["realtime_factor"] for row in rows]
            pcm_seconds = rows[0]["pcm_seconds"]
            startup = median(row["startup_seconds"] for row in rows)
            render = median(row["render_seconds"] for row in rows)
            middle, low, high = median(factors), min(factors), max(factors)
            summary.append({"workload": workload.name, "engine": engine, "verified": len(rows),
                            "requested": args.repeat, "pcm_seconds": pcm_seconds,
                            "median_startup_seconds": startup,
                            "median_render_seconds": render, "median_realtime_factor": middle,
                            "min_realtime_factor": low, "max_realtime_factor": high})
            if all("host_work" in row for row in rows):
                summary[-1]["median_host_work"] = {
                    key: median(row["host_work"][key] for row in rows)
                    for key in rows[0]["host_work"]}
            if all("host_waits" in row for row in rows):
                summary[-1]["median_host_waits"] = [
                    {key: median(row["host_waits"][dsp][key] for row in rows)
                     for key in rows[0]["host_waits"][dsp]} for dsp in range(2)]
                arm_ns = [sum(dsp["collection_ns"] for dsp in row["host_waits"]) for row in rows]
                summary[-1]["median_collection_fraction"] = median(
                    ns / (1e9 * row["render_seconds"]) for ns, row in zip(arm_ns, rows))
            builds = [row["native_objects_built"] for row in rows if "native_objects_built" in row]
            if builds:
                summary[-1]["native_objects_built_per_run"] = builds
            print(f"{workload.name:16} {engine:7} {len(rows):3}/{args.repeat:<3} "
                  f"{pcm_seconds:11.6f} {startup:20.3f} {render:19.3f} "
                  f"{middle:12.8f} [{low:.8f}, {high:.8f}]", flush=True)
            if "median_host_work" in summary[-1]:
                work = summary[-1]["median_host_work"]
                print(f"  Frames per million host instructions {work['frames_per_million_instructions']:.6f}"
                      f"   Frames per billion host cycles {work['frames_per_billion_cycles']:.3f}")
            if "median_host_waits" in summary[-1]:
                print(f"  ARM collection wait {summary[-1]['median_collection_fraction']:.2%}")
                for dsp, waits in enumerate(summary[-1]["median_host_waits"]):
                    print(f"  DSP{dsp}   ARM collection {waits['collection_ns'] / 1e6:.3f} ms"
                          f"   Peer wait {waits['peer_ns'] / 1e6:.3f} ms"
                          f"   Idle {waits['idle_ns'] / 1e6:.3f} ms")
    (args.output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return failures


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
    parser.add_argument("--require-zero-sharc-reference-dispatches", action="store_true",
                        help="Require the direct serial path throughout each Lead A1 replay")
    parser.add_argument("--require-zero-periodic-dispatches", action="store_true",
                        help="Require event-driven SHARC, serial, PRU and AUXCLK scheduling")
    parser.add_argument("--blofeld", type=Path, nargs=2, metavar=("BINARY", "PROFILE"),
                        help="Measure the same MIDI scores with the Blofeld offline renderer")
    parser.add_argument("--blofeld-multi-profile", type=Path,
                        help="Blofeld profile with four enabled parts on channels 1–4")
    parser.add_argument("--blofeld-cache-state", choices=("cold", "warm", "mixed"),
                        help="Starting state of the Blofeld native object cache")
    parser.add_argument("--repeat", type=int, default=1, help="Render each selected load N times")
    args = parser.parse_args()
    names = tuple(dict.fromkeys(args.workload or WORKLOADS))
    if args.run and not args.cache_state:
        parser.error("--run requires --cache-state")
    if args.run and any(name in MULTI_CHANNEL for name in names) and not args.multi_eeprom:
        parser.error("running four-slot workloads requires --multi-eeprom")
    if args.reference and not args.run:
        parser.error("--reference requires --run")
    if args.require_zero_sharc_reference_dispatches and not args.run:
        parser.error("--require-zero-sharc-reference-dispatches requires --run")
    if args.require_zero_periodic_dispatches and not args.run:
        parser.error("--require-zero-periodic-dispatches requires --run")
    if args.blofeld and not args.blofeld_cache_state:
        parser.error("--blofeld requires --blofeld-cache-state")
    if args.blofeld and any(name in MULTI_CHANNEL for name in names) and not args.blofeld_multi_profile:
        parser.error("running Blofeld multi-part workloads requires --blofeld-multi-profile")
    if args.repeat < 1:
        parser.error("--repeat must be positive")
    args.binary = args.binary.resolve(strict=True)
    if args.blofeld:
        args.blofeld[0] = args.blofeld[0].resolve(strict=True)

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
        manifest.update(
            platform=platform.platform(), cache_state_at_start=args.cache_state,
            require_zero_sharc_reference_dispatches=args.require_zero_sharc_reference_dispatches,
            require_zero_periodic_dispatches=args.require_zero_periodic_dispatches,
            binary_sha256=hashlib.sha256(args.binary.read_bytes()).hexdigest())
    if args.blofeld:
        manifest.update(platform=platform.platform(), blofeld_pcm_hz=BLOFELD_RATE,
                        blofeld_cache_state_at_start=args.blofeld_cache_state,
                        blofeld_binary_sha256=hashlib.sha256(args.blofeld[0].read_bytes()).hexdigest())
    (args.output / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    if args.run or args.blofeld:
        failures = run_matrix(args, workloads, cases)
        if failures:
            parser.exit(1, f"Failed workloads: {', '.join(failures)}\n")


if __name__ == "__main__":
    main()
