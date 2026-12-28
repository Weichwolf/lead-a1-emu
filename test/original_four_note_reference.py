# SPDX-License-Identifier: GPL-3.0-only
"""Check a complete four-note firmware capture against the retained scalar reference."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import struct


RATE = 48_000
FRAMES = 8_192
STAMPED_DAC_BYTES = FRAMES * 24
READY_TICK = 88_564_249
DAC_SHA256 = "5c926f100c046b2adde018f26138de6b65a374b160f467b904e3acf6e72ca896"
TRACE_EVENTS = 1_772_678
TRACE_SHA256 = "a96a210107f59f6e7626821610ae66b849521590f40c26e8be703077fdad4e94"
PITCHES = (60, 64, 67, 72)
MIDI = (176, 115, 8) + tuple(value for pitch in PITCHES for value in (144, pitch, 111)) + tuple(
    value for pitch in PITCHES for value in (128, pitch, 0)
)


def verify_trace(path, expected_events, expected_digest):
    """The digest covers the header, every ordered event and the final cutoff record."""
    header = b"A1TRACE1"
    event = struct.Struct("<QQIBBBB")
    size = len(header) + (expected_events + 1) * event.size
    with path.open("rb") as stream:
        if stream.read(len(header)) != header or stream.seek(0, 2) != size:
            raise ValueError("Invalid board trace header or size")
        stream.seek(-event.size, 2)
        footer = stream.read(event.size)
        if len(footer) != event.size or event.unpack(footer)[1:] != (expected_events, 0, 7, 0, 0, 0):
            raise ValueError("Missing board trace cutoff or wrong event count")
        stream.seek(0)
        fingerprint = hashlib.sha256()
        while block := stream.read(1024 * 1024):
            fingerprint.update(block)
    digest = fingerprint.hexdigest()
    if digest != expected_digest:
        raise ValueError(f"Ordered board effects differ from the reference ({digest})")
    return {"events": expected_events, "sha256": digest}


def host_telemetry(output, frames):
    result = {}
    counters = re.findall(r"^Host process render (.*)$", output, re.MULTILINE)
    if counters and counters != ["counters unavailable"]:
        match = re.fullmatch(r"cycles=(\d+) instructions=(\d+)(?: .*)?", counters[0])
        if len(counters) != 1 or not match or frames <= 0:
            raise ValueError("Invalid host counter report")
        cycles, instructions = map(int, match.groups())
        if not cycles or not instructions:
            raise ValueError("Expected positive host counters")
        result["host_work"] = {
            "cycles": cycles, "instructions": instructions,
            "cycles_per_frame": cycles / frames, "instructions_per_frame": instructions / frames,
            "frames_per_billion_cycles": frames * 1e9 / cycles,
            "frames_per_million_instructions": frames * 1e6 / instructions,
        }
    guest = re.findall(r"^Guest instructions render (.*)$", output, re.MULTILINE)
    if guest:
        fields = re.fullmatch(r"arm=(\d+) dsp0=(\d+) dsp1=(\d+) dma_grants=(\d+)", guest[0])
        if len(guest) != 1 or not fields or frames <= 0:
            raise ValueError("Invalid guest instruction report")
        arm, dsp0, dsp1, grants = map(int, fields.groups())
        owners = {"arm": arm, "dsp0": dsp0, "dsp1": dsp1}
        if not all(owners.values()):
            raise ValueError("Expected retired instructions from all processors")
        result["guest_instructions"] = owners
        result["instructions_per_audio_second"] = {
            key: value * RATE / frames for key, value in owners.items()
        }
        result["dma_grants"] = grants
        if host := result.get("host_work"):
            # Process counters include the caller, both workers and all VM overhead.
            result["process_instructions_per_guest"] = host["instructions"] / sum(owners.values())
            result["process_cycles_per_guest"] = host["cycles"] / sum(owners.values())
    callers = re.findall(r"^SHARC caller windows render (.*)$", output, re.MULTILINE)
    if callers:
        fields = re.fullmatch(r"total=(\d+) clocks=(\d+)", callers[0])
        if len(callers) != 1 or not fields:
            raise ValueError("Invalid SHARC caller report")
        result["sharc_caller"] = dict(zip(("windows", "clocks"), map(int, fields.groups())))
    owners = re.findall(r"^DSP ownership (.*)$", output, re.MULTILINE)
    if owners:
        keys = ("control", "deferred", "link_intervals")
        pattern = "(startup|render) " + " ".join(key + r"=(\d+)" for key in keys)
        report = {}
        for row in owners:
            fields = re.fullmatch(pattern, row)
            if not fields or fields[1] in report:
                raise ValueError("Invalid DSP ownership report")
            report[fields[1]] = dict(zip(keys, map(int, fields.groups()[1:])))
        if len(report) != 2:
            raise ValueError("Expected DSP ownership for startup and rendering")
        result["dsp_ownership"] = report
    waits = re.findall(r"^Host waits (.*)$", output, re.MULTILINE)
    if waits:
        keys = ("collection_count", "collection_ns", "peer_count", "peer_ns", "idle_ns")
        if len(waits) != 2:
            raise ValueError("Expected wait reports for both DSPs")
        result["host_waits"] = []
        for dsp, row in enumerate(waits):
            match = re.fullmatch(f"dsp={dsp} " + " ".join(key + r"=(\d+)" for key in keys), row)
            if not match:
                raise ValueError("Invalid host wait report")
            result["host_waits"].append(dict(zip(keys, map(int, match.groups()))))
    return result


def periodic_dispatches(output, *, require_zero=False):
    rows = re.findall(r"^Periodic dispatches (startup|render) sharc=(\d+) serial=(\d+) "
                      r"pru=(\d+) auxclk=(\d+)$", output, re.MULTILINE)
    if not rows and not require_zero:
        return {}
    categories = ("sharc", "serial", "pru", "auxclk")
    report = {phase: dict(zip(categories, map(int, counts))) for phase, *counts in rows}
    if len(rows) != 2 or report.keys() != {"startup", "render"}:
        raise ValueError("Expected one periodic dispatch report for startup and one for rendering")
    if require_zero:
        for phase, counts in report.items():
            if any(counts.values()):
                raise ValueError(f"Periodic board dispatches during {phase} ({counts})")
    return report


def native_objects_built(output, *, require_warm=False):
    rows = re.findall(r"^Native objects built (startup|render) armv5=(\d+) sharc=(\d+)$",
                      output, re.MULTILINE)
    if not rows and not require_warm:
        return {}
    report = {phase: {"armv5": int(arm), "sharc": int(sharc)} for phase, arm, sharc in rows}
    if len(rows) != 2 or report.keys() != {"startup", "render"}:
        raise ValueError("Expected one native object build report for startup and one for rendering")
    if require_warm and any(any(counts.values()) for counts in report.values()):
        raise ValueError("A warm run must reuse every ARM and SHARC object")
    return report


def verify(capture, log, *, require_zero_periodic_dispatches=False, require_warm=False):
    with capture.open("rb") as stream:
        data = stream.read(STAMPED_DAC_BYTES + 1)
    if len(data) != STAMPED_DAC_BYTES:
        raise ValueError(f"Expected a complete {FRAMES}-frame stamped DAC capture")
    digest = hashlib.sha256(data).hexdigest()
    if digest != DAC_SHA256:
        raise ValueError(f"Stamped DAC data differs from the scalar reference ({digest})")

    output = log.read_text()
    ready = re.findall(r"^OS 1\.36 foreground and MIDI listener ready at board cycle (\d+)\b",
                       output, re.MULTILINE)
    if ready != [str(READY_TICK)]:
        raise ValueError(f"Expected one readiness record at board tick {READY_TICK}")
    midi = tuple(map(int, re.findall(r"^UART1 read byte (\d+)$", output, re.MULTILINE)))
    if midi != MIDI:
        raise ValueError("Committed UART1 reads differ from the four-note schedule")

    timed = re.findall(r"^Captured (\d+) stamped DAC frames with (\d+) original UART1 reads in "
                       r"([0-9.e+-]+) s after readiness$", output, re.MULTILINE)
    if len(timed) != 1 or tuple(map(int, timed[0][:2])) != (FRAMES, len(MIDI)):
        raise ValueError("Expected one completed render with matching PCM and UART counts")
    elapsed = float(timed[0][2])
    if not math.isfinite(elapsed) or elapsed <= 0:
        raise ValueError("Expected a finite and positive post-readiness duration")

    pcm_seconds = FRAMES / RATE
    realtime_factor = pcm_seconds / elapsed
    if not math.isfinite(realtime_factor):
        raise ValueError("The reported duration gives an invalid render rate")
    result = {"sha256": digest, "ready_tick": READY_TICK, "pcm_frames": FRAMES,
              "uart1_reads": len(MIDI), "pcm_seconds": pcm_seconds,
              "render_seconds": elapsed, "realtime_factor": realtime_factor}
    result.update(host_telemetry(output, FRAMES))
    dispatches = re.findall(r"^SHARC reference serial dispatches startup=(\d+) render=(\d+)$",
                            output, re.MULTILINE)
    if len(dispatches) > 1:
        raise ValueError("Expected one SHARC reference-serial dispatch report")
    if dispatches:
        startup, render = map(int, dispatches[0])
        result["sharc_reference_serial_dispatches"] = {"startup": startup, "render": render}
    periodic = periodic_dispatches(output, require_zero=require_zero_periodic_dispatches)
    if periodic:
        result["periodic_dispatches"] = periodic
    if builds := native_objects_built(output, require_warm=require_warm):
        result["native_objects_built"] = builds
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dac", type=Path)
    parser.add_argument("log", type=Path)
    parser.add_argument("--trace", type=Path,
                        help="Verify the full ordered board trace from a diagnostic replay.")
    parser.add_argument("--require-warm", action="store_true",
                        help="Require zero new ARM or SHARC objects in both phases.")
    parser.add_argument("--min-realtime-factor", type=float,
                        help="Require this render rate. Measure with detailed tracing disabled.")
    parser.add_argument("--require-zero-sharc-reference-dispatches", action="store_true",
                        help="Require zero calls to the shared SHARC reference serial exchange.")
    parser.add_argument("--require-zero-periodic-dispatches", action="store_true",
                        help="Require zero periodic SHARC, serial, PRU and AUXCLK dispatches.")
    args = parser.parse_args()
    minimum = args.min_realtime_factor
    if minimum is not None and (not math.isfinite(minimum) or minimum <= 0):
        parser.error("The minimum real-time factor must be finite and positive")
    try:
        result = verify(args.dac, args.log, require_warm=args.require_warm,
                        require_zero_periodic_dispatches=args.require_zero_periodic_dispatches)
        if args.trace:
            result["board_trace"] = verify_trace(args.trace, TRACE_EVENTS, TRACE_SHA256)
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")
    print(json.dumps(result, sort_keys=True))
    if minimum is not None and result["realtime_factor"] < minimum:
        parser.exit(1, f"Rendering fell below {minimum:g}x real time\n")
    if args.require_zero_sharc_reference_dispatches:
        dispatches = result.get("sharc_reference_serial_dispatches")
        if dispatches is None:
            parser.exit(1, "Missing SHARC reference-serial dispatch report\n")
        if any(dispatches.values()):
            parser.exit(1, "The shared SHARC reference serial exchange was dispatched\n")


if __name__ == "__main__":
    main()
