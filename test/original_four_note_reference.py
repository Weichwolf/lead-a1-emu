# SPDX-License-Identifier: GPL-3.0-only
"""Check a complete four-note firmware capture against the retained scalar reference."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import re


RATE = 48_000
FRAMES = 8_192
STAMPED_DAC_BYTES = FRAMES * 24
READY_TICK = 88_564_249
DAC_SHA256 = "5c926f100c046b2adde018f26138de6b65a374b160f467b904e3acf6e72ca896"
PITCHES = (60, 64, 67, 72)
MIDI = (176, 115, 8) + tuple(value for pitch in PITCHES for value in (144, pitch, 111)) + tuple(
    value for pitch in PITCHES for value in (128, pitch, 0)
)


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


def native_objects_built(output):
    rows = re.findall(r"^Native objects built (startup|render) armv5=(\d+) sharc=(\d+)$",
                      output, re.MULTILINE)
    if not rows:
        return {}
    report = {phase: {"armv5": int(arm), "sharc": int(sharc)} for phase, arm, sharc in rows}
    if len(rows) != 2 or report.keys() != {"startup", "render"}:
        raise ValueError("Expected one native object build report for startup and one for rendering")
    return report


def verify(capture, log, *, require_zero_periodic_dispatches=False):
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
    if builds := native_objects_built(output):
        result["native_objects_built"] = builds
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dac", type=Path)
    parser.add_argument("log", type=Path)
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
        result = verify(args.dac, args.log,
                        require_zero_periodic_dispatches=args.require_zero_periodic_dispatches)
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
