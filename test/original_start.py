#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Check the normal CLI at the current original-firmware startup boundary."""

from pathlib import Path
from resource import RUSAGE_CHILDREN, getrusage
import subprocess
import sys
from time import monotonic


def peak_rss_kib(pid):
    try:
        status = Path(f"/proc/{pid}/status").read_text()
    except (FileNotFoundError, ProcessLookupError):
        return 0
    for line in status.splitlines():
        if line.startswith("VmHWM:"):
            return int(line.split()[1])
    return 0


def check_rss(peak_kib, limit_mib):
    if peak_kib > limit_mib * 1024:
        raise ValueError(f"ARM0 peak RSS {peak_kib / 1024:.1f} MiB exceeds {limit_mib} MiB")


def run(emulator, bundle, limit_mib):
    command = [emulator, str(bundle)]
    timeout = 1200
    deadline = monotonic() + timeout
    with subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True) as child:
        try:
            while (remaining := deadline - monotonic()) > 0:
                try:
                    stdout, stderr = child.communicate(timeout=min(remaining, 0.25))
                except subprocess.TimeoutExpired:
                    check_rss(peak_rss_kib(child.pid), limit_mib)
                    continue
                # Linux retains the maximum RSS of reaped children, including
                # any peak between the last sample and the process exit.
                check_rss(getrusage(RUSAGE_CHILDREN).ru_maxrss, limit_mib)
                return subprocess.CompletedProcess(command, child.returncode, stdout, stderr)
            raise subprocess.TimeoutExpired(command, timeout)
        finally:
            if child.poll() is None:
                child.kill()


def main(emulator, limit_mib):
    root = Path(__file__).resolve().parent.parent
    invalid = run(emulator, root / "reference/sections.json", limit_mib)
    if invalid.returncode != 1 or "Expected the SHA-256 pinned" not in invalid.stderr:
        raise ValueError(f"Incorrect rejection of a non-OS input: {invalid}")

    bundle = root / "doc/local/reference/firmware.bin"
    if not bundle.is_file():
        print("SKIP: original reference absent")
        return 77
    # Exercise FIFO priming, McASP1 DMA setup and serializer reset before TDM.
    expected = (
        "Firmware run failed: OS 1.36 ARM MMIO write (4 bytes) at address 0x1d04060, "
        "PC 0xc018fcc8, variant 1073, after 19843617 instructions, 30442312 base cycles "
        "and 4973185 completed MMIO accesses: Unsupported McASP state machine or frame sync reset release\n"
        "SHARC transport 0 PC 0x1c3dfc after 6547508 instructions, FLAG0=0 FLAG1=0\n"
        "SHARC transport 1 PC 0x1c3dd5 after 10627458 instructions, FLAG0=0 FLAG1=0\n"
        "PRU1 running at word PC 0xd"
    )
    for _ in range(2):
        result = run(emulator, bundle, limit_mib)
        if result.returncode != 1 or result.stderr.strip() != expected:
            raise ValueError(f"Unexpected original firmware stop: {result}")
    peak_mib = getrusage(RUSAGE_CHILDREN).ru_maxrss / 1024
    print(f"ARM0 peak RSS {peak_mib:.1f} MiB across both launches (limit {limit_mib} MiB)")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1], int(sys.argv[2])))
