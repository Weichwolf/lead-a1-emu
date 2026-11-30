#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Check the normal CLI at the current original-firmware startup boundary."""

from pathlib import Path
import subprocess
import sys


def run(emulator, bundle):
    return subprocess.run(
        [emulator, str(bundle)], capture_output=True, text=True, timeout=720, check=False
    )


def main(emulator):
    root = Path(__file__).resolve().parent.parent
    invalid = run(emulator, root / "reference/sections.json")
    if invalid.returncode != 1 or "Expected the SHA-256 pinned" not in invalid.stderr:
        raise ValueError(f"Incorrect rejection of a non-OS input: {invalid}")

    bundle = root / "doc/local/reference/firmware.bin"
    if not bundle.is_file():
        print("SKIP: original reference absent")
        return 77
    # Both DSPs enter the foreground before the following ARM GPIO setup returns.
    expected = (
        "Firmware run failed: OS 1.36 ARM execution stopped at address 0xc0005448, "
        "PC 0xc0005448, variant 1070, after 18431786 instructions, 28884746 base cycles "
        "and 4971964 completed MMIO accesses: undeclared instruction target\n"
        "SHARC transport 0 PC 0x1c47d7 after 5376720 instructions, FLAG0=0 FLAG1=0\n"
        "SHARC transport 1 PC 0x1c47d7 after 9470016 instructions, FLAG0=0 FLAG1=0"
    )
    for _ in range(2):
        result = run(emulator, bundle)
        if result.returncode != 1 or result.stderr.strip() != expected:
            raise ValueError(f"Unexpected original firmware stop: {result}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
