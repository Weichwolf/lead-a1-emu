#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Check the normal CLI against the independent original ARM0 entry trace."""

from pathlib import Path
import subprocess
import sys


def run(emulator, bundle):
    return subprocess.run(
        [emulator, str(bundle)], capture_output=True, text=True, timeout=360, check=False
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
    # Transport 1 asserts FLAG1. The original ARM exits its GPIO polling loop.
    expected = (
        "Firmware run failed: OS 1.36 ARM execution stopped at address 0xc0134954, "
        "PC 0xc0134954, variant 1062, after 3353547 instructions, 4593831 base cycles "
        "and 79176 completed MMIO accesses: undeclared instruction target"
    )
    for _ in range(2):
        result = run(emulator, bundle)
        if result.returncode != 1 or result.stderr.strip() != expected:
            raise ValueError(f"Unexpected original firmware stop: {result}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
