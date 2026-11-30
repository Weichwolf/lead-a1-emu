#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Check the normal CLI at the current original-firmware startup boundary."""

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
    # The timer callback returns to the interrupted SPI receive poll.
    expected = (
        "Firmware run failed: OS 1.36 ARM execution stopped at address 0xc0175ae4, "
        "PC 0xc0175ae4, variant 1067, after 4511519 instructions, 6458528 base cycles "
        "and 454807 completed MMIO accesses: undeclared instruction target"
    )
    for _ in range(2):
        result = run(emulator, bundle)
        if result.returncode != 1 or result.stderr.strip() != expected:
            raise ValueError(f"Unexpected original firmware stop: {result}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
