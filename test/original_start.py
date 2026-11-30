#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Check the normal CLI against the independent original ARM0 entry trace."""

from pathlib import Path
import subprocess
import sys


def run(emulator, bundle):
    return subprocess.run(
        [emulator, str(bundle)], capture_output=True, text=True, timeout=60, check=False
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
    # The independent ARM926 trace supplies power-on RSTYPE, zero retained
    # startup markers and reset interrupt-controller state. PSC0 is absent.
    expected = (
        "Firmware run failed: OS 1.36 ARM MMIO read (4 bytes) at address 0x1c10128, "
        "PC 0xc018cce8, variant 4, after 2539569 instructions and "
        "14 completed MMIO accesses: unsupported device access"
    )
    for _ in range(2):
        result = run(emulator, bundle)
        if result.returncode != 1 or result.stderr.strip() != expected:
            raise ValueError(f"Unexpected original ARM stop: {result}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
