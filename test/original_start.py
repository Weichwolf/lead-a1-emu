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
    # The ARM926 trace checks USB setup and the original SPI upload. The next
    # ARM GPIO read observes an acknowledgement from the receiving DSP.
    expected = (
        "Firmware run failed: OS 1.36 ARM MMIO read (2 bytes) at address 0x1e2604a, "
        "PC 0xc0134948, variant 1062, after 3216408 instructions, 4364648 base cycles and "
        "33651 completed MMIO accesses: Unknown GPIO synchronized input pins"
    )
    for _ in range(2):
        result = run(emulator, bundle)
        if result.returncode != 1 or result.stderr.strip() != expected:
            raise ValueError(f"Unexpected original ARM stop: {result}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
