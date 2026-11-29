#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-only
"""Check native decoding against independent pinned section SHA-256 identities."""

import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parent.parent

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("emulator", help="native image decoder")
    args = parser.parse_args()
    reference = ROOT / "doc/local/reference/firmware.bin"
    if not reference.exists():
        print("SKIP: original reference absent")
        return 77
    specs = json.loads((ROOT / "reference/sections.json").read_text())
    if hashlib.sha256(reference.read_bytes()).hexdigest() != specs["bundle_sha256"]:
        raise ValueError("Unexpected original bundle hash")
    with tempfile.TemporaryDirectory(dir=ROOT / "doc/local") as directory:
        subprocess.run([args.emulator, "--extract", str(reference), directory], check=True)
        for part in specs["parts"]:
            for section in part["sections"]:
                name = f"{part['index']}-{section['tag']}.bin"
                data = (Path(directory) / name).read_bytes()
                if (len(data) != section["decoded_bytes"]
                        or hashlib.sha256(data).hexdigest() != section["decoded_sha256"]):
                    raise ValueError(f"Decoded section identity mismatch: {name}")
        sharc = json.loads((ROOT / "reference/sharc.json").read_text())["original_kernel"]
        if sharc["bundle_sha256"] != specs["bundle_sha256"]:
            raise ValueError("SHARC kernel reference bundle mismatch")
        for placement in sharc["placements"]:
            data = (Path(directory) / f"{placement['part']}-CODE.bin").read_bytes()
            offset = int(placement["code_offset"], 16)
            kernel = data[offset:offset + sharc["bytes"]]
            if (len(kernel) != sharc["bytes"]
                    or hashlib.sha256(kernel).hexdigest() != sharc["sha256"]):
                raise ValueError("Original SHARC kernel identity mismatch")
    print("All six native decoded sections match independent pinned hashes")
    return 0


if __name__ == "__main__":
    sys.exit(main())
