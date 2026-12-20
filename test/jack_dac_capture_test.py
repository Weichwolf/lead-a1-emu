# SPDX-License-Identifier: GPL-3.0-only
"""Exercise the DAC writer with fresh paths for each test process."""

from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory


if __name__ == "__main__":
    with TemporaryDirectory() as directory:
        output = Path(directory)
        paths = [output / name for name in ("frames.bin", "overflow.bin", "replay.bin")]
        subprocess.run([sys.argv[1], *paths], check=True)
