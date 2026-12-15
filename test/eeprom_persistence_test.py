# SPDX-License-Identifier: GPL-3.0-only
"""Check the EEPROM working copy independently of the VM's storage code."""

from pathlib import Path
from select import select
import signal
import subprocess
import sys
from tempfile import TemporaryDirectory


def verify_image(path, expected):
    wanted = {path, path.with_suffix(".bin.lock")}
    if path.read_bytes() != expected or set(path.parent.iterdir()) != wanted:
        raise ValueError("EEPROM publication changed bytes outside the page or left scratch files")


def interrupted_writer(exe, path):
    with subprocess.Popen([exe, "--eeprom-hold-test", path], stdin=subprocess.PIPE,
                          stdout=subprocess.PIPE, text=True) as writer:
        try:
            readable, _, _ = select([writer.stdout], [], [], 10)
            if not readable or writer.stdout.readline().strip() != "EEPROM page published":
                raise RuntimeError("EEPROM writer did not publish a page")
            refused = subprocess.run(
                [exe, "--eeprom-reopen-test", path], check=False, capture_output=True, text=True, timeout=10
            )
            if refused.returncode == 0 or "already open" not in refused.stderr:
                raise ValueError("A second process obtained the live EEPROM lock")
        finally:
            writer.kill()
        if writer.wait(timeout=10) != -signal.SIGKILL:
            raise RuntimeError("EEPROM writer did not exit from SIGKILL")


with TemporaryDirectory() as temporary:
    path = Path(temporary) / "eeprom.bin"
    initial = bytes([0x71]) * (256 * 1024)
    expected = bytearray(initial)
    expected[:2] = bytes([0x21, 0x3c])
    expected[0xff] = 0xa7
    exe = sys.argv[1]
    path.write_bytes(initial)
    subprocess.run([exe, "--eeprom-state-test", path], check=True)
    subprocess.run([exe, "--eeprom-reopen-test", path], check=True)
    verify_image(path, expected)
    path.write_bytes(initial)
    interrupted_writer(exe, path)
    subprocess.run([exe, "--eeprom-reopen-test", path], check=True)
    verify_image(path, expected)
