# SPDX-License-Identifier: GPL-3.0-only
"""Verify native execution with cold, reused and repaired ARM objects."""
from hashlib import file_digest, sha256
from os import environ, utime
from pathlib import Path
from subprocess import run
from sys import argv
from tempfile import TemporaryDirectory


def execute(binary, env):
    result = run([binary], env=env, check=True, text=True, capture_output=True)
    if "ARM pair-transfer profiles passed" not in result.stdout:
        raise AssertionError(result.stdout)
    return result.stdout


def record(directory):
    result = {}
    for path in directory.glob("*.object"):
        with path.open("rb") as stream:
            digest = file_digest(stream, "sha256").hexdigest()
        result[path] = (digest, path.stat().st_mtime_ns)
    return result


def verify(binary, temporary):
    env = dict(environ, LEAD_A1_NATIVE_CACHE=str(temporary))
    cold = execute(binary, env)
    directory = temporary / "lead-a1-native-v2"
    initial = record(directory)
    if len(initial) != 2:
        raise AssertionError("The two ARM pair-transfer profiles did not publish separate native units")
    for path, (_, written) in initial.items():
        # Mark cold writes so a warm rewrite is observable on coarse timestamp file systems.
        utime(path, ns=(written, written - 1_000_000_000))
    baseline = record(directory)
    if execute(binary, env) != cold or record(directory) != baseline:
        raise AssertionError("Warm execution changed the result or rewrote cached objects")

    broken = min(baseline)
    data = bytearray(broken.read_bytes())
    data[-1] ^= 1
    broken.write_bytes(data)
    if execute(binary, env) != cold:
        raise AssertionError("Repairing a cache record changed native execution")
    repaired = record(directory)
    if repaired[broken][0] != baseline[broken][0]:
        raise AssertionError("The corrupted record was not restored")
    if {p: v for p, v in repaired.items() if p != broken} != {
        p: v for p, v in baseline.items() if p != broken
    }:
        raise AssertionError("Repair changed an unrelated cache record")
    other = next(path for path in initial if path != broken)
    digest_size = sha256().digest_size
    other_object = other.read_bytes()[2 * digest_size:]
    broken.write_bytes(bytes.fromhex(broken.stem) + sha256(other_object).digest() + other_object)
    if execute(binary, env) != cold or record(directory)[broken][0] != baseline[broken][0]:
        raise AssertionError("The object with a different native export was not replaced")
    print(f"Cold, warm and repaired ARM execution agreed across {len(initial)} native units")


if __name__ == "__main__":
    with TemporaryDirectory(prefix="lead-a1-native-execution-") as directory:
        verify(Path(argv[1]).resolve(), Path(directory))
