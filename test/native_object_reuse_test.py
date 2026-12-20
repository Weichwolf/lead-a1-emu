# SPDX-License-Identifier: GPL-3.0-only
"""Verify native execution with cold, reused and repaired objects."""
from hashlib import file_digest, sha256
from os import environ, utime
from pathlib import Path
from subprocess import run
from sys import argv
from tempfile import TemporaryDirectory


def execute(command, env):
    result = run(command, env=env, check=True, text=True, capture_output=True)
    return result.stdout


def record(directory):
    result = {}
    for path in directory.glob("*/*.object"):
        with path.open("rb") as stream:
            digest = file_digest(stream, "sha256").hexdigest()
        result[path] = (digest, path.stat().st_mtime_ns)
    return result


def verify(command, expected_records, temporary):
    env = dict(environ, LEAD_A1_NATIVE_CACHE=str(temporary))
    cold = execute(command, env)
    directory = temporary / "lead-a1-native-v2"
    initial = record(directory)
    counts = tuple(sum(path.parent.name == core for path in initial) for core in ("armv5", "sharc"))
    if counts != expected_records or sum(counts) != len(initial):
        raise AssertionError(f"Expected ARM and SHARC units {expected_records}, found {counts}")
    for path, (_, written) in initial.items():
        # Mark cold writes so a warm rewrite is observable on coarse timestamp file systems.
        utime(path, ns=(written, written - 1_000_000_000))
    baseline = record(directory)
    if execute(command, env) != cold or record(directory) != baseline:
        raise AssertionError("Warm execution changed the result or rewrote cached objects")

    for broken in baseline:
        repair(command, env, directory, broken, cold)

    print(f"Cold, warm and repaired execution agreed across {len(initial)} native units")


def repair(command, env, directory, broken, expected):
    baseline = record(directory)
    data = bytearray(broken.read_bytes())
    data[-1] ^= 1
    broken.write_bytes(data)
    if execute(command, env) != expected:
        raise AssertionError("Repairing a cache record changed native execution")
    repaired = record(directory)
    if repaired[broken][0] != baseline[broken][0]:
        raise AssertionError("The corrupted record was not restored")
    if {p: v for p, v in repaired.items() if p != broken} != {
        p: v for p, v in baseline.items() if p != broken
    }:
        raise AssertionError("Repair changed an unrelated cache record")
    other = next(path for path in baseline if path != broken)
    digest_size = sha256().digest_size
    other_object = other.read_bytes()[2 * digest_size:]
    broken.write_bytes(bytes.fromhex(broken.stem) + sha256(other_object).digest() + other_object)
    if execute(command, env) != expected or record(directory)[broken][0] != baseline[broken][0]:
        raise AssertionError("The object with a different native export was not replaced")
if __name__ == "__main__":
    with TemporaryDirectory(prefix="lead-a1-native-execution-") as directory:
        verify([Path(argv[3]).resolve(), *argv[4:]], (int(argv[1]), int(argv[2])), Path(directory))
