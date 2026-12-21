# SPDX-License-Identifier: GPL-3.0-only
"""Run the pinned original OS twice on an isolated 48 kHz JACK graph."""

from argparse import ArgumentParser
from contextlib import ExitStack
from hashlib import file_digest
import math
import os
from pathlib import Path
import re
from struct import Struct
import subprocess
import time
import wave


DAC = Struct("<Q4I")
PCM = Struct("<4f")
JACK = Struct("<Q4f")
SAMPLE_RATE = 48_000
DAC_TICKS = 9_500
BASELINE = 2_048
SLOT_SETTLE = 128
AFTER_NOTE_OFF = 2_048
NOTE_FLOOR = 0.0003
MIDI = (0xb0, 115, 8, 0x90, 64, 111, 0x80, 64, 0)
UART_READ = re.compile(r"^UART1 read byte (\d+)\n", re.MULTILINE)
READY = re.compile(r"^OS 1\.36 foreground and MIDI listener ready at board cycle (\d+)\n"
                   r"(SHARC transport 0 PC 0x[0-9a-f]+ after [1-9]\d* instructions, FLAG0=1 FLAG1=1)\n"
                   r"(SHARC transport 1 PC 0x[0-9a-f]+ after [1-9]\d* instructions, FLAG0=1 FLAG1=1)$",
                   re.MULTILINE)


def wait_for(action, watched, timeout, description):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        for label, process in watched:
            if (status := process.poll()) is not None:
                raise RuntimeError(f"{label} exited with status {status} while waiting for {description}")
        if result := action():
            return result
        time.sleep(0.25)
    raise RuntimeError(f"Timed out waiting for {description}")


def stop(process):
    if process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)


def start(stack, command, log_path, **options):
    log = stack.enter_context(log_path.open("x"))
    process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, **options)
    stack.callback(stop, process)
    if process.stdin is not None:
        stack.callback(process.stdin.close)
    return process


def record_process(process, executable, path):
    proc = Path(f"/proc/{process.pid}")
    expected = executable.resolve(strict=True)

    def launched():
        try:
            if (proc / "exe").resolve(strict=True) == expected:
                return int((proc / "stat").read_text().rpartition(") ")[2].split()[19])
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            return None
        return None

    start_ticks = wait_for(launched, [("original VM", process)], 5, "the selected VM executable")
    with path.open("x") as output:
        print(f"pid\t{process.pid}\nstart_ticks\t{start_ticks}\nexecutable\t{expected}",
              file=output)
    return process.pid, start_ticks


def graph_ready(env):
    try:
        reply = subprocess.run(["jack_lsp"], env=env, timeout=2,
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
        return reply.returncode == 0
    except subprocess.TimeoutExpired:
        return False


def stage_ready(log):
    match = READY.search(log.read_text())
    return match.groups() if match else None


def wait_frames(path, count, watched):
    def available():
        return path.is_file() and path.stat().st_size // DAC.size >= count

    wait_for(available, watched, 1_200, f"{count} clocked DAC frames")


def peer_event(peer_log, prefix):
    for record in reversed(peer_log.read_text().splitlines(keepends=True)):
        if not record.endswith("\n"):
            continue
        line = record[:-1]
        if line == prefix:
            return True
        if line.startswith(prefix + " "):
            return int(line.removeprefix(prefix + " "))
    return None


def peer_command(peer, command):
    peer.stdin.write(command + "\n")
    peer.stdin.flush()


def wait_midi(log, count, watched):
    expected = MIDI[:count]

    def complete():
        actual = tuple(map(int, UART_READ.findall(log.read_text())))
        if actual != expected[:len(actual)]:
            raise ValueError(f"Guest UART1 reads differ from the sent MIDI bytes: {actual}")
        return actual == expected

    wait_for(complete, watched, 600, f"the guest to read {count} MIDI bytes")


def signed_sample(word):
    data = word & 0xffffff00
    if data >= 0x80000000:
        data -= 0x100000000
    return data / 0x80000000


def dac_window(path, count):
    with path.open("rb") as source:
        data = source.read(count * DAC.size)
    if len(data) != count * DAC.size:
        raise ValueError("Incomplete DAC frame window")
    frames = [(edge, tuple(signed_sample(word) for word in words))
              for edge, *words in DAC.iter_unpack(data)]
    if any(right[0] - left[0] != DAC_TICKS for left, right in zip(frames, frames[1:])):
        raise ValueError("DAC edges differ from the 48 kHz board cadence")
    return frames


def verify_pcm(frames, capture, note_on, note_off):
    if any(any(samples) for _, samples in frames[:BASELINE]):
        raise ValueError("The pre-MIDI DAC baseline has a signal")
    signal = [(clock, PCM.pack(*samples)) for clock, samples in frames if any(samples)]
    jack = list(JACK.iter_unpack(capture.read_bytes()))
    if any(a[0] >= b[0] for a, b in zip(jack, jack[1:])):
        raise ValueError("JACK capture timestamps did not advance")
    if not jack or any(not any(samples) or not all(map(math.isfinite, samples))
                       for _, *samples in jack):
        raise ValueError("JACK capture has absent or invalid audio")
    matched = jack[:len(signal)]
    if [PCM.pack(*samples) for _, *samples in matched] != [samples for _, samples in signal]:
        raise ValueError("The JACK signal differs from the ordered DAC frame window")
    if not matched or not note_on <= matched[0][0] < note_off <= matched[-1][0]:
        raise ValueError("JACK PCM did not span the expected Note-on and Note-off interval")
    held = [samples for clock, *samples in matched if clock < note_off]
    if sum(max(map(abs, samples)) >= NOTE_FLOOR for samples in held) < 256:
        raise ValueError("The JACK graph did not receive the held MIDI note")
    if any(samples[2] or samples[3] for _, *samples in matched):
        raise ValueError("Expected stereo PCM on outputs 1/2 through the Note-off window")
    print(f"{capture.parent.name}: {len(signal)} nonzero stereo DAC frames match JACK exactly")
    delay = (matched[0][0] - note_on) / SAMPLE_RATE
    guest = (signal[-1][0] - signal[0][0]) / (DAC_TICKS * SAMPLE_RATE)
    host = (matched[-1][0] - matched[0][0]) / SAMPLE_RATE
    print(f"{capture.parent.name}: JACK Note-on to first signal {delay:.3f} s, "
          f"active frame span {guest:.6f} s guest and {host:.3f} s JACK")


def write_stereo_wave(path, frames):
    scale = 1 << 23
    samples = b"".join(int(sample * scale).to_bytes(3, "little", signed=True)
                       for _, frame in frames for sample in frame[:2])
    with path.open("xb") as output, wave.open(output, "wb") as waveform:
        waveform.setnchannels(2)
        waveform.setsampwidth(3)
        waveform.setframerate(SAMPLE_RATE)
        waveform.writeframes(samples)


def exercise(stage, peer, watched):
    guest = stage / "dac.bin"
    vm_log = stage / "firmware.log"
    peer_log = stage / "peer.log"
    wait_for(lambda: peer_event(peer_log, "ready"), watched, 10, "JACK peer connections")
    wait_frames(guest, BASELINE, watched)
    peer_command(peer, "slot-a")
    wait_for(lambda: peer_event(peer_log, "slot-a"), watched, 10, "JACK slot control")
    wait_midi(vm_log, 3, watched)
    wait_frames(guest, guest.stat().st_size // DAC.size + SLOT_SETTLE, watched)
    peer_command(peer, "note-on")
    on = wait_for(lambda: peer_event(peer_log, "note-on"), watched, 10, "JACK Note-on")
    wait_midi(vm_log, 6, watched)
    wait_for(lambda: peer_event(peer_log, "held"), watched, 1_220, "held-note audio")
    peer_command(peer, "note-off")
    off = wait_for(lambda: peer_event(peer_log, "note-off"), watched, 10, "JACK Note-off")
    wait_midi(vm_log, len(MIDI), watched)
    cutoff = guest.stat().st_size // DAC.size + AFTER_NOTE_OFF
    wait_frames(guest, cutoff, watched)
    frames = dac_window(guest, cutoff)
    peer_command(peer, f"finish {sum(bool(any(samples)) for _, samples in frames)}")
    if peer.wait(timeout=25) != 0:
        raise RuntimeError(f"JACK peer did not complete the capture, see {peer_log}")
    for label, process in watched:
        if process is not peer and process.poll() is not None:
            raise RuntimeError(f"{label} stopped before the capture completed")
    verify_pcm(frames, stage / "jack.bin", on, off)
    write_stereo_wave(stage / "note.wav", frames)


def run_stage(stage, options, name):
    stage.mkdir()
    env = {**os.environ, "JACK_DEFAULT_SERVER": name, "JACK_NO_START_SERVER": "1"}
    if graph_ready(env):
        raise RuntimeError(f"The dedicated JACK test name {name} is already in use")
    log = stage / "firmware.log"
    with ExitStack() as stack:
        server = start(stack, ["jackd", "-r", "-n", name, "-d", "dummy", "-r", "48000", "-p", "512"],
                       stage / "jackd.log")
        watched = [("isolated JACK server", server)]
        wait_for(lambda: graph_ready(env), watched, 10, "the isolated JACK graph")
        run = start(stack, [options.emulator, "--jack", "48000", options.firmware,
                            "--eeprom", options.eeprom, "--capture-dac", stage / "dac.bin"],
                    log, env=env)
        identity = record_process(run, options.emulator, stage / "process-identity.tsv")
        watched.append(("original VM", run))
        ready = wait_for(lambda: stage_ready(log), watched, 7_200, "original OS and both SHARCs")
        peer = start(stack, [options.peer, stage / "jack.bin"], stage / "peer.log", env=env,
                     stdin=subprocess.PIPE, text=True)
        watched.append(("JACK peer", peer))
        exercise(stage, peer, watched)
        status = Path(f"/proc/{run.pid}/status").read_text()
        if peak := re.search(r"^VmHWM:\s+(\d+) kB$", status, re.MULTILINE):
            print(f"{stage.name}: peak VM RSS {int(peak[1]) / 1024:.1f} MiB", flush=True)
        return identity, ready


def checksums(options):
    inputs = {}
    for label in ("firmware", "eeprom", "emulator", "peer"):
        path = getattr(options, label)
        with path.open("rb") as source:
            inputs[label] = file_digest(source, "sha256").hexdigest()
    return inputs


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("firmware", type=Path)
    parser.add_argument("eeprom", type=Path)
    parser.add_argument("--emulator", type=Path, required=True)
    parser.add_argument("--peer", type=Path, required=True)
    parser.add_argument("--server-name", help="Reuse a dedicated test name after its JACK server stops")
    args = parser.parse_args()
    args.output.mkdir()
    server_name = args.server_name or f"lead-a1-test-{os.getpid()}-{time.monotonic_ns()}"
    pinned = checksums(args)
    with (args.output / "input-sha256.tsv").open("x") as output:
        for label, checksum in pinned.items():
            print(f"{label}\t{checksum}\t{getattr(args, label)}", file=output)
    first, initial = run_stage(args.output / "first", args, server_name)
    if checksums(args) != pinned:
        raise ValueError("The regression inputs changed before the VM restart")
    fresh, repeated = run_stage(args.output / "restart", args, server_name)
    if checksums(args) != pinned:
        raise ValueError("The regression inputs changed during the fresh VM run")
    if first[1] >= fresh[1] or initial != repeated:
        raise ValueError("The fresh VM did not reproduce the original two-DSP readiness")
    print(f"Original readiness repeated in a fresh VM process at board cycle {repeated[0]}")
