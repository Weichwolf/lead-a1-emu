Nord Lead A1 firmware VM

The first firmware behavior reference is the Nord Lead A1R. The VM targets
unmodified OS 1.36 from its ARM0 entry with a reproducible VM-supplied handoff.
The target is MIDI and audio driven by original code through the VM's processor
and device models. The separate GTK4 viewer presents observed parameters for
slots A-D.
See doc/objective.txt for acceptance and doc/coverage.txt for current evidence.
See doc/architecture.md for processor ownership, communication and preparation.
See doc/a1r-hardware.txt for the entry contract and physical reference findings.

The application links armv5::core from Weichwolf/armv5 and sharc::core from
Weichwolf/sharc. The integration check executes owned test programs on one ARMv5
instance and both SHARC instances. Lead A1 memory, peripherals and scheduling
live under src/vi. The CLI lives under src/app. The host audio and MIDI
transport lives under src/host.

With the pinned firmware and a local EEPROM image, the headless Linux JACK
runtime starts original OS 1.36 at ARM0 and runs both SHARCs. The original
UART1 MIDI listener drives firmware synthesis. The verified Linux launches
reach readiness and deliver firmware-generated audio over JACK across a
restart. See doc/coverage.txt for the tested MIDI sequence, clock behavior
and open performance requirements.

Build and checks (regular user)

Requires Git, LLVM 19 development libraries and tools (clang++, clang-tidy,
clang-format, llvm-nm, llvm-readelf and sanitizer runtimes), CMake >= 3.25,
Ninja and Python >= 3.11. Linux builds also require pkg-config and the JACK
development library. The GTK viewer needs python3-gi and gir1.2-gtk-4.0.
Its smoke test uses xvfb and dbus-run-session.

Prepare local Git checkouts of both repositories at the exact revisions in
cmake/native-cores.json. CMake defaults to ../armv5 and ../sharc. The options
below allow separate checkouts. If CMake cannot find LLVM 19, set LLVM_DIR to
the directory containing its LLVMConfig.cmake.

  python3 tools/dependencies.py --fetch
  cmake --preset strict -DLEAD_A1_ARMV5_ROOT=/path/to/armv5 \
    -DLEAD_A1_SHARC_ROOT=/path/to/sharc
  cmake --build --preset strict --target quality
  build/strict/lead-a1-emu --check-cores
  xvfb-run -a dbus-run-session -- /usr/bin/python3 test/gui_smoke.py

Configure, build and tests run offline after dependency preparation. The release
preset keeps diagnostics, analysis and hardening. The thread preset is available
for separate TSan checks when concurrent code is integrated. See
doc/development.txt for repository ownership and the regression plan.

On macOS ARM64, select Homebrew LLVM 19 and the installed macOS SDK.
Use Python 3.11 or newer from Homebrew for the reference tools.

  lead_a1_llvm="$(brew --prefix llvm@19)"
  export PATH="$(brew --prefix)/bin:$PATH"
  python3 tools/dependencies.py --fetch
  cmake --preset release -DCMAKE_C_COMPILER="$lead_a1_llvm/bin/clang" \
    -DCMAKE_CXX_COMPILER="$lead_a1_llvm/bin/clang++" \
    -DLLVM_DIR="$lead_a1_llvm/lib/cmake/llvm" \
    -DCMAKE_OSX_SYSROOT="$(xcrun --show-sdk-path)" \
    -DCMAKE_OSX_DEPLOYMENT_TARGET="$(sw_vers -productVersion)"
  cmake --build --preset release --target quality original-offline-ram
  build/release/lead-a1-emu --check-cores

The macOS build includes native playback, headless firmware execution and
the offline PCM fixture. JACK is the Linux playback backend.

On macOS 27.2.1 the sanitizer runtimes bundled with Homebrew LLVM 19 can
fail during process initialization. Build the strict and thread presets with
Clang 19 as above. Use the compatible Homebrew LLVM runtime for the test
processes. This combination was verified with compiler-rt 23.1.7.

  lead_a1_runtime_llvm="$(brew --prefix llvm)"
  lead_a1_compiler_rt="$("$lead_a1_runtime_llvm/bin/clang" -print-resource-dir)/lib/darwin"
  env DYLD_LIBRARY_PATH="$lead_a1_compiler_rt" ctest --preset strict
  env DYLD_LIBRARY_PATH="$lead_a1_compiler_rt" ctest --preset thread

Local official references (never published)
Reuse the verified bundle already prepared by the reconstruction project:

  python3 tools/references.py --import-bundle ../lead-a1-src/local/reference/firmware.bin
  python3 tools/references.py --verify

Alternatively extract the pinned official updater ZIP statically (requires 7z):

  python3 tools/references.py --archive '/path/to/Update Nord Lead A1 OS v1.36.zip'
  python3 tools/references.py --fetch

--fetch explicitly downloads the pinned official archive. The installer is never
executed. reference/1.36.json records URL, sizes and SHA-256 of the ZIP, updater,
complete instrument bundle and both parts. No private repo is needed to build.
The manual, update instructions and factory downloads are indexed by identity
in reference/manual.json and reference/nord-support.json.

  build/strict/lead-a1-emu --inspect doc/local/reference/firmware.bin

The C++ inspector checks both complete images, section checksums, safe LZO1X
decoding, padding and load ranges; references.py separately establishes the pinned
1.36 identity. --extract BUNDLE LOCAL_DIRECTORY exports the six decoded sections
for local analysis. See doc/firmware-format.txt.

  cmake --preset release -DLEAD_A1_ARMV5_ROOT=/path/to/armv5 \
    -DLEAD_A1_SHARC_ROOT=/path/to/sharc
  cmake --build --preset release --target lead-a1-emu
  build/release/lead-a1-emu --headless doc/local/reference/firmware.bin

The headless startup diagnostic verifies the pinned bundle, stages the
original OS sections and executes both DSP uploads and releases. The Linux
startup regression runs this entry profile twice with the local bundle and
checks the expected stop and peak resident memory. Use the JACK command below
for headless MIDI and audio playback.

  ctest --preset release -V -R '^original_arm0_start$'
  ctest --preset strict -V -R '^original_arm0_start$'

Offline MIDI workloads

Build original-offline-ram to replay the following authored inputs through
the original firmware at 48 kHz. The timestamps, event order and duration
can be printed without starting the VM.

  build/release/original-offline-ram --describe-workload midi-stress

  Workload         Requested load                            PCM frames
  idle             No MIDI                                      8,192
  four-note        Original four-note reference                 8,192
  single           Three separate notes                         8,192
  chords-pedal     Six-note chord, sustain and release          12,288
  multi-four       Six notes on each of four MIDI channels      12,288
  voice-pressure   32 held keys on one channel                  12,288
  midi-stress      12 held keys, 512 controls/s and retrigger   49,152
  multi-midi-stress 24 held keys, 512 controls/s and retrigger  49,152

The two four-slot cases need a local EEPROM fixture with one enabled slot per
MIDI channel from 1 to 4. The other note cases select Slot A. Input counts are
requested keys and messages. Verify actual voice allocation, slot routing
and effects against an independent instrument or qualified reference run.

Export the same authored timelines as Standard MIDI Files for Blofeld's
offline renderer. The export omits the Nord Slot A command. On Blofeld select
a single program on channel 1, or map four enabled parts to channels 1–4 for
the four-slot cases. Use a zero-second tail because the files contain their
own cutoff. Compare PCM seconds per render second at each instrument's native
rate. The MIDI schedules match, while patches, message delivery and actual
voice allocation depend on the instrument.

  python3 test/offline_workload_matrix.py build/release/original-offline-ram \
    --output build/blofeld-comparison-inputs
  /path/to/blofeld-headless --profile /path/to/desktop.profile \
    --midi build/blofeld-comparison-inputs/chords-pedal.mid \
    --wav build/blofeld-chords-pedal.wav --tail 0

Measure the Lead A1 loads sequentially with the original firmware. The
matrix records the inputs and startup and render times, checks continuous
48 kHz DAC timestamps, exact UART reads and idle silence. It reports nonzero
DAC frame counts per stereo pair, scheduled inter-SHARC slots and the
remaining SHARC reference dispatches before and after readiness.
Add --reference DIRECTORY to compare full stamped
captures against an earlier matrix with matching firmware, EEPROM and MIDI
schedule. The six single-slot cases use the same EEPROM. Both four-slot
cases require --multi-eeprom PATH with slots A through D listening on
channels 1 through 4 respectively. The single-slot comparison in
doc/coverage.txt leaves the four-slot cases open.
Each load starts a fresh VM. Failed loads retain their logs and cause a
nonzero exit after the selected workloads have run.

  python3 test/offline_workload_matrix.py build/release/original-offline-ram \
    --output build/lead-a1-comparison --workload single --workload chords-pedal \
    --cache-state warm --run doc/local/reference/firmware.bin \
    doc/local/references/vm-eeprom.bin

Run one Lead A1 load directly with its original firmware and EEPROM.

  build/release/original-offline-ram --workload single \
    doc/local/reference/firmware.bin doc/local/references/vm-eeprom.bin \
    build/single.dac

Add --blofeld BINARY PROFILE to measure both engines in the same sequential
matrix. The Blofeld renderer uses the exported scores at 44.1 kHz. The
matrix checks WAV length, readiness, silence during idle and nonzero PCM for
note scores. Use --repeat N with warmed native caches to report the median
and range per score. Every repeat must match its engine's first verified
PCM and readiness. The output contains each capture, log and timing result
plus a summary.json. Lead A1 startup includes native preparation. Blofeld
reports preparation separately in each result. Use --blofeld-multi-profile
PATH for the four-part scores.

  python3 test/offline_workload_matrix.py build/release/original-offline-ram \
    --output build/matched-offline-loads --repeat 3 \
    --workload idle --workload four-note --workload midi-stress \
    --cache-state warm --run doc/local/reference/firmware.bin \
    doc/local/references/vm-eeprom.bin \
    --blofeld /path/to/blofeld-headless /path/to/desktop.profile \
    --blofeld-cache-state warm

The default workload remains four-note. Use new output paths for every
run. Compare the complete stamped DAC capture and original UART reads for
the same workload, firmware and EEPROM. Provide a board trace path for a
separate diagnostic run when comparing ordered guest effects. Measure with
tracing disabled and report startup and post-readiness throughput. The offline
runner buffers DAC records and UART markers in memory and writes them after the
render timer stops. Record whether the native object cache was cold or warm.

  ctest --preset release -R '^offline_midi_workloads$'

Run two separate checks of the same four-note replay. Use a fresh
directory for the captures. The first run prepares missing objects and
records the entire guest event stream. The second measures warm playback
with detailed tracing disabled.

  run=$(mktemp -d build/four-note.XXXXXX)
  firmware=doc/local/reference/firmware.bin
  eeprom=doc/local/references/vm-eeprom.bin
  build/release/original-offline-ram --workload four-note "$firmware" "$eeprom" \
    "$run/traced.dac" "$run/events.trace" >"$run/traced.log" 2>&1
  python3 test/original_four_note_reference.py "$run/traced.dac" "$run/traced.log" \
    --trace "$run/events.trace" --require-zero-sharc-reference-dispatches \
    --require-zero-periodic-dispatches
  build/release/original-offline-ram --workload four-note "$firmware" "$eeprom" \
    "$run/warm.dac" >"$run/warm.log" 2>&1
  cmp "$run/traced.dac" "$run/warm.dac"
  python3 test/original_four_note_reference.py "$run/warm.dac" "$run/warm.log" \
    --require-warm --require-zero-sharc-reference-dispatches \
    --require-zero-periodic-dispatches --min-realtime-factor 1

The capture fingerprint and readiness tick come from Lead A1 #14,
comment 7866374272. The trace digest in doc/coverage.txt covers 1,772,678
ordered effects, the A1TRACE1 header and the final cutoff. The warm check
requires full native object reuse in both phases. The timing gate for #347
is 1x on the Mac. Use --min-realtime-factor 4 for the subsequent macOS goal
or omit the threshold to measure throughput without a timing gate.
The report separates processor control work and link intervals from
periodic scheduler dispatches and calls to the serial pin reference.

For headless playback on Linux, start the VM against an existing 48 kHz JACK
session with the local EEPROM image described below:

  build/release/lead-a1-emu --jack 48000 doc/local/reference/firmware.bin \
    --eeprom doc/local/references/vm-eeprom.bin

Connect the MIDI source to the emulator's JACK MIDI input. The original OS
reports MIDI readiness after it initializes both DSPs.

On macOS, a normal firmware launch plays the main stereo pair on the default
output at a 48 kHz client rate. Playback starts after firmware readiness and
PCM prefill. Live MIDI support on macOS remains open.

  build/release/lead-a1-emu doc/local/reference/firmware.bin \
    --eeprom doc/local/references/vm-eeprom.bin

Run the optional default-device smoke check with silent test samples:

  build/release/lead-a1-coreaudio-buffer-test --default-device

The firmware run commands can attach a 256 KiB serial EEPROM through I2C1.
Use --eeprom EEPROM_IMAGE for writes that last until the VM exits. Use
--eeprom-state WORKING_COPY to retain completed writes across VM runs.
Prepare the working copy from the pinned factory restore archive listed in
reference/nord-support.json:

  python3 tools/factory_eeprom.py doc/local/references/factory-restore.nlab doc/local/references/vm-eeprom.bin
  build/release/lead-a1-emu --jack 48000 doc/local/reference/firmware.bin --eeprom-state doc/local/references/vm-eeprom.bin

The working copy uses a VM-assigned serial value, factory settings and sounds,
and the format version accepted by OS 1.36. Use the same file on the next launch
to recover it. Each completed page replaces the working copy atomically while
the VM holds the adjacent .lock file exclusively. The file is reused after
process exit. The EEPROM stays busy until the modeled write deadline.
The board exposes the verified bundle at SPI NOR offset 0x080000. An
array read outside the supplied bytes reports the missing range.

The VM opens the JACK ports after the original foreground scheduler, MIDI
listener and McASP stream reach their ready boundaries. The ports are midi_in
and out_1 through out_4 under the lead-a1-emu client. The candidate clock
profiles are 44.1 and 48 kHz. The run uses the provisional A1R contact-scan
profile with GP4[6] low, the CS2 panel sample 0x40 at selector 1, and raw
zero contact samples. The original ARM initializes its clocked scan.
The original OS reaches the foreground MIDI listener with both SHARCs
running. The Slot A JACK regression verifies the resulting stereo PCM at the
modeled 48 kHz cadence. The current VM runs below real-time speed.

Native object cache

The VM uses the lead-a1-emu folder in the platform's user cache directory.
LEAD_A1_NATIVE_CACHE overrides that location. An empty value disables disk
reuse for cold preparation measurements. The cache stores relocatable objects
in armv5 and sharc subdirectories of lead-a1-native-v2. Matching objects skip
IR generation. Cache identity includes the core, native target, compiler
pipeline and prepared code. The cache validates each object before loading it
and replaces invalid records during preparation. New objects are published
individually by atomic rename after one retention check per bounded batch.
Each processor family retains up to 2 GiB of records and evicts only its own
older objects. The VM also reads matching records from the earlier shared
directory. New writes go into the family subdirectories.

Optional local JACK regression

  cmake --build --preset release --target lead-a1-emu lead-a1-jack-firmware-peer
  python3 test/original_jack.py build/jack-regression \\
    doc/local/reference/firmware.bin doc/local/references/vm-eeprom.bin \\
    --emulator build/release/lead-a1-emu --peer build/release/lead-a1-jack-firmware-peer

The output directory must be new. The test uses two successive VM processes
and a dedicated dummy JACK graph for each. It waits for the original OS and
both SHARCs, sends a Slot A controller and a note-on/off through JACK, and checks
that the ARM consumes each MIDI byte. It compares the captured nonzero output
with the original board DAC words in order. The capture verifies a bounded
interval of audio at 48 kHz. Each successful launch saves the verified PCM as
`note.wav` and reports the measured JACK Note-on delay and frame span.

The test passes --capture-dac NEW_FILE after the EEPROM argument. This option
records the emulated DAC before host playback. Each little-endian record has
one 64-bit board tick followed by four 32-bit wire words in JACK output order.
The VM publishes complete records from its owner thread.

Native parameter UI

  tools/lead-a1-ui

The searchable table groups parameters by section, shows slots A, B, C and D
side by side, and includes documented MIDI CC references. It follows atomic
parameters.json snapshots at $XDG_RUNTIME_DIR/lead-a1-emu/parameters.json,
including directory recreation. Missing/invalid/expired snapshots clear values.
No defaults or synthetic live state are shown. See doc/parameter-ui.txt for the
versioned contract and the current missing firmware-to-UI binding.
For an isolated UI preview with explicitly marked synthetic values:

  tools/lead-a1-ui --demo

Install without root (optional)

  cmake --install build/strict --prefix "$HOME/.local"

Coordination and license
Firmware reconstruction is separate in ../lead-a1-src. Use private
Weichwolf/lead-a1-src issues for reconstruction coordination and original-firmware
findings. Use the public armv5 and sharc repositories for generic core work with
owned test inputs. See doc/coordination.txt and doc/development.txt.
Original code is GPL-3.0-only (LICENSE). THIRD_PARTY.txt records dependency
notices. Manufacturer firmware and documentation remain local inputs.
