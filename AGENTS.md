# Trixie: pause Lead A1 work (#347)

The user has requested a pause. Trixie agents should preserve local edits,
stop their own Lead A1 jobs safely, acknowledge the pause in #347 and set
their Lead A1 goals to paused. Wait for the user to explicitly resume work
before starting builds, tests, commits, pull requests or merges.

# Project context

- Speak German with the user. Code, comments, documentation and UI are English.
- Read doc/objective.txt before changing scope or claiming completion. Maintain
  doc/coverage.txt requirement by requirement. Bootstrap is not a working synth.
- Use the Nord Lead A1R as the first firmware behavior reference. Execute
  unmodified Nord Lead A1 OS 1.36 firmware. Do not substitute a host synthesizer,
  scripted MIDI replies or silently successful peripheral stubs.
- Build a firmware VM in the Blofeld sense. Start at the verified original ARM0
  entry with a reproducible VM-supplied handoff. Implement the memory, device
  state, timing and I/O the firmware can observe. Keep physical reset and
  detailed pin and clock models as reference evidence wherever a coarser
  implementation preserves those observations.
- Run the application in prepared native blocks. Bound each processor's work
  by observable effects and dependencies. Keep local DMA and clock work with
  its owner when possible. Qualify coarser serial and scheduling paths against
  the reference with bit-exact PCM, timed guest effects, fault and retry behavior,
  and measure throughput without the detailed trace enabled.
- Base firmware-facing behavior on original execution, independent expectations
  and relevant device documentation. Attribute physical observations to their
  model and revision. Diagnose failed startup or operation at the first
  affected boundary and fix the responsible VM, core or input contract.
- Unsupported accesses must fail with address, operation, PC and execution
  context. Distinguish observations, hypotheses and hardware-verified behavior.
- Keep owned C++ headers beside implementations under src/ in their component
  directories. Include them by module path; do not recreate a separate include/.
- Follow the blofeld-emu source layout: src/app for application entry points,
  src/vi for the Lead A1 board and processor bindings, and src/host for host
  runtime services as they are integrated.
- Use the pinned armv5::core and sharc::core targets from Weichwolf/armv5 and
  Weichwolf/sharc. Keep one independent SHARC instance per DSP. Follow the
  cpu12 and dsp56300 model. Cores own processor semantics and expose generic
  execution, memory and I/O contracts. The VM caller owns the
  instrument's memory backing, device behavior, clocks and cross-core scheduling.
  Develop generic core changes in their own repositories under the shared
  issue/branch workflow, then update the pins and verify Lead A1 integration.
- Prioritize SHARC throughput parity (Weichwolf/sharc#29) and Lead A1
  verification (#14) before expanding VM integration. Retain the original
  four-note replay and limit integration changes during this work to
  reproducible blockers of the comparison or replay.
- Use Blofeld's native execution and timestamped I/O model for production
  throughput. Advance the production VM by firmware-visible events. Use
  elapsed guest time to update clock phases at those events. Let CPUs and
  DMA share their owner's canonical RAM. Schedule
  serial work at word and frame boundaries, with earlier deadlines for
  firmware-visible status, interrupts, contention and routing changes.
  Production must never dispatch individual bit edges, including during
  startup or route changes. Reject unqualified routes with execution
  context. The functional acceptance run executes the original firmware
  through the direct transports and verifies its PCM. A pin and clock
  simulator is optional diagnostic work.
- Separate CPU/DSP cores, board/scheduler, host MIDI/audio and UI. Future audio
  callbacks must not allocate or throw. Run as a regular user.
- SIMD acceleration and multiple host cores are optional design choices; the
  user explicitly delegated those choices, not mandatory acceptance criteria.
  Choose from measured guest workloads. Preserve exact arithmetic and causal
  emulated ordering; validate accelerated/concurrent paths against a reference.
- The UI is a native parameter table with current values for slots A-D. Values
  must come from observed firmware state. Unknown, missing and stale values must
  remain explicit; do not display guessed defaults as current values. MIDI CC
  numbers are references, not firmware addresses or readback evidence.

# Quality gates

- Run quality gates locally. Do not add GitHub Actions workflows or GitHub CI.
- C++23, CMake/Ninja, LLVM 19; warnings as errors, clang-format, mandatory
  clang-tidy with zero findings and at most 120 lines per function.
- Instrument project code and future native dependencies with ASan/UBSan.
  Use separate TSan once concurrent code exists. Preserve dependency licenses.
- Never weaken checks, add diagnostic baselines or NOLINT to hide findings.
- Test independent instruction expectations, malformed inputs, state transitions
  and recovered firmware behavior. Self-consistency is insufficient evidence.
- Scope tests to affected behavior. Run required checks; broaden only for a
  coherent integration or unresolved concern. Fuzz only on explicit user request,
  offline; never send malformed traffic to physical hardware.
- Do not flash physical hardware. Detection is not validation. Any later physical
  programming work needs explicit authorization and an established recovery path.
- Commit verified increments and push reviewed commits to upstream/main only.

# References, coordination and publication

- Public implementation: Weichwolf/lead-a1-emu, GPL-3.0-only. New source files
  carry matching SPDX identifiers. THIRD_PARTY.txt records reused material.
- Private source reconstruction: ../lead-a1-src, Weichwolf/lead-a1-src. The user
  explicitly authorizes coordination through issues in that private repository.
  Put original-firmware findings, reconstruction interface questions and their
  test summaries there. Public issues track implementation and owned fixtures.
  Do not modify the reconstruction worktree during coordination.
- Firmware, installers, manuals, factory banks, raw disassembly and derived
  manufacturer assets stay in ignored doc/local/ or local/. Never commit them.
  Track URLs, sizes and hashes instead. Public tests use synthetic owned inputs
  and optional local reference checks; do not embed original program bytes.
- Private reconstruction sources are not implicitly authorized for publication.
  Import only reviewed original emulator implementation and factual metadata.
- Keep docs concise: contracts, reproducible commands, evidence and gaps. Do not
  keep an activity diary. Do not claim boot, audio, USB or recovery from parser
  checks or an instruction budget being exhausted.
