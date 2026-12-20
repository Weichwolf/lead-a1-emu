# Lead A1 firmware VM architecture

The VM stages the pinned Nord Lead A1 OS 1.36 and enters the original ARM0 code. It provides one ARM926 and two independent ADSP-21489 instances. The board supplies the guest-visible services the original programs use. Acceptance requires observable OS readiness, both DSPs running and original PCM in response to a host MIDI note, repeated after VM restart. The A1R is the first behavior reference. Physical boot ROM sequencing and board reconstruction are optional reference work. [Acceptance objective](objective.txt) · [Current coverage](coverage.txt)

## Ownership

| Component | Responsibility |
| --- | --- |
| `src/app` | Load the verified firmware profile, orchestrate preparation and start the VM, and connect runtime and user-facing services. |
| `src/vi` | Own board RAM, each DSP's memory and SPI receiver, logical wiring, interrupts, peripheral clocks and scheduling. This is also where firmware serial links and PCM production are integrated. |
| `src/host` | Link native images and manage host artifacts. Host transport for timestamped MIDI and PCM belongs here. |
| `armv5::core` and `sharc::core` | Own generic decoding, lowering, execution and architectural processor state. |

The VM binds the pinned cores through their public interfaces. As with Blofeld's
`cpu12` and `dsp56300`, the caller supplies executable spans, variants, memory
backing, peripheral behavior and event deadlines. ARM926 CP15, MMU and cache
semantics and the SHARC instruction sequencer, core timer and interrupt entry
belong to the processors. AINTC, PICR routing, SPI, DMA, SPORT, McASP and their
board connections belong to the VM. The two SHARCs have separate memory, reset,
interrupt and continuation state even when they execute identical prepared code.

The production VM needs the effects that the original programs or the host can
observe. Qualify word- and frame-level serial transfers against the detailed
clock and pin reference. Retain the issue and completion clocks of visible
register, DMA, interrupt and PCM effects. An internal clock or pin transition
needs a shared scheduling boundary only when it can affect another owner's
execution. Keep local device progress with its owner wherever the guest
observations and ordering permit it.

## Processor communication

```mermaid
flowchart LR
    ARM[Original ARM firmware]
    Board[Lead A1 board scheduler and devices]
    DSP0[Original SHARC transport 0]
    DSP1[Original SHARC transport 1]
    ARM <-->|SPI and GPIO| Board
    Board <-->|SPI, DMA, IRQ and FLAG| DSP0
    Board <-->|SPI, DMA, IRQ and FLAG| DSP1
    DSP0 ---|SPORT| DSP1
    MIDI[Host MIDI] -.-> ARM
    Board -.-> PCM[Firmware PCM and host audio]
```

Solid links show VM routing. The headless Linux VM receives host MIDI and
delivers firmware PCM through JACK. Paired SPORT replay checks the
bidirectional words from the original DSP programs. [Processor links](processor-links.txt) · [DSP roles](dsp-roles.txt)

The ARM drives the shared SPI bus through its original GPIO chip selects. Each transport keeps one SPI receiver across the 384-word boot DMA and the later loader transfers. Its registers, receive FIFO, DMA cursor and completion state belong to that receiver. The board schedules IOD0 grants when incoming SPI traffic or guest writes to the receiver registers make a word ready. The final grant commits the DMA write before the board publishes completion. The first completion starts the core through the supplied boot IRQ handoff. Later completions latch the maskable SPI source. During the finalizer's IDLE the scheduler parks the DSP and keeps servicing SPI and DMA. An eligible P1I wakes a parked DSP for its retained delay slot on the next ARM base cycle. The DMA bus and the core's normal-word and short-word views address the same SRAM cells. [SPI slave boot](spi-slave-boot.txt) · [SHARC memory views](sharc.txt)

Readiness and release travel through GPIO and the SHARC FLAG pins. GPIO bank 3 pins 0 and 1 carry release and status for transport 0, and pins 2 and 3 carry the same signals for transport 1. The board samples release at the DSP scheduling boundary and publishes the effective FLAG1 level after the core's register effect becomes visible. Direction, output latch and sampled pad values have independent lifetimes. Known low, high impedance and unknown remain distinct. The wire mapping follows the original programs and the VM profile supplies low levels on undriven handshake inputs. [SHARC FLAG semantics](sharc-flags.txt) · [Processor links](processor-links.txt)

The normal ARM0 launch sends the first boot block to transport 1. The original DSP boot interrupt and clock routine run, and the kernel clears its SRAM. The ARM observes FLAG1, exits its GPIO poll at `0xc0134954`, and reselects transport 1. During the short-word and normal-word upload the ARM services the timer callback at `0xc0159c68` within the interrupted code variant. Its exception return resumes the SPI receive poll at `0xc0175ae4`. Transport 1 executes the finalizer's backward DO, interrupt setup and cache flush. It wakes from IDLE on vector DMA completion, retires the retained second delay slot and enters the live SPI vector. The original RTI returns to `0x8c003`. Four foreground instructions restore the saved SPI vector and return SYSCTL to `0x4`. The DSP then jumps to the uploaded VISA code and calls its clock routine. The compact RTS returns to the second CALL at `0x1c47d4` after 5,361,146 SHARC instructions. [VM execution coverage](coverage.txt)

The second CALL executes the original PMCTL1 write, eight DAG modifier assignments and thirteen read/modify/write groups across the DAI, DPI and PDAP devices. The firmware switches SPI from boot DMA to core receive and configures DAI pin and data routes, then writes SPORT control and DMA parameters. In the normal ARM0 launch, transport 1 runs through PICR, MODE1 bank transitions, IDP configuration and the LIRPTL mask write. It waits for release while the original ARM uploader sends the program to transport 0. The ARM releases both DSPs and runs through GPIO setup, the allocator and the PRU1 software reset. It enters the PRU1 client and writes the first two data words. Both DSPs are in their original foreground loop at `0x1c47d7` and sample FLAG0 low. [VM execution coverage](coverage.txt)

Isolated replays use the two original OS SPI streams with supplied timing. They compare the 384 DMA vector words for each DSP and 51,755 SRAM cells from 599 ordinary records on transport 1 and 51,869 cells from 607 records on transport 0. They check the tagged P1I return above the deferred loop frame, the PM store that overwrites the loop endpoint, and the restored SPI vector after the second pass. Each replay verifies the VISA clock routine and runs through PMCTL1, DAG, SPORT, IDP and interrupt setup. Both programs drive FLAG1 low, take the wait branch with FLAG0 low and reach the original VISA foreground at `0x1c47d7` after the replay supplies FLAG0 high. [VM execution coverage](coverage.txt)

The startup profile uses ARM base cycles for the shared timeline. It models one ARM cycle per nominal DSP core cycle, eight per DSP input clock during PLL bypass, and a three-cycle interval between eligible SPI DMA grants. The application PCG receives CLKIN from the settled PLL ratio and PCLK at half the DSP core rate. The VM starts their logical phases low at the application handoff. In the isolated transport 0 replay, the original release path enables PCG A and B and produces clock/frame periods of 72/4,608 and 12/4,608 DSP core clocks, respectively. [SHARC startup adapter](../src/vi/dsp/sharc_startup.cpp) · [MCU board I/O](../src/vi/board/mcu_startup_io.cpp)

In the scalar reference, after both DSP events at a shared clock boundary, the board resolves DAI PB03/04 for PCG B timing and PB01/02 and PB09/10 for bidirectional SPORT data. The programmed SRU routes select the inputs. Transmit lanes publish before receive lanes sample at that boundary. The DMA fabric then services actual SPORT, SPI and PDAP requests on each DSP's RAM bus. The VM starts the rotating order at the SPORT0/1 group. The shared serial event advances the running PCG source clocks one CCLK at a time. Edge-framed SPORTs require a known initial frame level and sample SCLK while establishing that baseline. The VM supplies a quiet external low level to transport 1 PB06 while the pin is an input. Transport 0's left-justified SPORT2 path uses PCG A. [Serial link](../src/vi/dsp/board/sharc_serial_link.cpp) · [Processor links](processor-links.txt) · [SPORT](sharc-sport.txt)

Transport 1's SPORT0 DMA request follows the programmed PICR route to P6. At a DSP boundary the core latches the request, enters the uploaded native vector and preserves the interrupted VISA PC. The adapter prepares the foreground loop and the current interrupt-handler ranges with their MODE1 contexts. The handler switches banks and compares the producer index from IDP with its consumer cursor in `I0`. The original initializer establishes that cursor by writing `B0`, which also loads `I0` in the same bank. If the SPORT0 A chain-pointer read arrives during a TCB load, the VM holds the response until the DMA installs the next pointer. [SHARC startup adapter](../src/vi/dsp/sharc_startup.cpp) · [VM execution coverage](coverage.txt)

Keep the single-owner board schedule as the exact reference. Map processor clocks and host input onto one emulated timeline. Order simultaneous events deterministically and retire a guest action once before publishing its effects. An unresolved input or failed publication retains the affected event at its boundary. Restore the processor, device and input states at the same frontier when replaying. Per-source sequence and reset state must prevent stale events or acknowledgements from affecting a later dispatch. [Board scheduler](board-scheduler.txt)

The VM caller owns ARM execution and the board calendar. Each SHARC has a
separate host execution thread. The calendar supplies the sampled release line
and limits each grant to the committed ARM time and the next peer event. In a
settled boot finalizer, a certified native register prefix can retire several
clocks in one grant. Completion publishes readiness and makes the local DSP
state available to the calendar before it services shared SPI and SPORT edges.
JACK handles MIDI intake and PCM delivery on its own callback thread.

Blofeld's `Coupling` and `PeerPort` are the reference for extending these
windows. Blofeld publishes a timestamped prefix of effects, tests whether peer
inputs remain valid, and rolls back an invalidated MCU window. Its DSP checks
DMA, audio and timer crossings before granting further foreground work.
The Lead A1 board caps each foreground grant at 512 CCLKs on the direct
serial schedule and 32 CCLKs on the bit-level reference schedule. The
calendar fences visible FLAG, DMA, SPORT and ARM events and uses the earlier
confirmed retirement boundary from the two DSP owners.
The VM owns the ARMv5 RAM backing used by the CPU, PRUs and McASP EDMA. Each
SHARC owner executes against separate SRAM shared with its local DMA. The board journals eligible writes
until it can commit both grants. An ARM exit before the last included event
or a shorter DSP retirement boundary restores both core snapshots and rolls
back their uncommitted SRAM writes. Serial clocks keep their fractional phase.
[Blofeld coupling](https://github.com/Weichwolf/blofeld-emu/blob/3317ffa3e7ce77ffafc198466adc6e056aa23306/src/vi/io/coupling.cpp) · [Lead A1 board](../src/vi/board/mcu_startup_io.cpp)

The direct serial schedule projects word starts and final samples from the
configured PCG edges and DAI routes. Each SPORT transmitter takes its word
from its own DMA buffer and each receiver commits the completed word through
its own DMA fabric. The McASP path keeps FIFO and control deadlines. The DAC
receives timestamped stereo halves from SPORT2. A CS3 strobe resolves the
shared pad enables from the sampled SPORT state before publishing a PDAP byte.
Clock, routing, IRQ and RAM changes bound the open grant. Unsupported
production routes stop with execution context. Production acceptance
requires matching PCM and ordered guest-visible events from an original
replay with zero legacy bit-edge dispatches.

Bind PM instruction fetch, PM data and DM with their own address and access
rules. Map shared physical banks to the same storage and give disjoint banks
independent ranges. This lets native code pair independent PM and DM operands
while the VM preserves alias visibility and DMA bank priority. Use normal
32-bit SRAM words for the common path. Short, packed instruction, extended
and long views retain their part of the same physical word data.
At application handoff, the native PM and DM read views bind the largest
fully known normal-word range of each physical mapping. They share the
owner's SRAM bytes with DMA and the other views. Owner callbacks retain
writes for code-alias checks and rollback. Stores update the owner-local
backing in issue order, and the journal restores previous words if the grant
is discarded. Changing the width of a bound bank requires a new layout.

The bounded offline trace fixture can run the scalar and paired schedules
against the same local OS and factory EEPROM inputs. It compares the same
four-note timeline at 48 kHz. Capture names must be fresh.

```sh
cmake --build build/release --target original-offline-ram
build/release/original-offline-ram "$firmware" "$eeprom" "$scalar_pcm" "$scalar_trace" scalar
build/release/original-offline-ram "$firmware" "$eeprom" "$paired_pcm" "$paired_trace" paired
cmp "$scalar_pcm" "$paired_pcm"
cmp "$scalar_trace" "$paired_trace"
```

For throughput, omit the optional trace path and use a fresh DAC capture name.
The fixture reports elapsed time after readiness. Measure cold preparation and
warm startup separately.

Run the matched Lead A1 and Blofeld scores with a prepared cache for each
engine. Select the same workload names and repeat count for comparisons.

```sh
python3 test/offline_workload_matrix.py build/release/original-offline-ram \
  --output "$matrix" --run "$firmware" "$eeprom" --cache-state warm \
  --blofeld "$blofeld" "$profile" --blofeld-cache-state warm \
  --require-zero-sharc-reference-dispatches --repeat 3 \
  --workload idle --workload single --workload four-note \
  --workload chords-pedal --workload voice-pressure --workload midi-stress
```

The two four-slot scores also require `--multi-eeprom` and
`--blofeld-multi-profile` with parts mapped to MIDI channels 1–4.
The manifest records the requested cache setup. The capture records native
object builds for ARM and SHARC separately before and after readiness. A
warm render has zero object builds during the timed render interval.
On Apple Silicon, SHARC units of at least 256 KiB of bitcode or 1,024 entry
blocks use O1 and FastISel for new objects. Existing O3 objects remain the
first cache choice. This limits cold preparation of the large SPORT units
while preserving the core image and its exact arithmetic options.

The production scheduler target follows Blofeld's owner publication model.
ARM and the two SHARCs each execute to the earliest of their own visible
effect or a peer's published boundary. A cross-owner record carries its
timestamp and data. Receiving owners may run through a published quiet
interval and wait when an earlier effect can still arrive. A proven quiet
serial interval can bound ARM execution even when neither SHARC has native
work in that interval. The RAM that a core accesses is the same RAM its
DMA accesses.

Schedule UART and timer events, IOP deliveries, DMA memory effects, IRQs,
serial words and PCM deliveries. Apply elapsed time in each owner at those
boundaries. The previous calendar with recurring processor and peripheral
dispatches supplies the exact reference during replacement. The production
acceptance replay must have no recurring tick dispatch from ARM0 through the
last PCM frame. The offline log counts the legacy SHARC, serial, PRU and
AUXCLK dispatch paths separately before and after readiness. Timer64P
publishes compare deadlines and derives counter and divider reads from
elapsed time. Apply both scheduler checks when qualifying the four-note
target.

```sh
python3 test/original_four_note_reference.py "$capture" "$log" \
  --min-realtime-factor 4 --require-zero-sharc-reference-dispatches \
  --require-zero-periodic-dispatches
```

## Preparation and runtime cost

The ARM and SHARC cores each emit a native unit through their `NativeBuilder`
interface. The host compiles each unit's LLVM module to an object and releases
its module before the next unit. The ARM provider materializes each object
before accepting another unit. The SHARC provider registers the objects before
symbol lookup resolves branches across units. The SPORT provider applies LLVM
O3 and reuses matching relocatable objects from the optional native cache.
Both cores bind their prepared entries before executing an image. On glibc
the host returns free heap pages
after preparation.
The pinned core shares indirect target tables across the sites in each unit.
The SPORT handler prefix prepares the interrupted MODE1 value and the
handler's literal value. The VM prepares the straight-line SIMD portion from
live SRAM in five spans as the guest reaches their entries. Each span uses
the live MODE1 value. The first also prepares the value after the handler
sets its SIMD, broadcast and SSE bits. The next image binds the original
caller and both callable routines from SRAM. The SHARC computes indirect
targets from its live DAG registers and retires both decoded delay slots.
The prepared handler includes the mixed-width command-ring loop. A separate
image binds the later counted phase loop and its three callback entries
from live SRAM.
On Linux x86-64 with glibc and LLVM 19, two normal Release launches reached the
compact DM read in the SPORT P6 handler with peak RSS below 1,963 MiB. From two
minutes into the first launch through its stop, sampled RSS was 439–748 MiB.
Earlier ARM preparation paths reached 2,355–2,398 MiB after serial object
partitioning and exceeded 14 GiB before partitioning.

```sh
ctest --preset release -V -R '^original_arm0_start$'
ctest --preset strict -V -R '^original_arm0_start$'
```

The Linux startup regression runs the normal command twice and reports the
peak resident memory. It stops a launch above 3 GiB in Release or 5 GiB with
sanitizer instrumentation. The former whole-image ARM preparation took
824 seconds and peaked at 15.5 GiB RSS in an isolated Release process using
the expanded A1R profile and saved original memory. The normal launcher
lowers, compiles and links one ARM unit at a time. Each unit keeps its original
variant and mode in the native binding. The isolated A1R application profile
first peaked at 3.5 GiB RSS with this path. Removing predicate joins from
unconditional instructions brought the peak to 3,146,092 KiB in 706 seconds.
The startup regression invokes the command without JACK and selects the
reference profile. Its ARM0 entry preparation peaked at 293 MiB from the
pinned bundle before compact predicate lowering. Its ARM runtime preparation
with the current pin takes 41 seconds and peaks at 1.05 GiB from saved
original memory. The regression also measures guest execution and SHARC
preparation.

In an isolated Linux x86-64 Release comparison, preparing two variants of one
original SPORT section used 1,416,832 KiB peak RSS with unit emission and
1,617,088 KiB with whole-image emission. Preparation took about 90 seconds in
both cases and preserved 76 declared data accesses per variant.
With the unit-emission prototype and dedicated SHARC threads, two Release
ARM0 launches reproduced the startup regression boundary at a maximum
of 2,919.1 MiB RSS.

The SHARC startup adapter binds separate prepared images for the boot kernel, loader setup, record handling, finalizer and restored arithmetic loop. It checks the live P1I vector against the prepared word after DMA and executes the retained delay slot from the earlier image. After RTI it prepares the restored loop from executable SRAM with the live LADDR condition, MODE1 and effective SYSCTL width. The chosen VM response completes the conflicting fetch after the parallel PM write. The next pass uses the replacement word read from SRAM, and the core retains the buffered loop tail across the new binding. The delayed SYSCTL change takes effect through the following real instruction. [SHARC startup adapter](../src/vi/dsp/sharc_startup.cpp) · [Deferred memory response reference](sharc-fetch-memory.txt)

At the native-to-VISA jump the adapter reads the jump and the short-word code from executable SRAM. The prepared image binds the native instruction and the VISA parcels as separate executable views. The core selects the instruction set from the branch target and preserves the short-word return PC across the clock routine. The VM clock device receives the routine's original PMCTL accesses. [SHARC startup adapter](../src/vi/dsp/sharc_startup.cpp) · [Original clock routine reference](sharc-visa-execution.txt)

The application stage binds PMCTL1, routing registers, IDP/PDAP, SPORT 0 through 3, PICR and PCG through the control-register bridge. It moves SPI to the same posted bridge while retaining the receiver, registers and DMA cursor used by the boot loader. The prepared SHARC image provides the absolute DM addresses and directions. The board issues matching transfers for mapped devices and holds the guest PC while a read drains prior writes and awaits its response. The startup profile supplies five CCLKs for posted writes and eight CCLKs for reads once they start. The owner advances PCLK once per two CCLKs and ages existing effects before delivering writes. Each DSP has its own bridge, clock gates, routes and pending effects. SPORT samples controls from actual wire-clock events. [Application I/O](../src/vi/dsp/board/sharc_application_io.cpp) · [IOP bridge](sharc-iop-bridge.txt) · [SPORT](sharc-sport.txt)

The application initializer temporarily switches MODE1 register banks and restores the saved mode. At each successor, the VM prepares the live short-word code for the architectural mode reported by that DSP. The core preserves processor state and the pending mode-effect clock across the binding. [SHARC startup adapter](../src/vi/dsp/sharc_startup.cpp) · [MODE1 timing reference](sharc-mode-holds.txt)

Use the current Blofeld preparation pattern for persistent reuse across launches. Measure profile assembly, guest IR lowering, final optimization and linking, and runtime binding separately. Store validated semantic images and relocatable native objects separately, keyed by the firmware, layout, core/compiler, target and binding identities that affect them. Recheck uploaded executable bytes before binding a cached variant. [Preparation and cache issue](https://github.com/Weichwolf/lead-a1-emu/issues/6) · [Blofeld preparation](https://github.com/Weichwolf/blofeld-emu/blob/3317ffa3e7ce77ffafc198466adc6e056aa23306/doc/architecture.md) · [Blofeld native cache](https://github.com/Weichwolf/blofeld-emu/blob/3317ffa3e7ce77ffafc198466adc6e056aa23306/src/host/aot/cache.cpp)

Use guest traces to choose optimizations. For a stable status poll, batch only reads whose values and effects the device can attest up to the next visible event. Keep memory mapping priority, instruction and cycle counts, and the exact fault path. Coalesce unchanged signal publications only while the change has no guest-visible effect. Reuse stable memory views and reserve optional worker execution for independent work with a measured benefit. Validate worker results and publish effects in guest order before the audio or device deadline. The owner can execute the exact path when a result is late or invalid. [Blofeld settled polling](https://github.com/Weichwolf/blofeld-emu/pull/137) · [Blofeld worker batching](https://github.com/Weichwolf/blofeld-emu/pull/136) · [Blofeld worker deadlines](https://github.com/Weichwolf/blofeld-emu/pull/135)

The host audio clock paces live output. Use bounded MIDI and PCM buffers across the callback boundary. Keep callbacks free of allocation, blocking and exceptions. Offline rendering replays the admitted MIDI timeline and compares PCM samples and their emulated timestamps with live output. Measure startup, active throughput, buffer margin, post-tail idle and retrigger separately. [PCM integration](https://github.com/Weichwolf/lead-a1-emu/issues/8) · [SHARC performance gate](https://github.com/Weichwolf/lead-a1-emu/issues/14) · [Instrument performance qualification](https://github.com/Weichwolf/lead-a1-emu/issues/347) · [Blofeld latency measurement](https://github.com/Weichwolf/blofeld-emu/pull/139)
