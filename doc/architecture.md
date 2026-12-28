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

The ARM selects the SPI recipient via GPIO. Each transfer completion bounds ARM execution. The ARM reads buffered replies and retires controller hold and gap events locally up to the next shared publication. A queued transfer has its own setup deadline. Each transport keeps one SPI receiver across the 384-word boot DMA and the later loader transfers. Its registers, receive FIFO, DMA cursor and completion state belong to that receiver. The board schedules IOD0 grants when incoming SPI traffic or guest writes to the receiver registers make a word ready. The final grant commits the DMA write before the board publishes completion. The first completion starts the core through the supplied boot IRQ handoff. Later completions latch the maskable SPI source. During the finalizer's IDLE the scheduler parks the DSP and keeps servicing SPI and DMA. An eligible P1I wakes a parked DSP for its retained delay slot on the next ARM base cycle. The DMA bus and the core's normal-word and short-word views address the same SRAM cells. [SPI slave boot](spi-slave-boot.txt) · [SHARC memory views](sharc.txt)

Readiness and release travel through GPIO and the SHARC FLAG pins. GPIO bank 3 pins 0 and 1 carry release and status for transport 0, and pins 2 and 3 carry the same signals for transport 1. The board samples release at the DSP scheduling boundary and publishes the effective FLAG1 level after the core's register effect becomes visible. Direction, output latch and sampled pad values have independent lifetimes. Known low, high impedance and unknown remain distinct. The wire mapping follows the original programs and the VM profile supplies low levels on undriven handshake inputs. [SHARC FLAG semantics](sharc-flags.txt) · [Processor links](processor-links.txt)

The original ARM uploader drives both independent SHARC boot DMA endpoints.
Each SHARC enters its prepared boot vector and runs the uploaded program.
During upload each SHARC executes the loader through SPI DMA status reads
until a serial input, DMA grant or processor control change can affect it.
Native SRAM callbacks commit the preceding instruction's stores before a
new packet accesses memory. The ARM can execute private code across these
packets and observes shared state at its original access time.

The VM publishes the effective FLAG state for the original ARM release and
readiness handshake. [Startup evidence](coverage.txt) · [SHARC adapter](../src/vi/dsp/sharc_startup.cpp)

Isolated replays use the two original OS SPI streams with supplied timing. They compare the 384 DMA vector words for each DSP and 51,755 SRAM cells from 599 ordinary records on transport 1 and 51,869 cells from 607 records on transport 0. They check the tagged P1I return above the deferred loop frame, the PM store that overwrites the loop endpoint, and the restored SPI vector after the second pass. Each replay verifies the VISA clock routine and runs through PMCTL1, DAG, SPORT, IDP and interrupt setup. Both programs drive FLAG1 low, take the wait branch with FLAG0 low and reach the original VISA foreground at `0x1c47d7` after the replay supplies FLAG0 high. [VM execution coverage](coverage.txt)

The startup profile uses ARM base cycles for the shared timeline. It models one ARM cycle per nominal DSP core cycle, eight per DSP input clock during PLL bypass, and a three-cycle interval between eligible SPI DMA grants. The application PCG receives CLKIN from the settled PLL ratio and PCLK at half the DSP core rate. The VM starts their logical phases low at the application handoff. In the isolated transport 0 replay, the original release path enables PCG A and B and produces clock/frame periods of 72/4,608 and 12/4,608 DSP core clocks, respectively. [SHARC startup adapter](../src/vi/dsp/sharc_startup.cpp) · [MCU board I/O](../src/vi/board/mcu_startup_io.cpp)

The original SRU configuration establishes the routes between the DSP DMA
buffers, ARM EDMA and the digital PCM output. The VM derives the delivery
time from the configured word and frame formats. The serial regression
test has an independent pin reference for comparison. [Word transport](../src/vi/dsp/board/sharc_serial_link.cpp) · [Processor links](processor-links.txt)

Transport 1's SPORT0 DMA request follows the programmed PICR route to P6. At a DSP boundary the core latches the request, enters the uploaded native vector and preserves the interrupted VISA PC. The adapter prepares the foreground loop and the current interrupt-handler ranges with their MODE1 contexts. The handler switches banks and compares the producer index from IDP with its consumer cursor in `I0`. The original initializer establishes that cursor by writing `B0`, which also loads `I0` in the same bank. If the SPORT0 A chain-pointer read arrives during a TCB load, the VM holds the response until the DMA installs the next pointer. [SHARC startup adapter](../src/vi/dsp/sharc_startup.cpp) · [VM execution coverage](coverage.txt)

Use one emulated timeline for firmware effects and host input. Order tied
publications deterministically. Each core owns its prepared native execution
loop and private state. A pending peer effect can bound execution only where
it can change the owner's result. Park an owner until its next eligible
interrupt, input or read response when it cannot make progress.

For a certified unconditional SHARC self-branch, the VM accumulates complete
branch periods across quiet intervals, including the final refill. The DSP
thread retires the accumulated work through the native image before sampling
new inputs or publishing core state. It checks the resulting branch count,
elapsed clocks and continuation against the core's certificate.

Blofeld's DSP native loop and `Coupling` are the runtime reference. The caller
admits work through the exclusive published peer boundary and delivers changed
effects with their timestamps. Each SHARC execution owner publishes its
private progress separately. A single atomic word coordinates ownership
and waiter registration. Each direction of the SHARC word exchange
registers its reader against the published word count. A send or close
wakes that reader only if it registered before publication. On macOS
14.4 and later the workers wait directly on the ownership word or the
peer's published count. An acquire load checks the state after each wake.

### Startup and playback

At the first foreground with streaming McASP and a live MIDI listener,
the ARM drains startup work, settles outstanding word events through
the current tick and hands both processors to `SharcPlayback`. Each
lane keeps the installed core, canonical RAM, peripheral state and
fractional clock position. An outstanding shift already owns its
incoming data. A pending DMA grant, unsettled route or incompatible
clock rejects the handoff. The startup path continues to support
firmware launches without a PCM host.

Playback grants end at controller events and McASP publications. Between
them, the owners issue native code and advance local serial and DMA
events in CCLK order. Each owner schedules two SPORT pairs and IDP,
including IOD0 arbitration, descriptor reads and chain completion.
A failed memory operation retains the original grant for retry.
Issue wins a tie with DMA. A native callback commits older stores
before servicing eligible grants. A new interrupt or conflicting
access returns control to the owner. Unsupported transport changes
stop the run.

Two independent workers exchange complete words through one eight-slot
ring per direction. Each sender consumes the previous input before
launching its next word and can also publish one immutable buffered
word. Launch verifies the advertised pair. The reader checks the
sequence before waiting. An exception closes the sender and wakes
its peer. The caller collects both workers before propagating the error.
When neither owner can reach a receive, the caller runs the lanes
sequentially. For a bounded GPIO poll it runs the sampled owner to
the first change and advances the other to the same cutoff. The
workers stay idle throughout either operation.

The caller merges committed flags, stereo deliveries and optional
RAM trace records by board tick and tie priority. Only this thread
calls the PCM sink or publishes McASP effects to the ARM. No periodic
bit or device clocks run in the playback schedule.

### Startup scheduling

A certified wait keeps its branch phase across private DMA completions
and ends at an interrupt or externally visible deadline.
At equal timestamps both SHARCs commit their SRAM stores before serial DMA
reads the words. Within a quiet link interval, each SHARC advances DMA on
its own SRAM and checks pending interrupts and I/O before continuing.
Native SRAM execution and certified waits retain the next local DMA event.
At its deadline the owner samples the live words. An intervening device
access invalidates the plan. Each owner tracks how far its DMA has
progressed beyond the shared word cursor.
The scheduler uses this distance to find the next outstanding transfer or
SPI interrupt. With tracing enabled, a queue holds up to 128 RAM completions
per owner in a ring. Owners can append across native intervals until the
ring fills or an interrupt requires publication. The observer merges both
streams by timestamp and transport index as the shared cursor advances.
One scheduler claim publishes queued transfers and FIFO refills through
the ARM horizon or up to the next competing event, whichever comes first.
A simultaneous event admits only the current issue in priority order.
A newly asserted interrupt or an I/O control change ends the interval.
Each DMA effect and PCM frame retains its original timestamp.

The application uses the SHARC `local_arithmetic` grant. A BIT instruction
that only edits MODE1 ALUSAT or PEYEN changes local arithmetic while the
core retains the Decode hold and switches its prepared context. Declared
stops, interrupt controls and mixed masks still return to the owner. A
pending request sampled as masked at admission can stay latched through
a local DMA grant. The DSP rechecks a new level before further issue.
A local fence can select a DMA producer without reading SRAM. The
owner checks the selected SPORT or IDP word against the installed code,
the bus grants and any peer input due at that clock. Once the chain
owns both buses it can read the four descriptor words locally. A queued
read precedes the next descriptor word. A closed sender leaves a missing
word pending. A pipeline refill may span several deadlines. After each
word the owner checks for contention and newly asserted interrupts before
servicing the next deadline. Transfers retain their own timestamps.

At the first pending SPORT frame in the foreground wait each SHARC
installs one native image for its transport. The image includes the frame
and DAI vectors, foreground, handler sections, callbacks and shared phase
and shaping code. Calls, returns and arithmetic mode changes stay in this
image. The prepared contexts include the instruction decoded before a
multiplier bank change takes effect. The frame vector and timed absolute
I/O accesses remain explicit owner boundaries. The owner binds the
image's ordered access map on installation. The core checks code against
the installed memory. Contiguous VISA spans use the same storage ID as
PM and DM. Even parcel addresses select the low halfword and odd addresses
the high halfword. Early and split mappings use packed parcels.
The DSP thread handles processor control changes and checks pending
interrupts before resuming. With stable routes and no queued writes,
the same thread reads IDP DMA parameters and the SPORT0 A and SPORT2 A
chain pointers. It latches interrupts at DMA boundaries during a held
read and defers interrupt entry until the response retires. The SHARC
executes the frame interrupt vector within the current interval. Other
timed I/O returns to the scheduler.

The DSP threads can exchange words directly from the first slot of a
frame when both launch times agree and the McASP input is buffered.
Publication verifies the frame start and the values from both senders.
An installed SHARC image can run across a buffered transmit start when
the peer already owns the immutable pair for that slot. The next eligible
SRAM access, input, stereo event and owner deadline bound the extension.
A simultaneous DMA grant keeps the launch boundary. The owner publishes
the launch at its original timestamp and retires each stereo deadline
after processing it. Control and I/O paths retain their original bounds.
During a scheduled TDM word ARM can run up to the next McASP publication.
After MIDI readiness, private ARM code transfers retain the current deadline
across native image installs. Inside a published word interval, the ARM
can access its timers, I²C controllers and interrupt controller at the
instruction timestamp while the SHARCs retain their own execution cursors.
The ARM services a buffered McASP word at its FIFO deadline when no other
controller is due. EDMA requests and interrupt changes retain their ordered
publication. The ARM retires PRU, timer and I²C events in deadline order
while earlier SHARC work remains private. The first possible McASP
publication bounds this interval because the PRUs share ARM RAM with
EDMA. Timer and UART reads keep the current ARM interval when a controller
sets its deadline. The ARM owns the panel selector and sampled rows.
Panel reads and writes commit in program order inside the native interval.
The ARM handles I2C register accesses locally up to the pending completion.
Starting or cancelling a transfer and raising an interrupt end the interval.
SPI register writes and CS3 commands stay with the ARM until transfer.
ARM GPIO writes select the receiver locally. SPI samples that selection
and the DSP reply at word launch. The selection must remain stable through
the second halfword. DSP release and status reads synchronize at issue.
Interrupt controller accesses
retire locally until an IRQ or FIQ output changes.
Shared accesses synchronize through their issue time.
Validate PCM and publication order with the original replay. [Blofeld owner loop](https://github.com/Weichwolf/blofeld-emu/blob/92f699f27aabe1c1b034c7702e7319c12d699e62/src/vi/dsp/execute.cpp#L127-L222) · [Blofeld peer publication](https://github.com/Weichwolf/blofeld-emu/blob/92f699f27aabe1c1b034c7702e7319c12d699e62/src/vi/io/coupling.cpp#L302-L348)

An uncontended DMA word stays with its SHARC until the first eligible
SRAM access. The owner retains a queued request across intervening stops.
The SRAM access commits before the receiver raises its interrupt.

Each SHARC retains the posted I/O deadline, settled routing and gate
state across private DMA events. At a RAM grant the owner checks the
next instruction, pending requests and core timer before resuming.
The next native entry reuses these checks within the same owner call.
It latches masked requests before running.
The first interval applies disabled-lane resets. Posted I/O
delivery ends the interval and triggers a new check. A committed change to channel
activity or descriptor loading schedules a status update. The owner
applies the two-stage delay across native intervals and skips status
scans once all channels have settled. Gate changes restart delivery.

The TDM schedule projects transmit starts and word completions from the
configured timing and routes. Inside an active frame each SHARC can load
its outgoing words and continue local DMA after the transmit start. At the
shared deadline the link takes each staged word once and loads any remaining
transmitter directly. Each receiver keeps a private copy of the peer and
host inputs. If the required send buffers already hold stable words, the
receiver can cross launch, complete the word before local DMA and stage the
following transmit in one interval. The link checks the buffered values at
publication and consumes each completed pair once. The next unknown input,
interrupt or control change bounds local execution.

Each direction has a single writer at a time. Before submission the VM
publishes the first pair if the sender already holds all selected words
for the next frame or the slot following an active word. Submission
transfers write ownership to the DSP thread.
Within a frame DMA may fill the following slot while the current pair
is in flight. Once every enabled lane is buffered, the sender publishes
the immutable pair and checks it at launch. Other pairs publish at launch.
The receiving DSP runs until the corresponding DMA deadline and consumes
the published words in order. McASP inputs come from the transmit latch and queued FIFO words.
An early exit closes the sender's buffer. Its peer can finish the published
prefix and stops at the first missing word. Both threads retire before the
VM reuses either buffer. The shared cursor checks each staged pair against
the original inputs and publishes the host output at its timestamp.

A resumed transfer uses the sender's staged word before any later refill.
Each owner can start the first word of the next frame and refill its own
transmit buffer up to the first receive deadline. The link verifies the
frame marker and consumes that launch once. DSP0 stages stereo launches,
checks the channel at publication and completes words before same-time DMA.
It retains the sample and channel until the output timestamp.
DSP1 runs across stereo transfers independently.
The link records partial receive state when its cursor advances across the
receive start. A register access observes that state at its issue time.
Each receiver commits a complete word through its own DMA fabric.
The McASP path keeps FIFO and control deadlines. The PCM
sink receives timestamped stereo halves from SPORT2. Each ARM CS3 command
publishes one 32-bit word at the write completion deadline. The selected
SHARC checks the route and applies the PDAP input mask to all four bytes
before FIFO insertion.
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
At application handoff the native PM and DM read views bind the largest
fully known normal-word range of each mapping. The audio handler uses the
longest contiguous subrange clear of prepared instructions for native
loads and stores. The alias bitmap covers both physical halfwords of a
normal word, including overlaps with packed 48-bit instructions. Both
buses use the same byte offset into the owner's DMA backing.

SHARC resolves all active lanes before issuing a packet. Pure direct
packets write SRAM natively. If any lane requires an owner callback, all
stores in that packet use the owner's undo journal in issue order. At a
native fault the retired position determines which stores to commit and
which to restore. The cache key includes the packet policy and regions.
Changing a bound bank width requires a new layout.

Compare the four-note capture against the recorded original PCM and effect
trace. Use identical local OS and EEPROM inputs. Capture names must be fresh.

```sh
cmake --build build/release --target original-offline-ram
build/release/original-offline-ram --workload four-note "$firmware" "$eeprom" "$capture" "$trace"
cmp "$expected_pcm" "$capture"
cmp "$expected_trace" "$trace"
```

For throughput, omit the optional trace path and use a fresh PCM capture name.
The fixture reports elapsed time after readiness. Measure cold preparation and
warm startup separately.

The offline renderer samples process-wide macOS instruction and cycle
counters at readiness and the final PCM service. Divide verified frame
count by each counter delta in millions of instructions or billions of
cycles. The matrix reports both ratios alongside real-time throughput.
Compare warm runs on the same host. CPU scheduling, cache pressure and
the host's mix of core types can change both counters.

At the first MIDI scheduling point the offline renderer enables per-DSP
wait measurements. Collection measures elapsed time in the ARM owner's
completion call when the job was still pending. Peer wait measures the
receiver's atomic waits for a new word or sender closure. Idle spans
worker completion to the next submission, including the initial and
trailing gaps. Peer measurements become visible at job collection.
Each duration includes scheduling delay. Only the two serial ARM waits
can be summed to calculate the fraction of render time spent collecting.
The matrix stores per-run values and per-column medians in nanoseconds.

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
On Apple Silicon, large SHARC units use scalar IR cleanup and LLVM's
Less code generation level for register allocation across guest instructions.
Each ARM or SHARC builder can compile two large units concurrently.
Workers own separate LLVM contexts, target machines and 8 MiB stacks.
The builder publishes each completed batch to the cache and linker.
The native cache keys include the compiler pipeline.
Large ARM units on Apple Silicon use a deterministic traversal to map dense
integer PHI groups to function-local register slots. Each branch must supply
one value per slot across all successors. Fields with conflicting values stay
in SSA form. The compiler omits a store or moves a reload to its use only
when every incoming path supplies the same value. Each invocation has private
slots. Up to one indirect call per six input blocks, the host simplifies the
control flow and slot accesses and uses LLVM's Less code generation level.
More frequent calls favor the shorter compilation path. The Darwin v4
cache identity covers both decisions.

At the first IRQ, the A1R profile combines adjacent or overlapping ARM
ranges in the same backing and mode, preserving the holes. The core
partitions execution into 8 KiB address windows within that image. The
foreground load retains a separate variant so the host can observe the
entry PC and link register before the load retires. The IRQ vector is
also available there. A return to the application follows either the
load or an interrupt at that boundary. Polling spans end at the first
unproved read or owner deadline.

## Owner deadlines

The production scheduler follows Blofeld's publication model.
ARM and the two SHARCs each execute to the earliest of their own visible
effect or a peer's published boundary. A cross-owner record carries its
timestamp and data. Receiving owners may run through a published quiet
interval and wait when an earlier effect can still arrive. A proven quiet
serial interval can bound ARM execution even when neither SHARC has native
work in that interval. The RAM that a core accesses is the same RAM its
DMA accesses.

The controller queue holds device events. Each SHARC keeps its own next
issue time. The serial link projects its next publication from the word
cursor and clock phase. The earliest eligible owner advances up to the ARM
horizon or an earlier peer effect. Both DSPs precede a simultaneous link
publication. The controller priority decides ties with a device event.
After a transfer the board checks newly pending inputs before extending
the interval. The runner reports actual control grants, deferred FLAG polls
and link intervals separately from recurring clock dispatches.

The ARM owns buffered McASP words. At ARM boundaries and between events it
moves a buffered word at the next FIFO deadline if all other inputs are
later. Before frame start the ARM checks the latched directions, format
and frame interrupt mask. It may continue across words that fit both
FIFOs below their EDMA thresholds while data interrupts are masked.
Only active slots consume FIFO capacity. After a transmit refill, the
open slot still counts toward receive capacity. An MMIO access publishes
the intervening words through the access time.
With a stable frame source and frame interrupts masked, the ARM may
cross complete frames up to the first FIFO threshold. A frame interrupt
or uncertain source phase bounds the projection at the next frame start. Each SHARC
can include the current DMA slot and issue through a simultaneous link
transfer. A peer input cuts that interval before its timestamp. During
private ARM execution the VM can submit a complete link interval to the
SHARC owners and collect the results at the next shared observation.
The replay counts each native job with a further ARM grant before collection
once in `arm_continued`. This measures scheduling opportunities. Host CPU
overlap requires a thread profile.

When ARM waits for a SHARC readiness bit, the core offers complete loop
iterations with a RAM comparison byte. The selected DSP can process private DMA
until its next external input. The VM accepts only reads preceding the
next possible status change. The other SHARC advances through the final read so
the ARM receives the complete GPIO halfword. The first possible matching
read executes normally.

A selected IOD0 request may reach SRAM on its launch clock when the phase
is active, the buses are free and no descriptor chain owns the transfer.
The fabric publishes a real grant before service. A refused access retains
that grant for retry at the same time. Contenders and queued launches go
through ordinary arbitration. The SPORT route checks are reusable until a
write or a posted effect can change a relevant route or peripheral gate.

The production acceptance replay requires zero recurring tick
dispatches from ARM0 through the last PCM frame. The offline log reports
SHARC, serial, PRU and AUXCLK dispatch counts separately before and after
readiness. Timer64P publishes compare deadlines and derives its counter and
divider phase from elapsed time. Apply both scheduler checks at the #347
milestone with a minimum factor of one on the Mac. The platform follow-ups
use four on macOS and two on Linux x86-64.

```sh
python3 test/original_four_note_reference.py "$capture" "$log" \
  --require-warm --min-realtime-factor 1 --require-zero-sharc-reference-dispatches \
  --require-zero-periodic-dispatches
```

## Preparation and runtime cost

The ARM and SHARC cores emit native units through `NativeBuilder`. The host
compiles each LLVM module to an object and releases the module. Prepared
images keep their core revision, memory layout and binding identity. The
ARM startup regression runs two headless launches without an EEPROM image.
It checks the ARM, SHARC and PRU state after the original McASP startup
returns to the application entry and records peak RSS. Its limits are
3 GiB in Release and 5 GiB with sanitizer instrumentation.

```sh
ctest --preset release -V -R '^original_arm0_start$'
ctest --preset strict -V -R '^original_arm0_start$'
```

The SHARC startup adapter binds separate prepared images for the boot kernel, loader setup, record handling, finalizer and restored arithmetic loop. It checks the live P1I vector against the prepared word after DMA and executes the retained delay slot from the earlier image. After RTI it prepares the restored loop from executable SRAM with the live LADDR condition, MODE1 and effective SYSCTL width. The chosen VM response completes the conflicting fetch after the parallel PM write. The next pass uses the replacement word read from SRAM, and the core retains the buffered loop tail across the new binding. The delayed SYSCTL change takes effect through the following real instruction. [SHARC startup adapter](../src/vi/dsp/sharc_startup.cpp) · [Deferred memory response reference](sharc-fetch-memory.txt)

At the native-to-VISA jump the adapter reads the jump and the short-word code from executable SRAM. The prepared image binds the native instruction and the VISA parcels as separate executable views. The core selects the instruction set from the branch target and preserves the short-word return PC across the clock routine. The VM clock device receives the routine's original PMCTL accesses. [SHARC startup adapter](../src/vi/dsp/sharc_startup.cpp) · [Original clock routine reference](sharc-visa-execution.txt)

The application stage binds PMCTL1, routing registers, IDP/PDAP, SPORT 0 through 3, PICR and PCG through the control-register bridge. It moves SPI to the same posted bridge while retaining the receiver, registers and DMA cursor used by the boot loader. The prepared SHARC image provides the absolute DM addresses and directions. The board issues matching transfers for mapped devices and holds the guest PC while a read drains prior writes and awaits its response. The startup profile supplies five CCLKs for posted writes and eight CCLKs for reads once they start. The owner advances PCLK once per two CCLKs and ages existing effects before delivering writes. Each DSP has its own bridge, clock gates, routes and pending effects. The word transport derives the first effective control sample from the configured timing. [Application I/O](../src/vi/dsp/board/sharc_application_io.cpp) · [IOP bridge](sharc-iop-bridge.txt) · [SPORT](sharc-sport.txt)

The application initializer temporarily switches MODE1 register banks and restores the saved mode. At each successor, the VM prepares the live short-word code for the architectural mode reported by that DSP. The core preserves processor state and the pending mode-effect clock across the binding. [SHARC startup adapter](../src/vi/dsp/sharc_startup.cpp) · [MODE1 timing reference](sharc-mode-holds.txt)

Use the current Blofeld preparation pattern for persistent reuse across launches. Measure profile assembly, guest IR lowering, final optimization and linking, and runtime binding separately. Store validated semantic images and relocatable native objects separately, keyed by the firmware, layout, core/compiler, target and binding identities that affect them. Recheck uploaded executable bytes before binding a cached variant. [Preparation and cache issue](https://github.com/Weichwolf/lead-a1-emu/issues/6) · [Blofeld preparation](https://github.com/Weichwolf/blofeld-emu/blob/3317ffa3e7ce77ffafc198466adc6e056aa23306/doc/architecture.md) · [Blofeld native cache](https://github.com/Weichwolf/blofeld-emu/blob/3317ffa3e7ce77ffafc198466adc6e056aa23306/src/host/aot/cache.cpp)

Use guest traces to choose optimizations. For a stable status poll, batch only reads whose values and effects the device can attest up to the next visible event. Keep memory mapping priority, instruction and cycle counts, and the exact fault path. Coalesce unchanged signal publications only while the change has no guest-visible effect. Reuse stable memory views and reserve optional worker execution for independent work with a measured benefit. Validate worker results and publish effects in guest order before the audio or device deadline. The owner can execute the exact path when a result is late or invalid. [Blofeld settled polling](https://github.com/Weichwolf/blofeld-emu/pull/137) · [Blofeld worker batching](https://github.com/Weichwolf/blofeld-emu/pull/136) · [Blofeld worker deadlines](https://github.com/Weichwolf/blofeld-emu/pull/135)

The host audio clock paces live output. Use bounded MIDI and PCM buffers across the callback boundary. Keep callbacks free of allocation, blocking and exceptions. Offline rendering replays the admitted MIDI timeline and compares PCM samples and their emulated timestamps with live output. Measure startup, active throughput, buffer margin, post-tail idle and retrigger separately. [PCM integration](https://github.com/Weichwolf/lead-a1-emu/issues/8) · [SHARC performance gate](https://github.com/Weichwolf/lead-a1-emu/issues/14) · [Instrument performance qualification](https://github.com/Weichwolf/lead-a1-emu/issues/347) · [Blofeld latency measurement](https://github.com/Weichwolf/blofeld-emu/pull/139)
