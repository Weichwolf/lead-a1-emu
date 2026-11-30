# Lead A1 firmware VM architecture

The VM stages the pinned Nord Lead A1 OS 1.36 and enters the original ARM0 code. It provides one ARM926 and two independent ADSP-21489 instances. The board supplies the guest-visible services the original programs use. Acceptance requires observable OS readiness, both DSPs running and original PCM in response to a host MIDI note, repeated after VM restart. The A1R is the first behavior reference. Physical boot ROM sequencing and board reconstruction are optional reference work. [Acceptance objective](objective.txt) · [Current coverage](coverage.txt)

## Ownership

| Component | Responsibility |
| --- | --- |
| `src/app` | Load the verified firmware profile, orchestrate preparation and start the VM, and connect runtime and user-facing services. |
| `src/vi` | Own board RAM, each DSP's memory and SPI receiver, logical wiring, interrupts, peripheral clocks and scheduling. This is also where firmware serial links and PCM production are integrated. |
| `src/host` | Link native images and manage host artifacts. Host transport for timestamped MIDI and PCM belongs here. |
| `armv5::core` and `sharc::core` | Own generic decoding, lowering, execution and architectural processor state. |

The board binds pinned core revisions through their public interfaces. It supplies original code spans, variants and memory layouts. The core repositories own complete ISA coverage, including SHARC ISA/VISA transitions. The two SHARCs have separate memory, reset, interrupt and continuation state even when they execute identical prepared code.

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
    DSP0 -.-|SPORT| DSP1
    MIDI[Host MIDI] -.-> ARM
    Board -.-> PCM[Firmware PCM and host audio]
```

Solid links show the startup path in the normal VM. Dotted links show the planned runtime integration. Historical SPORT replays with supplied clocks demonstrate candidate inter-DSP framing and ordering for that integration. [Processor links](processor-links.txt) · [DSP roles](dsp-roles.txt)

The ARM drives the shared SPI bus through its original GPIO chip selects. Each transport keeps one SPI receiver across the 384-word boot DMA and the later loader transfers. Its registers, receive FIFO, DMA cursor and completion state belong to that receiver. The board schedules IOD0 grants when incoming SPI traffic or guest writes to the receiver registers make a word ready. The final grant commits the DMA write before the board publishes completion. The first completion starts the core through the supplied boot IRQ handoff. Later completions latch the maskable SPI source. During the finalizer's IDLE the scheduler parks the DSP and keeps servicing SPI and DMA. An eligible P1I wakes a parked DSP for its retained delay slot on the next ARM base cycle. The DMA bus and the core's normal-word and short-word views address the same SRAM cells. [SPI slave boot](spi-slave-boot.txt) · [SHARC memory views](sharc.txt)

Readiness and release travel through GPIO and the SHARC FLAG pins. GPIO bank 3 pins 0 and 1 carry release and status for transport 0, and pins 2 and 3 carry the same signals for transport 1. The board samples release at the DSP scheduling boundary and publishes the effective FLAG1 level after the core's register effect becomes visible. Direction, output latch and sampled pad values have independent lifetimes. Known low, high impedance and unknown remain distinct. The wire mapping follows the original programs and the VM profile supplies low levels on undriven handshake inputs. [SHARC FLAG semantics](sharc-flags.txt) · [Processor links](processor-links.txt)

The normal ARM0 launch sends the first boot block to transport 1. The original DSP boot interrupt and clock routine run, and the kernel clears its SRAM. The ARM observes FLAG1, exits its GPIO poll at `0xc0134954`, and reselects transport 1. During the short-word and normal-word upload the ARM services the timer callback at `0xc0159c68` within the interrupted code variant. Its exception return resumes the SPI receive poll at `0xc0175ae4`. Transport 1 executes the finalizer's backward DO, interrupt setup and cache flush. It wakes from IDLE on vector DMA completion, retires the retained second delay slot and enters the live SPI vector. The original RTI returns to `0x8c003`. Four foreground instructions restore the saved SPI vector and return SYSCTL to `0x4`. The DSP then jumps to the uploaded VISA code and calls its clock routine. The compact RTS returns to the second CALL at `0x1c47d4` after 5,361,146 SHARC instructions. [VM execution coverage](coverage.txt)

The second CALL executes the original PMCTL1 write, eight DAG modifier assignments and thirteen read/modify/write groups across the DAI, DPI and PDAP devices. The firmware switches SPI from boot DMA to core receive and configures DAI pin and data routes, then writes SPORT control and DMA parameters. Transport 1 runs through PICR, the MODE1 bank transitions and IDP configuration in the normal ARM0 launch. It reaches the LIRPTL mask write at `0x1c5f1e` after 5,361,588 DSP instructions. [VM execution coverage](coverage.txt)

Isolated replays use the two original OS SPI streams with supplied timing. They compare the 384 DMA vector words for each DSP and 51,755 SRAM cells from 599 ordinary records on transport 1 and 51,869 cells from 607 records on transport 0. They check the tagged P1I return above the deferred loop frame, the PM store that overwrites the loop endpoint, and the restored SPI vector after the second pass. Each replay also verifies the six VISA clock waits, the settled PMCTL divider, the empty stack after RTS, the second CALL frame and the PMCTL1 and DAG setup. [VM execution coverage](coverage.txt)

The startup profile uses ARM base cycles for the shared timeline. It models one ARM cycle per nominal DSP core cycle, eight per DSP input clock during PLL bypass, and a three-cycle interval between eligible SPI DMA grants. These are VM timing inputs to the startup regression. [SHARC startup adapter](../src/vi/dsp/sharc_startup.cpp) · [MCU board I/O](../src/vi/board/mcu_startup_io.cpp)

Keep the single-owner board schedule as the exact reference. Map processor clocks and host input onto one emulated timeline. Order simultaneous events deterministically and retire a guest action once before publishing its effects. An unresolved input or failed publication retains the affected event at its boundary. Restore the processor, device and input states at the same frontier when replaying. Per-source sequence and reset state must prevent stale events or acknowledgements from affecting a later dispatch. [Board scheduler](board-scheduler.txt)

Blofeld's current `Coupling` and `PeerPort` provide the reference for a future split across host threads. The producer publishes a timestamped prefix of completed effects. The receiver advances only through the available frontier and samples changes at their guest time. Generation-tagged interrupt acknowledgements guard new events against old acknowledgements. Bounded queues preserve backpressure. Apply these contracts to the Lead A1's two SHARC paths with their own SPI, DMA and GPIO/FLAG behavior. [Blofeld coupling](https://github.com/Weichwolf/blofeld-emu/blob/3317ffa3e7ce77ffafc198466adc6e056aa23306/src/vi/io/coupling.cpp) · [Blofeld peer port](https://github.com/Weichwolf/blofeld-emu/blob/3317ffa3e7ce77ffafc198466adc6e056aa23306/src/vi/io/peer_port.hpp)

## Preparation and runtime cost

The SHARC startup adapter binds separate prepared images for the boot kernel, loader setup, record handling, finalizer and restored arithmetic loop. It checks the live P1I vector against the prepared word after DMA and executes the retained delay slot from the earlier image. After RTI it prepares the restored loop from executable SRAM with the live LADDR condition, MODE1 and effective SYSCTL width. The chosen VM response completes the conflicting fetch after the parallel PM write. The next pass uses the replacement word read from SRAM, and the core retains the buffered loop tail across the new binding. The delayed SYSCTL change takes effect through the following real instruction. [SHARC startup adapter](../src/vi/dsp/sharc_startup.cpp) · [Deferred memory response reference](sharc-fetch-memory.txt)

At the native-to-VISA jump the adapter reads the jump and the short-word code from executable SRAM. The prepared image binds the native instruction and the VISA parcels as separate executable views. The core selects the instruction set from the branch target and preserves the short-word return PC across the clock routine. The VM clock device receives the routine's original PMCTL accesses. [SHARC startup adapter](../src/vi/dsp/sharc_startup.cpp) · [Original clock routine reference](sharc-visa-execution.txt)

The application stage binds PMCTL1, routing registers, IDP/PDAP, SPORT 0 through 3, PICR and PCG through the control-register bridge. It moves SPI to the same posted bridge while retaining the receiver, registers and DMA cursor used by the boot loader. The prepared SHARC image provides the absolute DM addresses and directions. The board issues matching transfers for mapped devices and holds the guest PC while a read drains prior writes and awaits its response. The startup profile supplies five CCLKs for posted writes and eight CCLKs for reads once they start. The owner advances PCLK once per two CCLKs and ages existing effects before delivering writes. Each DSP has its own bridge, clock gates, routes and pending effects. SPORT samples controls from actual wire-clock events. [Application I/O](../src/vi/dsp/board/sharc_application_io.cpp) · [IOP bridge](sharc-iop-bridge.txt) · [SPORT](sharc-sport.txt)

The application initializer temporarily switches MODE1 register banks and restores the saved mode. At each successor, the VM prepares the live short-word code for the architectural mode reported by that DSP. The core preserves processor state and the pending mode-effect clock across the binding. [SHARC startup adapter](../src/vi/dsp/sharc_startup.cpp) · [MODE1 timing reference](sharc-mode-holds.txt)

Use the current Blofeld preparation pattern for persistent reuse across launches. Measure profile assembly, guest IR lowering, final optimization and linking, and runtime binding separately. Store validated semantic images and relocatable native objects separately, keyed by the firmware, layout, core/compiler, target and binding identities that affect them. Recheck uploaded executable bytes before binding a cached variant. [Preparation and cache issue](https://github.com/Weichwolf/lead-a1-emu/issues/6) · [Blofeld preparation](https://github.com/Weichwolf/blofeld-emu/blob/3317ffa3e7ce77ffafc198466adc6e056aa23306/doc/architecture.md) · [Blofeld native cache](https://github.com/Weichwolf/blofeld-emu/blob/3317ffa3e7ce77ffafc198466adc6e056aa23306/src/host/aot/cache.cpp)

Use guest traces to choose optimizations. For a stable status poll, batch only reads whose values and effects the device can attest up to the next visible event. Keep memory mapping priority, instruction and cycle counts, and the exact fault path. Coalesce unchanged signal publications only while the change has no guest-visible effect. Reuse stable memory views and reserve optional worker execution for independent work with a measured benefit. Validate worker results and publish effects in guest order before the audio or device deadline. The owner can execute the exact path when a result is late or invalid. [Blofeld settled polling](https://github.com/Weichwolf/blofeld-emu/pull/137) · [Blofeld worker batching](https://github.com/Weichwolf/blofeld-emu/pull/136) · [Blofeld worker deadlines](https://github.com/Weichwolf/blofeld-emu/pull/135)

The host audio clock paces live output. Use bounded MIDI and PCM buffers across the callback boundary. Keep callbacks free of allocation, blocking and exceptions. Offline rendering replays the admitted MIDI timeline and compares PCM samples and their emulated timestamps with live output. Measure startup, active throughput, buffer margin, post-tail idle and retrigger separately. [PCM integration](https://github.com/Weichwolf/lead-a1-emu/issues/8) · [Performance qualification](https://github.com/Weichwolf/lead-a1-emu/issues/14) · [Blofeld latency measurement](https://github.com/Weichwolf/blofeld-emu/pull/139)
