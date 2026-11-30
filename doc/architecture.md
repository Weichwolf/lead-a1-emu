# Lead A1 firmware VM architecture

The VM stages the pinned Nord Lead A1 OS 1.36 and enters the original ARM0 code. One ARM926 and two independent ADSP-21489 cores execute the original programs. The board supplies the hardware-visible services that those programs use. The A1R is the first behavior reference. Physical boot ROM sequencing and board reconstruction are optional reference work. [Acceptance objective](objective.txt) · [Current coverage](coverage.txt)

## Ownership

| Component | Responsibility |
| --- | --- |
| `src/app` | Load the verified firmware profile, orchestrate preparation and start the VM, and connect runtime and user-facing services. |
| `src/vi` | Own board RAM, each DSP's memory and SPI receiver, logical wiring, interrupts, peripheral clocks, scheduling and original PCM production. |
| `src/host` | Link native images, manage host artifacts and transport timestamped MIDI and PCM. |
| `armv5::core` and `sharc::core` | Own generic decoding, lowering, execution and architectural processor state. |

The board binds reviewed, pinned core revisions through their public interfaces. It supplies original code spans, variants and memory layouts. Core changes are developed in the respective repositories. The two SHARCs have separate memory, reset, interrupt and continuation state even when they execute identical prepared code.

## Processor communication

```mermaid
flowchart LR
    ARM[Original ARM firmware]
    Board[Lead A1 board scheduler and devices]
    DSP0[Original SHARC transport 0]
    DSP1[Original SHARC transport 1]
    MIDI[Host MIDI] --> ARM
    ARM <-->|SPI and GPIO| Board
    Board <-->|SPI, DMA, IRQ and FLAG| DSP0
    Board <-->|SPI, DMA, IRQ and FLAG| DSP1
    DSP0 <-->|Firmware serial links| DSP1
    Board --> PCM[Firmware PCM and host audio]
```

The normal startup uses the ARM's original SPI writes and GPIO chip selects. The shared SPI path directs traffic to the selected receiver. Each receiver owns its DMA cursor, memory grants and completion state. The board delivers the boot interrupt after the last DMA write commits. Readiness and release travel through the GPIO/FLAG links. The receiver observes the committed direction and level on its sampling boundary. Preserve known low, high impedance and unknown as distinct states. Explicit VM pulls and initial levels are profile inputs and remain subject to original execution tests. [Processor links](processor-links.txt) · [SPI slave boot](spi-slave-boot.txt)

The normal application has verified this path through transport 1's first 384-word DMA transfer, boot interrupt, original RTI and clock routine. The verified run stops at SHARC word PC `0x8c0b2` while the ARM polls GPIO readiness. An independent original-code replay identifies the next steps. The kernel selects FLAG0 as an input and FLAG1 as an output, clears four SRAM ranges, then raises FLAG1. The VM follows the software-derived handshake routes. GPIO bank 3 pins 0 and 1 carry release and status for transport 0, and pins 2 and 3 carry the same signals for transport 1. [VM execution coverage](coverage.txt) · [Original RAM clear loops](sharc-data.txt) · [Processor links](processor-links.txt)

Bind the kernel's normal-word RAM accesses and SPI DMA to the same physical cells. Keep the prepared instruction image associated with its live executable bytes. A write that changes those bytes requires a declared replacement before execution can continue. Sample the MCU's release at the DSP boundary and publish effective FLAG1 after the core's register effect becomes visible. Direction, the output latch and the pad sample have independent lifetimes. [SHARC memory views](sharc.txt) · [SHARC FLAG semantics](sharc-flags.txt)

Keep the single-owner board schedule as the exact reference. Map processor clocks and host input onto one emulated timeline. Order simultaneous events deterministically and retire a guest action once before publishing its effects. An unresolved input or failed publication retains the affected event at its boundary. Restore the processor, device and input states at the same frontier when replaying. Per-source sequence and reset state must prevent stale events or acknowledgements from affecting a later dispatch. [Board scheduler](board-scheduler.txt)

Blofeld's current `Coupling` and `PeerPort` provide the reference for a future split across host threads. The producer publishes a timestamped prefix of completed effects. The receiver advances only through the available frontier and samples changes at their guest time. Generation-tagged interrupt acknowledgements guard new events against old acknowledgements. Bounded queues preserve backpressure. Apply these contracts to the Lead A1's two SHARC paths with their own SPI, DMA and GPIO/FLAG behavior. [Blofeld coupling](https://github.com/Weichwolf/blofeld-emu/blob/3317ffa3e7ce77ffafc198466adc6e056aa23306/src/vi/io/coupling.cpp) · [Blofeld peer port](https://github.com/Weichwolf/blofeld-emu/blob/3317ffa3e7ce77ffafc198466adc6e056aa23306/src/vi/io/peer_port.hpp)

## Preparation and runtime cost

Use the current Blofeld preparation pattern for the Lead A1 profile. Stage verified originals and declare entry points, layouts and firmware-selected code variants. Keep profile assembly, guest IR lowering, final optimization and linking, and runtime binding measurable. Store validated semantic images and relocatable native objects separately, keyed by the firmware, layout, core/compiler, target and binding identities that affect them. Reuse validated artifacts for repeated startup and loader transitions. Recheck uploaded executable bytes before binding their prepared variants. [Preparation and cache issue](https://github.com/Weichwolf/lead-a1-emu/issues/6) · [Blofeld preparation](https://github.com/Weichwolf/blofeld-emu/blob/3317ffa3e7ce77ffafc198466adc6e056aa23306/doc/architecture.md) · [Blofeld native cache](https://github.com/Weichwolf/blofeld-emu/blob/3317ffa3e7ce77ffafc198466adc6e056aa23306/src/host/aot/cache.cpp)

Use guest traces to choose optimizations. For a stable status poll, batch only reads whose values and effects the device can attest up to the next visible event. Keep memory mapping priority, instruction and cycle counts, and the exact fault path. Coalesce unchanged signal publications only while the change has no guest-visible effect. Reuse stable memory views and reserve optional worker execution for independent work with a measured benefit. Validate worker results and publish effects in guest order before the audio or device deadline. The owner can execute the exact path when a result is late or invalid. [Blofeld settled polling](https://github.com/Weichwolf/blofeld-emu/pull/137) · [Blofeld worker batching](https://github.com/Weichwolf/blofeld-emu/pull/136) · [Blofeld worker deadlines](https://github.com/Weichwolf/blofeld-emu/pull/135)

The host audio clock paces live output. Use bounded MIDI and PCM buffers across the callback boundary. Keep callbacks free of allocation, blocking and exceptions. Offline rendering replays the admitted MIDI timeline and compares PCM samples and their emulated timestamps with live output. Measure startup, active throughput, buffer margin, post-tail idle and retrigger separately. [PCM integration](https://github.com/Weichwolf/lead-a1-emu/issues/8) · [Performance qualification](https://github.com/Weichwolf/lead-a1-emu/issues/14) · [Blofeld latency measurement](https://github.com/Weichwolf/blofeld-emu/pull/139)
