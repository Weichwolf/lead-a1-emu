/* SPDX-License-Identifier: GPL-3.0-only */
.syntax unified
.cpu arm926ej-s
.arm
.text
.macro read_word
    adr lr, .Lreturn\@
    b transfer
.Lreturn\@:
.endm

    ldr r1, =0x01c14020       @ AM1705 SYSCFG BOOTCFG.
    ldr r1, [r1]
    and r1, r1, #0x87        @ SPRABA4C Table 6 uses BOOT[7] and BOOT[2:0].
    ldr r12, =0x01c14000
    ldr r2, =0x83e70b13
    str r2, [r12, #0x38]     @ KICK0
    ldr r2, =0x95a4f1e0
    str r2, [r12, #0x3c]     @ KICK1
    cmp r1, #5
    beq spi0
    cmp r1, #6
    bne unsupported_mode
    ldr r2, =0x00000111      @ SPI1 CLK, SIMO, SOMI.
    str r2, [r12, #0x140]
    mov r2, #1
    str r2, [r12, #0x144]    @ SPI1 CS0.
    ldr r9, =0x01e27000      @ PSC1, module 10.
    mov r10, #40
    ldr r0, =0x01e12000
    b configure
spi0:
    ldr r2, =0x10111000      @ SPI0 CS0, CLK, SIMO, SOMI.
    str r2, [r12, #0x13c]
    ldr r9, =0x01c10000      @ PSC0, module 4.
    mov r10, #16
    ldr r0, =0x01c41000
configure:
    add r2, r9, r10
    mov r1, #3
    str r1, [r2, #0xa00]     @ MDCTL.NEXT=Enable.
    ldr r1, [r9, #0x120]     @ Reference read-modify-write used by the OS helper.
    orr r1, r1, #1
    str r1, [r9, #0x120]     @ PTCMD.GO[0].
psc_wait:
    ldr r1, [r9, #0x128]     @ PTSTAT.GOSTAT[0].
    tst r1, #1
    bne psc_wait
    ldr r1, [r2, #0x800]     @ MDSTAT.STATE.
    and r1, r1, #0x3f
    cmp r1, #3
    bne unsupported_mode
    mov r1, #1
    str r1, [r0]             @ SPIGCR0 release
    ldr r1, =0xe01
    str r1, [r0, #0x14]      @ SPI function pins, including CS0
    ldr r1, =0x00010210
    str r1, [r0, #0x50]      @ 16-bit words, rising edge capture
    ldr r1, =0x01000003
    str r1, [r0, #4]         @ Enable master
    ldr r1, =0x1002
    strh r1, [r0, #0x3e]     @ Program control without transmitting
    ldr r6, =0x10020000      @ Hold active-low CS0 between words
    ldr r2, =0xffff000c      @ Owned vector fixture provides READ and high address bits.
    ldr r2, [r2]
    orr r2, r2, r6
    read_word
    ldr r2, =0xffff0008       @ Owned vector fixture provides low address bits.
    ldr r2, [r2]
    orr r2, r2, r6
    read_word
    adr r7, destinations
    mov r8, #3
next_section:
    ldr r4, [r7], #4
    mov r5, #2
next_word:
    mov r2, r6
    cmp r8, #1
    cmpeq r5, #1
    biceq r2, r2, #0x10000000 @ Release CS0 after the last data word
    read_word
    strb r3, [r4, #1]
    mov r3, r3, lsr #8
    strb r3, [r4], #2
    subs r5, r5, #1
    bne next_word
    subs r8, r8, #1
    bne next_section
    ldr r0, =0xffff0020
    bx r0

transfer:
    str r2, [r0, #0x3c]      @ SPIDAT1
wait_word:
    ldr r3, [r0, #0x40]      @ SPIBUF
    tst r3, #0x80000000
    bne wait_word
    bx lr

unsupported_mode:
    b unsupported_mode

destinations:
    .word 0xffff0020, 0x80000000, 0xc0000000
.ltorg
