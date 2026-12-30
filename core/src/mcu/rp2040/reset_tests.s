@ PICO2C-G (blocker 74): the reset test image of reset_tests.rs, loaded at
@ 0x20001000 (core 0 starts at start, VTOR 0x20000000).
@ Assemble: arm-none-eabi-as -mcpu=cortex-m0plus -mthumb reset_tests.s -o t.o
@           arm-none-eabi-ld -Ttext=0x20001000 t.o -o t.elf
@           arm-none-eabi-objcopy -O binary t.elf t.bin
@ The words are the IMAGE const in reset_tests.rs.
@
@ SRAM at VARS: +0 core 0's boot count, +4 core 1's loop count, +8 core 1
@ has written AIRCR, +0xc core 0's idle count; the test sets +0x10 MODE and
@ +0x14 the AIRCR value written.
@ MODE 0: core 0 writes AIRCR on its first boot (no core 1 launched).
@ MODE 1: core 0 launches core 1, then writes AIRCR on its first boot.
@ MODE 2: core 0 launches core 1; core 1 writes AIRCR once.
@ Every boot of core 0 sets the watchdog-boot vector (scratch4-7) back to
@ start, so the boot ROM's choice (2.8.1.1 p.131) brings it back here.
        .syntax unified
        .cpu cortex-m0plus
        .thumb
        .equ SIO, 0xd0000000
        .equ VARS, 0x20003000
        .equ AIRCR, 0xe000ed0c
        .equ WD, 0x40058000
        .equ ST, 0x50
        .equ WR, 0x54
        .equ RD, 0x58
        .text
start:
        ldr r7, =VARS
        ldr r0, [r7]
        adds r0, #1
        str r0, [r7]                @ boot count
        ldr r5, =WD
        ldr r1, =0xb007c0d3
        str r1, [r5, #0x1c]         @ SCRATCH4 = magic
        ldr r3, =start + 1
        rsbs r2, r1, #0
        eors r2, r3
        str r2, [r5, #0x20]         @ SCRATCH5 = entry ^ -magic
        ldr r1, =0x20008000
        str r1, [r5, #0x24]         @ SCRATCH6 = SP
        str r3, [r5, #0x28]         @ SCRATCH7 = entry
        cmp r0, #1
        bne idle
        ldr r6, [r7, #0x10]         @ MODE
        cmp r6, #0
        beq reset0
        ldr r4, =SIO
c0_boot: ldr r1, [r4, #ST]          @ core 1's ROM is up: its power-on 0
        lsrs r1, r1, #1
        bcc c0_boot
        ldr r1, [r4, #RD]
        adr r5, table
        bl launch
        cmp r6, #2
        beq idle
reset0: ldr r1, [r7, #0x14]
        ldr r0, =AIRCR
        str r1, [r0]
idle:   ldr r0, [r7, #0xc]
        adds r0, #1
        str r0, [r7, #0xc]
        b idle

@ ---- the datasheet 2.8.2 launch, as core1_tests.s: r4 = SIO, r5 = table
launch: mov r3, r5
l_rst:  mov r5, r3
        movs r6, #6
l_word: ldr r0, [r5]
        cmp r0, #0
        bne l_push
l_drn:  ldr r1, [r4, #ST]
        lsrs r1, r1, #1
        bcc l_sev
        ldr r1, [r4, #RD]
        b l_drn
l_sev:  sev
l_push: ldr r1, [r4, #ST]
        lsrs r1, r1, #2             @ RDY
        bcc l_push
        str r0, [r4, #WR]
        sev
l_pop:  ldr r1, [r4, #ST]
        lsrs r1, r1, #1
        bcs l_got
        wfe
        b l_pop
l_got:  ldr r1, [r4, #RD]
        cmp r1, r0
        bne l_rst
        adds r5, #4
        subs r6, #1
        bne l_word
        ldr r7, =VARS               @ launch used r6: MODE again
        ldr r6, [r7, #0x10]
        bx lr

@ ---- core 1: in MODE 2 write AIRCR once, then count for ever
c1:     ldr r7, =VARS
        ldr r6, [r7, #0x10]
        cmp r6, #2
        bne c1_loop
        ldr r0, [r7, #8]
        cmp r0, #0
        bne c1_loop
        movs r0, #1
        str r0, [r7, #8]
        ldr r1, [r7, #0x14]
        ldr r0, =AIRCR
        str r1, [r0]
c1_loop: ldr r0, [r7, #4]
        adds r0, #1
        str r0, [r7, #4]
        b c1_loop

        .align 2
table:  .word 0, 0, 1, 0x20000000, 0x20041000, c1 + 1
        .ltorg
