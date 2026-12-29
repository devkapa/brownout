@ PICO2C (blocker 69): the core-1 test images of core1_tests.rs, loaded at
@ 0x20001000 (core 0 starts at a_start or b_start, VTOR 0x20000000).
@ (IMAGE_XIP: the same linked at 0x10000000, -Ttext=0x10000000.)
@ Assemble: arm-none-eabi-as -mcpu=cortex-m0plus -mthumb core1_tests.s -o t.o
@           arm-none-eabi-ld -Ttext=0x20001000 t.o -o t.elf
@           arm-none-eabi-objcopy -O binary t.elf t.bin
@ The words are the IMAGE const in core1_tests.rs.
        .syntax unified
        .cpu cortex-m0plus
        .thumb
        .equ SIO, 0xd0000000
        .equ RESULT, 0x20003000
        .equ ST, 0x50
        .equ WR, 0x54
        .equ RD, 0x58
        .equ OUT_XOR, 0x1c
        .equ OE_SET, 0x24
        .text
@ ---- program A: launch, then exchange N=1..4 with core 1's IRQ 16 handler
a_start:
        ldr r4, =SIO
        ldr r7, =RESULT
        ldr r0, =0x40014014         @ GPIO2_CTRL, then GPIO3_CTRL: FUNCSEL
        movs r1, #5                 @ 5, the SIO (IO_BANK0, Table 283)
        str r1, [r0]
        str r1, [r0, #8]
        ldr r0, [r4, #0]            @ CPUID (0)
        str r0, [r7, #4]
a_boot: ldr r1, [r4, #ST]           @ the 0 core 1's ROM pushed at boot
        lsrs r1, r1, #1
        bcc a_boot
        ldr r0, [r4, #RD]
        str r0, [r7, #0]
        adr r5, table_a
        bl launch
        ldr r3, =(1 << 3)
        str r3, [r4, #OE_SET]
        movs r6, #1
a_xch:  str r6, [r4, #WR]
        sev
a_pop:  ldr r1, [r4, #ST]
        lsrs r1, r1, #1
        bcs a_got
        wfe
        b a_pop
a_got:  ldr r1, [r4, #RD]
        adds r2, r6, #1
        cmp r1, r2
        bne fail
        str r3, [r4, #OUT_XOR]
        adds r6, #1
        cmp r6, #5
        bne a_xch
        str r3, [r4, #OUT_XOR]      @ GP3 ends high (the engine test reads it)
        bkpt #1
fail:   bkpt #2
@ ---- an idle core 0 (the FIFO tests drive the SIO from the test)
spin:   b spin

@ ---- program B: launch, then both cores toggle a pin in the same loop
b_start:
        ldr r4, =SIO
        ldr r0, =0x40014014         @ GPIO2_CTRL, then GPIO3_CTRL: FUNCSEL
        movs r1, #5                 @ 5, the SIO (IO_BANK0, Table 283)
        str r1, [r0]
        str r1, [r0, #8]
b_boot: ldr r1, [r4, #ST]           @ core 1's ROM is up: its power-on 0
        lsrs r1, r1, #1             @ (core 0 starts at once here, not
        bcc b_boot                  @ after its own ROM as on the chip)
        adr r5, table_b
        bl launch
        ldr r3, =(1 << 3)
        str r3, [r4, #OE_SET]
b_loop: str r3, [r4, #OUT_XOR]
        b b_loop

@ ---- the datasheet 2.8.2 launch (pico-sdk multicore_launch_core1_raw):
@ r4 = SIO, r5 = the table 0, 0, 1, VTOR, SP, entry. A wrong echo starts
@ the sequence over, as the datasheet's code does (core 1's power-on 0 can
@ still be on its way when core 0 starts here).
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
        bx lr

@ ---- core 1, program A: CPUID to RESULT+8, IRQ 16 on, sleep in WFI
c1_a:   ldr r4, =SIO
        ldr r7, =RESULT
        ldr r0, [r4, #0]
        str r0, [r7, #8]
        ldr r3, =(1 << 2)
        str r3, [r4, #OE_SET]
        str r0, [r4, #ST]           @ clear ROE/WOF first (pico-sdk
                                    @ multicore_fifo_clear_irq): the ROM's
                                    @ drain read an empty FIFO
        ldr r0, =0xe000e100         @ NVIC ISER
        ldr r1, =(1 << 16)
        str r1, [r0]
        cpsie i
c1_wfi: wfi
        b c1_wfi
@ core 1's SIO_IRQ_PROC1 handler: pop N, push N + 1, SEV, toggle GP2
c1_irq: ldr r4, =SIO
        ldr r0, [r4, #RD]
        adds r0, #1
        str r0, [r4, #WR]
        sev
        movs r3, #4
        str r3, [r4, #OUT_XOR]
        bx lr

@ ---- core 1, program B: toggle GP2 in program B's loop
c1_b:   ldr r4, =SIO
        ldr r3, =(1 << 2)
        str r3, [r4, #OE_SET]
c1_loop: str r3, [r4, #OUT_XOR]
        b c1_loop

        .align 2
table_a: .word 0, 0, 1, vec1, 0x20041000, c1_a + 1
table_b: .word 0, 0, 1, vec1, 0x20041000, c1_b + 1
        .ltorg
@ core 1's vector table (VTOR must be 256-byte aligned): IRQ 16 is entry 32
        .org 0x400
vec1:   .word 0x20041000, c1_a + 1
        .org 0x400 + 32 * 4
        .word c1_irq + 1
