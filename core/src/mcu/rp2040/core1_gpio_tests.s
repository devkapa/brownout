@ PICO2C item 1 (blocker 69): the core-1 GPIO interrupt image of
@ core1_tests.rs (IMAGE_GPIO), loaded at 0x20004000, core 0 at c_start,
@ core 0's VTOR 0x20004400 (IO_IRQ_BANK0 there stops at bkpt #3).
@ Assemble: arm-none-eabi-as -mcpu=cortex-m0plus -mthumb core1_gpio_tests.s -o g.o
@           arm-none-eabi-ld -Ttext=0x20004000 g.o -o g.elf
@           arm-none-eabi-objcopy -O binary g.elf g.bin
@ RP2040 Datasheet: IO_BANK0 PROC1_INTE0 at 0x130, PROC1_INTS0 at 0x150
@ (Table 284 p.239; Table 303 p.256: GPIOn bits 4n..4n+3 are LEVEL_LOW,
@ LEVEL_HIGH, EDGE_LOW, EDGE_HIGH); INTR0 at 0xf0, edge bits clear on a 1.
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
        .equ IO, 0x40014000
        .text
@ ---- core 0: launch core 1 at c1_c, enable IO_IRQ_BANK0 on its own NVIC
@ (PROC0_INTE stays 0, so it must never fire here), then sleep.
c_start:
        ldr r4, =SIO
        ldr r0, =0x40014014         @ GPIO2_CTRL: FUNCSEL 5, the SIO
        movs r1, #5
        str r1, [r0]
c_boot: ldr r1, [r4, #ST]           @ core 1's ROM is up: its power-on 0
        lsrs r1, r1, #1
        bcc c_boot
        ldr r0, [r4, #RD]
        adr r5, table_c
        bl launch
        ldr r0, =0xe000e100         @ core 0's NVIC ISER: IRQ 13
        ldr r1, =(1 << 13)
        str r1, [r0]
        cpsie i
c_wfi:  wfi
        b c_wfi
c0_irq: bkpt #3

@ ---- the datasheet 2.8.2 launch, as core1_tests.s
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
        lsrs r1, r1, #2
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

@ ---- core 1: GP5 rising edge on PROC1_INTE0 (bit 23), IRQ 13 on, WFI
c1_c:   ldr r4, =SIO
        ldr r3, =(1 << 2)
        str r3, [r4, #OE_SET]
        ldr r0, =0x4001c018         @ PADS_BANK0 GPIO5: IE, PDE, SCHMITT,
        movs r1, #0x56              @ 4 mA (the port's pad resets with IE 0)
        str r1, [r0]
        ldr r0, =(IO + 0x130)       @ PROC1_INTE0
        ldr r1, =(1 << 23)
        str r1, [r0]
        ldr r0, =0xe000e100         @ core 1's NVIC ISER: IRQ 13
        ldr r1, =(1 << 13)
        str r1, [r0]
        cpsie i
c1_wfi: wfi
        b c1_wfi
@ core 1's IO_IRQ_BANK0 handler: toggle GP2 first (the timed edge), then
@ CPUID, PROC1_INTS0 and PROC0_INTS0 to RESULT+0x14..0x1c, acknowledge
@ the edge in INTR0, count the entries at RESULT+0x20.
c1_gpio: ldr r3, =(1 << 2)
        ldr r4, =SIO
        str r3, [r4, #OUT_XOR]
        ldr r7, =RESULT
        ldr r0, [r4, #0]
        str r0, [r7, #0x14]
        ldr r2, =(IO + 0x150)       @ PROC1_INTS0
        ldr r0, [r2]
        str r0, [r7, #0x18]
        ldr r2, =(IO + 0x120)       @ PROC0_INTS0
        ldr r0, [r2]
        str r0, [r7, #0x1c]
        ldr r2, =(IO + 0xf0)        @ INTR0: clear GP5's EDGE_HIGH
        ldr r1, =(1 << 23)
        str r1, [r2]
        ldr r0, [r7, #0x20]
        adds r0, #1
        str r0, [r7, #0x20]
        bx lr

        .align 2
table_c: .word 0, 0, 1, vec1, 0x20041000, c1_c + 1
        .ltorg
@ core 0's vector table (0x20004400): IRQ 13 is entry 29
        .org 0x400
vec0:   .word 0x20040000, c_start + 1
        .org 0x400 + 29 * 4
        .word c0_irq + 1
@ core 1's vector table (0x20004500)
        .org 0x500
vec1:   .word 0x20041000, c1_c + 1
        .org 0x500 + 29 * 4
        .word c1_gpio + 1
