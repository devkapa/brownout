@ PICO2C-G (blocker 74): the flash image of reset_tests.rs's engine tests
@ (the host's reset of a Pico), run from the XIP base 0x10000000.
@ Assemble: arm-none-eabi-as -mcpu=cortex-m0plus -mthumb reset_flash_tests.s -o t.o
@           arm-none-eabi-ld -Ttext=0x10000000 t.o -o t.elf
@           arm-none-eabi-objcopy -O binary t.elf t.bin
@ The words are the FLASH const in reset_tests.rs.
@
@ Each boot of core 0: counts itself in SRAM (VARS), waits for core 1's
@ boot ROM to push its 0 (so core 0 runs on only once core 1 has booted),
@ then drives GP0-GP7 with what it found:
@   GP0-2  the boot count, low 3 bits (SRAM kept across the reset)
@   GP3    boot2 is in SRAM5 at 0x20041f00 (the ROM's flash boot path)
@   GP4    watchdog REASON TIMER, GP5 REASON FORCE
@   GP6    SCRATCH0 still holds the 0x1234 the previous boot wrote
@   GP7    1 (driven at all)
@ and writes SCRATCH0 = 0x1234 and the watchdog-boot vector back to start
@ (scratch4-7), which a reset that keeps scratch would take.
        .syntax unified
        .cpu cortex-m0plus
        .thumb
        .equ SIO, 0xd0000000
        .equ VARS, 0x20003000
        .equ WD, 0x40058000
        .equ IO, 0x40014004
        .text
start:
        ldr r7, =VARS
        ldr r0, [r7]
        adds r0, #1
        str r0, [r7]
        movs r2, #7
        ands r2, r0
        ldr r5, =WD
        ldr r1, [r5, #8]            @ REASON
        movs r3, #3
        ands r1, r3
        lsls r1, r1, #4
        orrs r2, r1
        ldr r3, =0x20041f00
        ldr r3, [r3]
        ldr r1, =start
        ldr r1, [r1]
        cmp r3, r1
        bne no_boot2
        movs r1, #8
        orrs r2, r1
no_boot2:
        ldr r1, [r5, #0x0c]         @ SCRATCH0
        ldr r3, =0x1234
        cmp r1, r3
        bne no_scratch
        movs r1, #64
        orrs r2, r1
no_scratch:
        str r3, [r5, #0x0c]
        ldr r1, =0xb007c0d3
        str r1, [r5, #0x1c]         @ SCRATCH4
        ldr r3, =start + 1
        rsbs r4, r1, #0
        eors r4, r3
        str r4, [r5, #0x20]         @ SCRATCH5
        ldr r1, =0x20041000
        str r1, [r5, #0x24]         @ SCRATCH6
        str r3, [r5, #0x28]         @ SCRATCH7
        movs r1, #128
        orrs r2, r1
        ldr r4, =SIO
c1_up:  ldr r1, [r4, #0x50]         @ FIFO_ST VLD: core 1's ROM 0
        lsrs r1, r1, #1
        bcc c1_up
        ldr r1, [r4, #0x58]
        ldr r0, =IO                 @ GP0-7 FUNCSEL 5, the SIO
        movs r1, #5
        movs r3, #8
funcsel:
        str r1, [r0]
        adds r0, #8
        subs r3, #1
        bne funcsel
        str r2, [r4, #0x10]         @ GPIO_OUT
        movs r1, #0xff
        str r1, [r4, #0x24]         @ GPIO_OE_SET
spin:   b spin
        .ltorg
