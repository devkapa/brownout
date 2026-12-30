@ PICO2C-H part 1 (blocker 74): the flash image of reset_tests.rs's
@ `the_hosts_reset_keeps_sram_as_at_its_instant`, run from the XIP base
@ 0x10000000 (and, after a reset, as boot2 from SRAM5).
@ Assemble: arm-none-eabi-as -mcpu=cortex-m0plus -mthumb reset_sram_tests.s -o t.o
@           arm-none-eabi-ld -Ttext=0x10000000 t.o -o t.elf
@           arm-none-eabi-objcopy -O binary t.elf t.bin
@ The words are the SRAM_FLASH const in reset_tests.rs.
@
@ Each boot of core 0: SEEN = COUNT (what SRAM held when it started),
@ BOOTS += 1, then COUNT += 1 every 5 + 3 * DELAY cycles, for ever:
@ adds 1, str 2, movs 1, DELAY x (subs 1 + bne 2) less 1 for the last
@ bne, b 2 (ARMv6-M cycle counts, the model charges no wait states).
        .syntax unified
        .cpu cortex-m0plus
        .thumb
        .equ VARS, 0x20003000
        .equ DELAY, 200
        .text
start:
        ldr r7, =VARS
        ldr r0, [r7]                @ COUNT
        str r0, [r7, #4]            @ SEEN
        ldr r1, [r7, #8]
        adds r1, #1
        str r1, [r7, #8]            @ BOOTS
count:  adds r0, #1
        str r0, [r7]
        movs r2, #DELAY
delay:  subs r2, #1
        bne delay
        b count
        .ltorg
