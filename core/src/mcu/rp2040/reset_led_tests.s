@ PICO2C-H part 2 (blocker 74): the flash image of reset_tests.rs's
@ `the_hosts_upload_leaves_the_pico_in_bootsel_until_the_watchdog_runs_out`,
@ run from the XIP base 0x10000000. Each boot drives GP25 (the Pico's LED)
@ high and spins.
@ Assemble: arm-none-eabi-as -mcpu=cortex-m0plus -mthumb reset_led_tests.s -o t.o
@           arm-none-eabi-ld -Ttext=0x10000000 t.o -o t.elf
@           arm-none-eabi-objcopy -O binary t.elf t.bin
@ The words are the LED_FLASH const in reset_tests.rs.
        .syntax unified
        .cpu cortex-m0plus
        .thumb
        .equ SIO, 0xd0000000
        .equ GP25_CTRL, 0x400140cc
        .text
start:
        ldr r0, =GP25_CTRL
        movs r1, #5                 @ FUNCSEL 5, the SIO
        str r1, [r0]
        ldr r0, =SIO
        ldr r1, =1 << 25
        str r1, [r0, #0x14]         @ GPIO_OUT_SET
        str r1, [r0, #0x24]         @ GPIO_OE_SET: GP25 driven high here
spin:   b spin
        .ltorg
