@echo off
rem Rebuild after changing LED_PIN in blink.c (needs arm-none-eabi-gcc in PATH,
rem the same toolchain the main CMake project uses).
arm-none-eabi-gcc -mcpu=cortex-m4 -mthumb -O1 -ffreestanding -nostdlib -T blink.ld blink.c -o blink.elf || exit /b 1
arm-none-eabi-objcopy -O binary blink.elf blink.bin
echo Built blink.elf / blink.bin
