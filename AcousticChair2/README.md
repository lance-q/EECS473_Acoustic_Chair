# Acoustic Chair firmware

The firmware starts with all configured DAC outputs at code zero (OFF). There is
no automatic demo playback. `main()` initializes the hardware and repeatedly calls
`LaptopSerial_Poll()` to handle commands from the laptop. Timer and I2C DMA
interrupts generate the waveforms independently.

## Select the number of transducers

TODO when the transducer count changes: update this single firmware setting in
[hw/inc/transducer_config.h](hw/inc/transducer_config.h):

```c
#define TRANSDUCER_COUNT 4U
```

Rebuild and flash after changing it. Channel IDs run from `0` through
`TRANSDUCER_COUNT - 1`. State storage, loops, command validation, DAC selection,
and timer timing follow this setting automatically. Unused physical DAC outputs
are also initialized and kept at zero.

TODO when adding outputs beyond the connected DAC capacity: add the required
chips and configure their addresses/wiring as described below.

Each MCP4728 has four physical outputs. Add one chip per four transducers,
rounding up. Connect all chips to I2C1 (PB6 SCL / PB7 SDA) and the shared LDAC
signal (PA1). Chips must already have distinct, consecutive 7-bit addresses:

| Transducer IDs | DAC address | Physical outputs |
| --- | --- | --- |
| 0–3 | 0x60 | A–D |
| 4–7 | 0x61 | A–D |
| 8–11 | 0x62 | A–D |
| … | … | … |
| 28–31 | 0x67 | A–D |

Changing the macro selects the connected hardware; it does not program the chips'
I2C addresses. Missing configured chips cause initialization to fail, rather than
starting playback with a partially initialized array. This implementation supports
**1–32 transducers** on one bus. More outputs require additional buses or different
DAC hardware because the MCP4728 has three address bits. Shared LDAC lets all
chips apply a frame together after their sequential I2C transfers. See the
[Microchip MCP4728 datasheet](https://ww1.microchip.com/downloads/en/DeviceDoc/22187E.pdf)
for addressing, Fast Write, and LDAC behavior.

The existing bus cannot send an unlimited number of samples per second. The
sample interval scales automatically to allow 250 microseconds per DAC. Frequency
validation also adjusts to keep at least four samples per cycle, capped at 500 Hz:

| Transducer count | Sample rate, approximately | Maximum frequency |
| --- | --- | --- |
| 1–4 | 4000 Hz | 500 Hz |
| 5–8 | 2000 Hz | 500 Hz |
| 9–12 | 1333 Hz | 333 Hz |
| 29–32 | 500 Hz | 125 Hz |

This timing budget assumes the existing I2C configuration. Verify timing on the
physical array, especially with many simultaneous ramps. Duration and phase use
the timer's exact interval even when the reported integer sample rate is rounded
down. Initialization clears outputs in RAM; it does not change DAC EEPROM values
that may appear briefly before MCU initialization runs.

## Laptop commands

Use the board's USART2 virtual COM port at **115200 baud, 8N1**, without flow
control (PA2 TX / PA15 RX, as configured in `main.c`). Send uppercase ASCII
commands terminated by LF, CR, or CRLF. IDs and values are unsigned decimal
integers. The firmware implements the exact command strings from the supplied
`protocol.py`, including the `SerialWorker` shutdown command.

**GUI zone IDs start at 1; firmware channel IDs start at 0.** Zone 1 maps to DAC
channel 0, zone 2 to channel 1, and so on. This assumes one independently driven
DAC output per GUI zone, matching the original four-output firmware. The panel's
"3 transducers" label does not configure electrical grouping: if three transducers
share an amplifier/output, they receive the same waveform. If those three require
independent DAC outputs, the zone-to-output mapping must be changed to match that
wiring. `TRANSDUCER_COUNT` counts independently driven DAC outputs.

TODO when changing the number of GUI zones: update the zone widgets in the separate
laptop project and the validation in `protocol.py` (`set_zone()`,
`zone_command()`, and `start_all()`), and match its frequency range to `INFO`.

The supplied laptop code still restricts zones to `range(1, 5)` and creates
four-zone widgets. Raising the firmware count makes additional outputs available,
but accessing them from that GUI also requires extending its zone widgets and
Python validation. No laptop project is stored in this repository. Sensor
telemetry is not implemented here.

| Command | Meaning |
| --- | --- |
| `SET_ZONE,<zone>,<frequency_hz>,<amplitude_percent>` | Store settings without starting a stopped zone; update a running zone and restart its phase |
| `START,<zone>` | Start that zone continuously using its stored settings |
| `STOP,<zone>` | Stop that zone and retain its settings |
| `START_ALL,<zone>,<zone>,...` | Atomically start **only** the listed zones and stop every unlisted zone; list must be nonempty, valid, and contain no duplicates |
| `STOP_ALL` | Stop every output and retain settings |
| `INFO` | Reply `INFO,<count>,<sample_rate_hz>,<max_frequency_hz>,<max_amplitude_code>` |
| `STATUS,<zone>` | Reply `STATUS,<zone>,ON` or `STATUS,<zone>,OFF` |

For example, these are the strings emitted by the GUI when starting zone 1 at
50 Hz and 25 percent amplitude, followed by a stop:

```text
SET_ZONE,1,50,25
START,1
STOP_ALL
```

Stored settings default to 120 Hz (clamped to the supported frequency limit),
zero amplitude, continuous duration. All outputs start OFF. Amplitude percentages
0–100 map to DAC amplitude codes 0–2047, rounded to the nearest code. Playback is a
sine wave centered at DAC code 2048; stopped outputs use code zero. Consequently,
a **playing amplitude of zero is not OFF**: it holds the midpoint. Use `STOP` or
`STOP_ALL` to turn outputs OFF.

A stop takes effect when the next complete sample frame is latched; an in-flight
frame can finish first. `STATUS` reports the playback state, not measured hardware
voltage or a guarantee that the final zero frame has already arrived.

Actions reply `OK` when accepted or `ERR command` for invalid arguments. Invalid
commands leave settings and playback unchanged. Transport errors, overlong lines,
and invalid ASCII discard the damaged line; `ERR input` is sent when a line
terminator restores framing. Maximum command length is 127 bytes excluding the
terminator, sufficient for `START_ALL` with all 32 zone IDs. Keep batches small
and consume acknowledgments; the interrupt receive queue holds 255 bytes.

## Use the functions in your own main loop

The modules have separate responsibilities:

| Module | Responsibility |
| --- | --- |
| `transducer_config.h` | Transducer count and derived timing limits |
| `transducer_array.h/.c` | Playback, ramps, stopping, channel state, sample generation, and multi-DAC scheduling |
| `mcp4728.h/.c` | Four-output DAC encoding and I2C transfers |
| `laptop_commands.h/.c` | Validate and execute one text command; independent of serial transport |
| `laptop_serial.h/.c` | USART2 initialization, interrupt receive queue, line assembly, and replies |

After the CubeMX peripheral initialization, the application uses:

```c
if (TransducerArray_Init(&hi2c1, &htim6,
                        DAC_LDAC_GPIO_Port, DAC_LDAC_Pin) != HAL_OK)
{
    Error_Handler();
}
LaptopSerial_Init();
while (1)
{
    LaptopSerial_Poll();
    /* Add other short, nonblocking application tasks here. */
}
```

For firmware-controlled playback, call `TransducerArray_Play()`,
`TransducerArray_PlayWithAmplitude()`, or `TransducerArray_PlayAmplitudeRamp()`.
Use `TransducerArray_PlayTogether(configs, mask)` to start several channels in
phase: bit `n` selects channel `n`, including bit 31 for a 32-channel array.
`TransducerArray_PlayOnly(configs, mask)` also stops all unselected channels in
the same state update; this implements the GUI's `START_ALL` semantics.
`TransducerArray_Stop()`, `TransducerArray_StopAll()`, and
`TransducerArray_IsPlaying()` operate on the same numbered channels. Call the
playback API from main context, and check the returned HAL status.

Keep the timer, I2C completion/error callbacks, and USART2 interrupt forwarding
already supplied in `main.c` and `stm32l4xx_it.c`. TIM6 assumes the current 32 MHz
timer clock divided by 32 to obtain a 1 MHz tick. Revisit that divider if changing
the system clock. Serial uses CMSIS registers because this repository does not
include the STM32 UART HAL driver. Preserve these custom modules and user-code
sections when regenerating the CubeMX project; do not generate a second USART2
owner or interrupt handler.

## Build and verify

```sh
cmake --preset Debug
cmake --build --preset Debug
sh tests/run.sh
```

The host tests run the actual array, DAC encoder, and command parser against a
simulated HAL and USART at counts 1, 4, 5, 8, 9, and 32. They cover OFF initialization,
channel mapping, synchronized latching, stopping, finite ramps, mask validation,
the exact GUI protocol, percentage scaling, partial serial lines, overlong input,
receive queue overflow, malformed commands, and DMA/bus-error recovery. They do not replace an on-board
serial and oscilloscope check. `make flash` programs the attached board when you
are ready; building alone does not flash it.
