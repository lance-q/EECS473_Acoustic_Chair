# EECS473_Acoustic_Chair

## Development Workflow

> **Important:** Please do not develop directly on `main` or merge unfinished features into `main`.

Development should follow this workflow:

1. Develop and test each module independently on its own branch.
2. Once a module passes its standalone tests, merge it into the corresponding larger subsystem branch.
3. Perform integration testing on the subsystem branch before merging further.
4. Only merge into `main` after the complete system has been integrated and tested.

```mermaid
flowchart TD
    A[Microphone]
    B[Air Pressure Sensor]
    C[Pump & Valve]
    D[Transducer Array]
    E[Piezo Sensor]
    F[Headrest Subsystem]
    G[Main]

    A --> F
    B --> F
    C --> F

    F --> G
    D --> G
    E --> G
```
## AcousticChair2 — NUCLEO-L432KC Firmware

This directory contains the firmware for the **NUCLEO-L432KC** development board
with the **STM32L432KCU3** microcontroller.

> Do not flash this firmware onto a NUCLEO-L4R5ZI or another STM32 board. The
> linker script, startup code, memory layout, and peripheral configuration are
> specific to the STM32L432KC.

## Required software

Install the following tools before building or flashing the project:

1. [Git](https://git-scm.com/downloads) — used to clone and update the repository.
2. [STM32CubeCLT](https://www.st.com/en/development-tools/stm32cubeclt.html) — the
   recommended command-line toolset. It provides the ARM GCC compiler, CMake,
   Ninja, STM32CubeProgrammer CLI, and ST-LINK tools used by this project.

Optional software:

- [STM32CubeMX](https://www.st.com/en/development-tools/stm32cubemx.html) is only
  needed when changing pin assignments, clocks, or other settings in
  `AcousticChair2.ioc` and regenerating the initialization code.
- [STM32CubeProgrammer](https://www.st.com/en/development-tools/stm32cubeprog.html)
  may be installed separately if `STM32_Programmer_CLI` was not included or is
  not available on the command line.

After installation, open PowerShell and verify that the tools are available:

```powershell
cmake --version
ninja --version
arm-none-eabi-gcc --version
STM32_Programmer_CLI --version
```

If PowerShell reports that a command is not recognized, add the corresponding
STM32CubeCLT directory to `PATH`, or use the terminal supplied with the STM32
tools installation.

## Clone the repository

```powershell
git clone <repository-url>
cd EECS473_Acoustic_Chair\AcousticChair2
```

Replace `<repository-url>` with the repository URL shared by the team.

## Build the firmware

Run all commands below from the firmware directory, **not the repository root**:

```powershell
# From EECS473_Acoustic_Chair:
cd AcousticChair2
```

`CMakePresets.json` is inside `AcousticChair2`. Running a preset command at the
repository root causes the error `Could not read presets ... File not found`.

Configure the Debug build the first time, or after changing the CMake files:

```powershell
cmake --preset Debug
```

Build the firmware:

```powershell
cmake --build --preset Debug
```

The firmware file produced by a successful Debug build is:

```text
build\Debug\AcousticChair.elf
```

The source folder is named `AcousticChair2`, but `CMakeLists.txt` sets
`CMAKE_PROJECT_NAME` to `AcousticChair`, so the current output is
`AcousticChair.elf`. An existing `build/Debug/AcousticChair2.elf` is an old
artifact and is **not updated** by the current build. Do not select it when
flashing the current firmware. The `Makefile` flash target also uses
`build/Debug/AcousticChair.elf`.

For an optimized Release build:

```powershell
cmake --preset Release
cmake --build --preset Release
```

The Release firmware is:

```text
build\Release\AcousticChair.elf
```

## What to flash

Flash the `.elf` file that matches the selected build configuration:

| Build | File to flash |
| --- | --- |
| Debug | `build\Debug\AcousticChair.elf` |
| Release | `build\Release\AcousticChair.elf` |

Do **not** flash the `.map`, `.ioc`, `CMakeCache.txt`, or object files. The `.elf`
file already contains the program data and the correct Flash addresses.

## Flash the NUCLEO-L432KC

1. Connect the NUCLEO-L432KC to the computer through its ST-LINK USB connector.
   Use a USB cable that supports data, not a charge-only cable.
2. Confirm that the ST-LINK probe is detected:

   ```powershell
   STM32_Programmer_CLI -l st-link-only
   ```

3. From the `AcousticChair2` directory, build and flash the Debug firmware:

   ```powershell
   cmake --build --preset Debug

   STM32_Programmer_CLI -c port=SWD `
     -w "build\Debug\AcousticChair.elf" `
     -v `
     -rst
   ```

The programmer writes the firmware, verifies it, and resets the microcontroller
so the new program starts running.

If a normal SWD connection fails, retry at a lower SWD frequency while holding
the target under reset:

```powershell
STM32_Programmer_CLI -c port=SWD mode=UR reset=HWrst freq=100 `
  -w "build\Debug\AcousticChair.elf" `
  -v `
  -rst
```

## Transducer hardware connections

The current signal chain is:

```text
NUCLEO-L432KC -- I2C3 + LDAC --> MCP4728 DAC
MCP4728 VOUT A/B/C/D --> MAX9744 amplifier analog inputs --> transducers
```

The amplifier model and use of all four DAC outputs were confirmed by the
project owner. MCU pins below are verified against `Core/Inc/main.h`,
`Core/Src/stm32l4xx_hal_msp.c`, and `AcousticChair2.ioc`. These are **STM32 pin
names**, not connector-position numbers.

### NUCLEO to MCP4728

| NUCLEO signal | MCP4728 connection | Firmware use |
| --- | --- | --- |
| A6 / PA7 | SCL | I2C3 serial clock |
| D12 / PB4 | SDA | I2C3 serial data |
| PA1 | LDAC | Firmware pulses low after each completed DAC transfer |
| GND | VSS / GND | Common signal reference |
| Compatible DAC supply | VDD / board power input | Actual breakout supply voltage still needs confirmation |

The driver expects the MCP4728 **7-bit I2C address `0x60`**. Its address must
match `MCP4728_DEFAULT_ADDRESS` in `hw/inc/mcp4728.h`.

The hardware I2C3 assignment is **A6 = SCL, D12 = SDA**. This is the reverse
of the temporary software-I2C scope test; swap those two wires when migrating.
DMA transmission uses DMA1 Channel 2, request 3, and the I2C3 event/error interrupts.
The desktop commands, DAC addresses, output-channel mapping, and PA1 LDAC stay the same.

SCL/SDA use open-drain outputs with internal pull-ups enabled (`GPIO_PULLUP`).
At the configured 400 kHz bus rate, use suitable external pull-ups and check the
actual rise time; internal pull-ups alone may be too weak. Keep the DAC and MCU
logic levels compatible. See the
[Microchip MCP4728 datasheet](https://ww1.microchip.com/downloads/aemDocuments/documents/OTH/ProductDocuments/DataSheets/22187E.pdf)
for the electrical and pull-up requirements. The firmware drives LDAC through
PA1; connect it as shown rather than leaving it floating.

One DAC is updated at 4 kHz (250 us per frame). A frame contains its address and
eight data bytes, requiring at least 81 I2C clocks, about 203 us at 400 kHz.
The timer rate is derived from `TRANSDUCER_SAMPLE_RATE_HZ`; additional DACs
reduce the rate according to `TRANSDUCER_TRANSFER_SLOTS`. The maximum supported
frequency remains 500 Hz for a single DAC.
The waveform/DAC modules and HAL drivers are compiled with `-O2`, including in
Debug builds, to meet the 250 us DMA deadline. Debug symbols are retained.

### MCP4728 to MAX9744 amplifiers

| DAC output | Software channel | Destination |
| --- | --- | --- |
| VOUT A | `TRANSDUCER_CHANNEL_A` | MAX9744 analog audio input assigned to A |
| VOUT B | `TRANSDUCER_CHANNEL_B` | MAX9744 analog audio input assigned to B |
| VOUT C | `TRANSDUCER_CHANNEL_C` | MAX9744 analog audio input assigned to C |
| VOUT D | `TRANSDUCER_CHANNEL_D` | MAX9744 analog audio input assigned to D |

Connect the DAC signal ground and amplifier input ground to the MCU ground.
DAC outputs feed amplifier **inputs**, not speaker output terminals. Connect
each transducer across its assigned amplifier output pair according to the
amplifier board's documentation.

The [MAX9744 is a stereo (two-channel) amplifier](https://www.analog.com/en/products/max9744.html).
Four independently amplified DAC signals therefore require four amplifier
input channels (for example, two stereo boards). The actual number of boards,
A/B/C/D-to-left/right assignment, transducer locations, amplifier supply voltage,
and DAC breakout model have not yet been recorded. Do not interpret this table
as confirmation of a particular left/right or chair-position mapping, or join
independent DAC outputs together at a single input.

Use the amplifier board's specified power supply. This firmware only controls
the MCP4728; it does **not** initialize MAX9744 digital volume, mute, or shutdown.
Those controls must already be configured on the amplifier hardware or by a
separate controller. DAC codes are centered on 2048 during playback; voltage
and input coupling depend on the DAC reference/gain and amplifier board circuit.

## Current amplitude ramp loop

`AcousticChair2/Core/Src/main.c` controls each channel separately. The first
playback starts inside `while (1)`; the earlier startup examples are commented
out. Each channel checks `TransducerArray_IsPlaying()` and, when idle, starts
its next ramp and toggles its own `channel_*_rising` flag after a successful start.

| Channel | First ramp | Return ramp |
| --- | --- | --- |
| A | 0 to 500 | 500 to 0 |
| B | 500 to 0 | 0 to 500 |
| C | 0 to 500 | 500 to 0 |
| D | 500 to 0 | 0 to 500 |

All channels currently use **50 Hz**, with **5000 ms per ramp** (10 seconds for
one forward-and-return cycle). There is no deliberate pause between ramps.
Channels restart independently; this is not a sample-synchronized group restart.

Parameters to edit:

- `TRANSDUCER_DEMO_FREQUENCY_HZ` in `main.c`: waveform frequency.
- `TRANSDUCER_DEMO_DURATION_MS` in `main.c`: duration of one direction.
- `TRANSDUCER_DEFAULT_AMPLITUDE` in `hw/inc/transducer_array.h`: currently 500.
- Each `channel_*_rising` initial value: `true` starts rising, `false` starts falling.

The ramp API is declared in `hw/inc/transducer_array.h`:

```c
// Channel A: 50 Hz, 5 seconds, amplitude 0 -> 500, then stop.
HAL_StatusTypeDef status = TransducerArray_PlayAmplitudeRamp(
    TRANSDUCER_CHANNEL_A, 50U, 5000U, 0U, 500U);
```

Argument order is **channel, frequency_hz, duration_ms, start_amplitude,
end_amplitude**. Frequency must be 1–500 Hz, duration must be nonzero, and
amplitudes must be 0–2047 DAC codes. Amplitude is not a voltage or percentage.
The function starts playback and returns without waiting for completion; the
main loop is responsible for starting the return ramp. Calling it again on an
active channel replaces that playback and resets its phase.

## Common problems

### `No ST-LINK detected`

- Confirm that the board is connected through the ST-LINK USB connector.
- Try a different data-capable USB cable or USB port.
- Close other programs that may be using the ST-LINK probe.
- Reinstall or update STM32CubeProgrammer/ST-LINK drivers.

### `No STM32 target found` or `Unable to get core ID`

- Confirm that the connected board is a NUCLEO-L432KC.
- Disconnect external circuitry temporarily to rule out shorts or overloaded
  power rails.
- Press RESET while starting the `mode=UR` flashing command.
- Confirm that the target board is powered.

### Build files are stale

Run a clean rebuild:

```powershell
cmake --build --preset Debug --clean-first
```

If the CMake configuration itself is stale, delete only the
`AcousticChair2\build\Debug` directory, then run:

```powershell
cmake --preset Debug
cmake --build --preset Debug
```
