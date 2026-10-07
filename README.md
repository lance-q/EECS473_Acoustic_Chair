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
## Dont forget to cd to the right directory before building or flashing
# AcousticChair2 — NUCLEO-L432KC Firmware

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
build\Debug\AcousticChair2.elf
```

For an optimized Release build:

```powershell
cmake --preset Release
cmake --build --preset Release
```

The Release firmware is:

```text
build\Release\AcousticChair2.elf
```

## What to flash

Flash the `.elf` file that matches the selected build configuration:

| Build | File to flash |
| --- | --- |
| Debug | `build\Debug\AcousticChair2.elf` |
| Release | `build\Release\AcousticChair2.elf` |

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
     -w "build\Debug\AcousticChair2.elf" `
     -v `
     -rst
   ```

The programmer writes the firmware, verifies it, and resets the microcontroller
so the new program starts running.

If a normal SWD connection fails, retry at a lower SWD frequency while holding
the target under reset:

```powershell
STM32_Programmer_CLI -c port=SWD mode=UR reset=HWrst freq=100 `
  -w "build\Debug\AcousticChair2.elf" `
  -v `
  -rst
```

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
