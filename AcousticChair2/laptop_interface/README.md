# Control the transducers from the laptop

The desktop interface and firmware now share a 115200-baud, 8N1, newline-delimited
ASCII protocol. Each GUI panel controls one independently driven DAC output:
transducer 1 is firmware channel 0 / MCP4728 A, transducer 2 is B, and so on.
The old “3 transducers per zone” label has been removed; electrical grouping
depends on the actual amplifier wiring.

From the `AcousticChair2` directory, build and flash the linked firmware:

```sh
cmake --preset Debug
cmake --build --preset Debug
make flash
```

Set up the laptop dependencies in a Python virtual environment, then launch:

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r laptop_interface/requirements.txt
python -m laptop_interface.main
```

On Windows, activate with `.venv\Scripts\Activate.ps1` in PowerShell instead.

1. Leave **Simulation mode** unchecked and select the board's serial/virtual COM port.
2. Click **Connect**. The interface sends `STOP_ALL`, `INFO`, and `GET_STATUS`.
   Controls enable after the firmware replies with its count and limits.
3. For the working test settings, use **50 Hz**, set amplitude to **100%**, then
   click **Start** on one transducer. The initial amplitude is zero, so starting
   without increasing it produces no vibration.
4. Adjust frequency/amplitude while running, or use **Start all enabled zones**,
   **Stop all zones**, and **Get device status**.

Both sliders update while you drag: the first change sends immediately, followed
by the latest settings about every 33 ms. Releasing sends any remaining final
value immediately. Spin boxes use the same update behavior. Adjusting a stopped
transducer stores its settings without starting it.
The default minimum frequency is **10 Hz** (adjustable with `--frequency-min`).

Every output initializes OFF. There is no automatic demo or restart on connection.
100% on the slider maps to the known-working peak of **500 DAC codes**, not the
DAC hardware maximum of 2047. Playback is continuous until stopped. Start and stop
use 50 ms soft fades for both the waveform and its DC bias; the times are configurable in
`hw/inc/transducer_config.h`. Live amplitude changes are smoothed and frequency
changes preserve waveform phase. Software playback state is reported as “Running (device)” or “Stopped (device)”; it does
not measure the physical output voltage. A stop is acknowledged immediately,
while its physical fade-out finishes over the configured soft-stop time. A rejected
command is shown in the command/status area.

Changing `TRANSDUCER_COUNT` in `hw/inc/transducer_config.h`, rebuilding, flashing,
and reconnecting automatically changes the number of GUI controls. Supported
counts are 1–32; a fifth output requires another physical MCP4728 at address 0x61.
More chips reduce the supported sample rate and maximum frequency as documented
in [the array notes](../hw/README.md). The GUI clamps its controls to the device's
limit and the optional `--frequency-min` / `--frequency-max` command-line bounds.

The UART pins configured in this project are **PA2 TX** and **PA15 RX**. The DAC
uses **PB6 SCL**, **PB7 SDA**, and **PA1 LDAC**. All modules need common ground.
If the port opens but no `INFO` reply arrives, confirm the linked firmware was
flashed and that the selected serial connection reaches USART2.

## Wire commands

| Request | Behavior / response |
| --- | --- |
| `INFO` | `INFO,<count>,<sample_rate_hz>,<max_frequency_hz>,<full_amplitude_code>` |
| `SET_ZONE,<id>,<frequency_hz>,<percent>` | Store settings; update an already running output; keep a stopped output OFF |
| `START,<id>` | Start continuously using the stored settings |
| `STOP,<id>` | Stop that output, keeping its settings |
| `START_ALL,<id>,<id>,...` | Start only the listed outputs together and stop every unlisted output |
| `STOP_ALL` | Stop every output, keeping settings |
| `GET_STATUS` | `STATE,<count>,<active_mask>`; bit 0 corresponds to GUI transducer 1 |
| `STATUS,<id>` | `STATUS,<id>,ON` or `STATUS,<id>,OFF` |

IDs are one-based decimal integers. Actions reply `OK` or `ERR command`.
Malformed commands are rejected before changing settings or playback. All
responses end with a newline. CRLF is also accepted on input. Maximum command
length is 127 bytes excluding the terminator; the entire 32-output `START_ALL`
list fits. Disconnect/close sends a best-effort `STOP_ALL`; unplugging the cable
cannot guarantee delivery of that command.

The GUI still accepts the existing `SENSOR,...` telemetry format, but this
transducer firmware does not generate sensor readings. Real sensor plots remain
empty until sensor acquisition/telemetry is integrated. Simulation mode continues
to generate synthetic readings without sending hardware commands.

## Verification

```sh
sh tests/run.sh
QT_QPA_PLATFORM=offscreen python -m unittest discover -s laptop_interface/tests -v
```

The GUI tests include a pseudo-terminal connection from the actual desktop worker
to the real C command handler and waveform/DAC modules with a simulated HAL.
They verify device discovery with five outputs, individual start, selected group
start, rejected commands, stop, and disconnect. They do not replace testing on
the STM32 board.
