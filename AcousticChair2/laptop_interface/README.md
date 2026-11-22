# Control the transducers from the laptop

The desktop interface and firmware use a 115200-baud, 8N1 serial connection.
Control commands and replies are newline-delimited ASCII; FSR samples are binary
frames on the same connection. Each GUI panel controls one independently driven DAC output:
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
uses **PA7 SCL**, **PB4 SDA**, and **PA1 LDAC**. All modules need common ground.
If the port opens but no `INFO` reply arrives, confirm the linked firmware was
flashed and that the selected serial connection reaches USART2.

## FSR sensing

The sensing panel displays the MCU-filtered FSR1/PA0 and FSR2/PA4 waveforms and
the timestamp-based merged breath events. It uses the same frame decoder,
recording processor, peak fusion, and plots as `hw/src/fsr_mcu_view.py`. A
`1+2` event matches peaks from the two sensors within the current
`MATCH_WINDOW_S`; `1` and `2` identify single-channel events. The gray region
is still awaiting confirmation. Filtering and per-channel peak detection run on
the MCU.

`FSR_MIN_LOCAL_HEIGHT` in `hw/inc/fsr.h` is **6.5 ADC counts**. A candidate
peak must exceed the minimum on each side within the 0.5-second detection
window by at least this amount. Raising it rejects smaller local ripples but may
also miss weak breaths. Changes require rebuilding and flashing the MCU.

Select the board's COM port and click **Connect** to view live samples. Close
the standalone viewer first: only one program can own the serial port. The
firmware currently initializes the MCP4728 DAC before it starts FSR sampling;
if that initialization fails, the COM port can appear while no samples arrive.
Simulation mode previews controls and does not generate FSR data.

For a respiration-loop experiment with all six plots from the standalone FSR
viewer, run the following from the `AcousticChair2` directory:

```sh
python -m laptop_interface.respiration_test
```

The respiration loop is a smooth sweep across transducers A-D: the strongest
point glides A -> D while inhaling and D -> A while exhaling (slowest at A and D),
then rests on A for the optional pause. Each zone's strength is a raised-cosine
window of its distance from that point, so neighbouring zones overlap. All four
outputs stay on for the whole loop and only their sine amplitude changes.

The page opens at **6 breaths/min**, **40%** inhale (4 s inhale, 6 s exhale),
no pause, **1.5 zones** overlap width, and A-D each at **50 Hz**, **20%** peak
amplitude. Rate is breaths per minute; the pause is a share of the whole cycle and
the inhale share applies to the remaining moving time. A wider overlap makes more
zones sound at once; 1.5 keeps the total output power constant (about 1.13 times
one zone at full amplitude). Connect the board and click **Start / Apply parameters**
to start; it does not start automatically. Clicking it again while running applies
the new settings without restarting the breath. **Stop loop** stops the transducers.
Scroll down for both raw waveforms, both filtered waveforms, merged events, and
the periodic breathing estimate. The same serial connection handles control and
sensing; close other serial viewers before connecting.

**Start recording** opens a CSV for the filtered ADC values, movement and MCU
peak flags, raw ADC, and confirmed fused pulses. **End recording** saves and
closes that file while live sensing and the plots continue. The trailing samples
that have not passed the fusion delay are marked unconfirmed. The file path is
shown in the sensing status area.

**Clear data** resets the displayed history and peak fusion while leaving the
serial connection active. If recording is active, it first saves and ends the
current CSV; previously saved files are not deleted. If saving fails, the current
history is retained and the error is shown in the sensing status area.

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
| `RESP_START,<inhale_ms>,<exhale_ms>,<pause_ms>,<width_x100>,<freq_A>,<percent_A>,...,<freq_D>,<percent_D>` | Start the smooth A-D-A sweep, or update a running one without restarting it. Inhale/exhale 200-60000 ms, pause 0-60000 ms, width 50-400 (0.5-4 zones) |

IDs are one-based decimal integers. Actions reply `OK` or `ERR command`.
Malformed commands are rejected before changing settings or playback. All
responses end with a newline. CRLF is also accepted on input. Maximum command
length is 127 bytes excluding the terminator; the entire 32-output `START_ALL`
list fits. Disconnect/close sends a best-effort `STOP_ALL`; unplugging the cable
cannot guarantee delivery of that command.

## Verification

```sh
python -m unittest discover -s hw/tests -p 'test_fsr*.py'
QT_QPA_PLATFORM=offscreen python -m unittest laptop_interface.tests.test_sensing_reference laptop_interface.tests.test_fsr_recording_csv laptop_interface.tests.test_serial_stream laptop_interface.tests.test_gui_fsr_integration laptop_interface.tests.test_sensing_controls laptop_interface.tests.test_respiration_test laptop_interface.tests.test_respiration_sweep
```

The FSR integration test feeds mixed binary frames and control replies through a
simulated serial device into the desktop window. It checks both filtered channels
and their merged event; physical sensor signals still require testing on the board.
