# Configurable transducer array

Change `TRANSDUCER_COUNT` in `inc/transducer_config.h`, then rebuild and flash.
This is the only firmware setting required to change the number of independently
driven outputs. The supported range is 1–32. Channel IDs are zero-based;
`TRANSDUCER_CHANNEL_A` through `D` are aliases for IDs 0–3.

Each MCP4728 provides four outputs. A fifth output requires a second, physically
connected chip. Chips must have consecutive, preconfigured 7-bit I2C addresses
starting at 0x60, with common I2C1 and LDAC wiring:

| Output IDs | Address | Physical outputs |
| --- | --- | --- |
| 0–3 | 0x60 | A–D |
| 4–7 | 0x61 | A–D |
| … | … | … |
| 28–31 | 0x67 | A–D |

Initialization writes zero to all physical outputs, including unused pins on the
last chip, and marks every channel OFF. `main()` initializes USART2 and handles
laptop commands; the automatic ramp demo is disabled. The DAC transfer path is retained; the waveform engine adds configurable
soft transitions as described below. See
[the interface instructions](../laptop_interface/README.md) to connect and control
outputs. GUI transducer 1 maps to firmware channel 0 / DAC A; additional controls
are discovered automatically from the device's `INFO` response.

With 1–4 outputs, the original MCP4728 write/completion functions and 4000 Hz
sample timing are retained. Larger arrays send one frame across several chips;
the final completion pulses their shared LDAC. Sampling scales automatically to
fit more transfers on the existing I2C bus:

| Output count | Sample rate | Maximum sine frequency |
| --- | --- | --- |
| 1–4 | 4000 Hz | 500 Hz |
| 5–8 | 2000 Hz | 500 Hz |
| 9–16 | 1000 Hz | 250 Hz |
| 17–32 | 500 Hz | 125 Hz |

The phase increment, amplitude ramp and 500-code default amplitude retain the
working implementation. Sine samples now interpolate between table entries, and
start/stop use the envelope below. `PlayTogether()` now accepts
a 32-bit mask: bit n selects output n. Invalid requests are rejected before any
selected channel starts. Multi-chip operation requires verification on the actual
hardware, including I2C timing and LDAC wiring.

## Soft start, soft stop, and live updates

`TRANSDUCER_SOFT_START_MS` and `TRANSDUCER_SOFT_STOP_MS` in
`inc/transducer_config.h` default to **50 ms** each. They accept 0–1000 ms;
zero disables that particular fade. Start time also smooths live amplitude changes.
Rebuild and flash after changing them.

The envelope multiplies the complete DAC signal, including its 2048-code DC bias,
by a smoothstep gain. Starting ramps that gain from zero to full; stopping ramps
it back to zero. This removes the abrupt 0-to-2048 bias step as well as smoothing
the sine wave's amplitude. Normal full-gain samples interpolate the existing
256-entry Q15 sine table using 16 fractional bits and retain the phase-increment
calculation. Sine amplitude and final envelope multiplication round to the nearest
DAC code rather than truncating. The amplitude slider's 100% remains 500 codes.

Interpolation fills the intermediate DAC samples rather than holding each table
entry until the next one. This reduces the coarse waveform steps that can add
audible harmonics, particularly below 30 Hz. It applies at all frequencies without
changing the timer rate, I2C transfers, or channel count configuration. Hardware
noise and DAC sample-rate images may remain; listening and voltage measurements
are needed to determine whether this removes the observed noise. A tone whose
pitch follows the requested frequency and vanishes at zero amplitude is
consistent with distortion, but does not identify whether it originates in
software, the DAC, the amplifier, or the transducer.

`Stop()`, `StopAll()`, duration expiry, and deselecting an output in `PlayOnly()`
all schedule a release. `IsPlaying()` becomes false immediately when playback is
stopped/expired; the physical output can continue fading for another soft-stop
interval. The timer/DMA stream remains running until the final zero frame has
completed. Repeating STOP during a release does not extend its duration.

Starting or updating an output already playing or fading retains its current
phase, envelope gain, and rendered amplitude. A rapid stop/start therefore
retargets the current level rather than jumping back to zero or full scale.
Frequency changes alter the phase increment without resetting phase. Finite
playback duration includes attack; a release tail follows the requested duration.
The explicit amplitude-ramp API controls the sine amplitude before this envelope.

Run `sh tests/run.sh` from the project root for array and serial/command host
tests. They cover counts up to 32, OFF initialization, mapping, masks, finite
playback, stopping, malformed input, and transfer recovery. Sample-level tests
check bias slew, sine fades, phase preservation, amplitude changes, interrupted
fades, repeated STOP, group selection, and 0/1/50/1000 ms configurations.
Waveform-quality tests compare latched samples to a mathematical sine at 10, 17,
20, 29, 30, 50 and 80 Hz, plus the maximum supported frequency, at both 500-code
and full raw amplitude, plus small-amplitude checks. They check error and sample
jumps over complete cycles, requiring under 0.8 code peak and 0.4 code RMS error.
With fades disabled, a regression test replays the working commit's demo requests
through both drivers, checking frame count, control bits, OFF timing, and the
bounded sample changes introduced by interpolation over 15 seconds.

See the interface instructions for GUI tests. Builds and simulations do not flash
the board or verify physical DAC voltages or the sound of the transitions.
