"""WAV decoding and offline conversion; no serial I/O or waveform synthesis."""

from dataclasses import dataclass
from math import gcd
from pathlib import Path
import wave

import numpy as np


@dataclass(frozen=True)
class WavInfo:
    path: str
    rate: int
    frames: int
    channels: int
    width: int

    @property
    def duration(self):
        return self.frames / self.rate


def inspect_wav(path: str) -> WavInfo:
    """Read metadata for uncompressed integer PCM WAV (8/16/24/32 bit)."""
    with wave.open(str(path), "rb") as source:
        info = WavInfo(str(Path(path)), source.getframerate(), source.getnframes(),
                       source.getnchannels(), source.getsampwidth())
        if (source.getcomptype() != "NONE" or info.width not in (1, 2, 3, 4)
                or not 1 <= info.channels <= 32 or info.rate <= 0 or info.frames == 0):
            raise ValueError("Select a nonempty, uncompressed integer PCM WAV file.")
        # Bound offline conversion memory; stream the converted file during playback.
        if info.duration > 600 or info.frames * info.channels * info.width > 256_000_000:
            raise ValueError("Debug WAV files must be at most 10 minutes / 256 MB.")
        return info


def prepare_pcm(path: str, rate: int, amplitude_percent: int, peak_code: int) -> np.ndarray:
    """Downmix, band-limited resample, then scale to unsigned 12-bit DAC codes.

    Silence maps to 2048. 100% maps WAV full scale to the device's normal peak
    (500 codes currently). No normalization, dither or equalization is applied.
    """
    from scipy.signal import resample_poly

    if rate <= 0 or not 0 <= amplitude_percent <= 100 or not 1 <= peak_code <= 2047:
        raise ValueError("Invalid audio conversion settings")
    info = inspect_wav(path)
    with wave.open(info.path, "rb") as source:
        raw = source.readframes(info.frames)
    if len(raw) != info.frames * info.channels * info.width:
        raise ValueError("Truncated WAV data")
    if info.width == 1:
        samples = (np.frombuffer(raw, np.uint8).astype(np.float64) - 128) / 128
    elif info.width == 3:
        packed = np.frombuffer(raw, np.uint8).reshape(-1, 3).astype(np.int32)
        values = packed[:, 0] | packed[:, 1] << 8 | packed[:, 2] << 16
        samples = ((values ^ 0x800000) - 0x800000).astype(np.float64) / 8388608
    else:
        samples = np.frombuffer(raw, dtype=f"<i{info.width}").astype(np.float64)
        samples /= 2 ** (info.width * 8 - 1)
    mono = samples.reshape(-1, info.channels).mean(axis=1)
    if info.rate != rate:
        divisor = gcd(info.rate, rate)
        mono = resample_poly(mono, rate // divisor, info.rate // divisor)
    codes = np.rint(2048 + mono * peak_code * amplitude_percent / 100)
    # Apply the user's gain before limiting. Resampling overshoot is preserved
    # when gain leaves headroom, avoiding needless clipping at low amplitude.
    codes = np.clip(codes, 2048 - peak_code, 2048 + peak_code)
    result = codes.astype(np.uint16)
    result.flags.writeable = False
    return result
