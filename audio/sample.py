"""Prepare a periodic mono PCM sample and octave-spaced low-pass versions."""

import wave

import numpy as np


def load_loop(path):
    with wave.open(str(path), "rb") as wav:
        rate = wav.getframerate()
        channels = wav.getnchannels()
        width = wav.getsampwidth()
        # Bound startup cost even for multi-minute recordings.
        raw = wav.readframes(8 * rate)
    if width == 3:
        # Sign-extend packed little-endian 24-bit PCM.
        data = np.frombuffer(raw, np.uint8).reshape(-1, 3).astype(np.int32)
        pcm = (data[:, 0] | data[:, 1] << 8 | data[:, 2] << 16) << 8
    elif width == 1:
        pcm = np.frombuffer(raw, np.uint8).astype(np.int16) - 128
    else:
        pcm = np.frombuffer(raw, f"<i{width}")
    mono = pcm.reshape(-1, channels).mean(axis=1)
    if len(mono) < max(16, rate // 10):
        raise ValueError("Engine recording must contain at least 100 ms of PCM")
    mono -= mono.mean()
    peak = np.max(np.abs(mono))
    if not peak:
        raise ValueError("Silent engine recording")
    mono /= peak
    overlap = min(rate // 20, len(mono) // 4)
    fade = np.sin(np.linspace(0, np.pi / 2, overlap)) ** 2
    mono[-overlap:] += fade * (mono[:overlap] - mono[-overlap:])
    loop = mono[overlap:]
    # At speeds between 2**k and 2**(k+1), even the brighter of the
    # two blended tables must be band-limited for the faster endpoint.
    spectrum = np.fft.rfft(loop)
    frequency = np.fft.rfftfreq(len(loop))
    tables = []
    for octave in range(6):
        cutoff = .25 / 2**octave
        weight = np.clip((cutoff - frequency) / (.15 * cutoff), 0, 1)
        tables.append(np.fft.irfft(spectrum * weight, n=len(loop)))
    bank = np.asarray(tables, dtype=np.float32)
    bank *= .9 / max(.01, np.max(np.abs(bank)))
    return rate, bank
