"""State owned by the audio callback, independent of Qt and the simulator."""

import numpy as np


class LoopPlayer:
    def __init__(self, sample_rate, bank):
        self.sample_rate = sample_rate
        self.bank = bank
        self.phase = 0.0
        self.rate = 0.0
        self.gain = 0.0

    def render(self, out, target, volume):
        """Fill one mono block. Rates are source frames per output frame."""
        if volume == 0 and self.gain == 0:
            out.fill(0)
            return
        frames = np.arange(1, len(out) + 1)
        # Keep the last pitch through a stop. Start silently at the new pitch.
        target = min(target, 2 ** (len(self.bank) - 1)) if volume else self.rate
        if self.gain == 0:
            self.rate = target
        rates = target + (self.rate - target) * np.exp(-frames / (.035 * self.sample_rate))
        self.rate = rates[-1]
        positions = self.phase + np.cumsum(rates)
        length = self.bank.shape[1]
        self.phase = positions[-1] % length
        indices = positions.astype(np.intp)
        fraction = positions - indices
        left = indices % length
        right = (left + 1) % length
        level = np.log2(np.maximum(1, rates))
        lower = np.minimum(level.astype(np.intp), len(self.bank) - 2)

        def interpolate(row):
            a = self.bank[row, left]
            return a + fraction * (self.bank[row, right] - a)

        low = interpolate(lower)
        signal = low + (level - lower) * (interpolate(lower + 1) - low)
        ramp = frames / (.02 * self.sample_rate)
        gains = self.gain + np.clip(volume - self.gain, -ramp, ramp)
        self.gain = gains[-1]
        out[:] = signal * gains
