"""One dashboard-owned output stream. Only the callback advances the loop."""

import logging
from math import isfinite
from threading import Event
from time import monotonic

from .engine import LoopPlayer
from .sample import load_loop


class EngineAudio:
    def __init__(self, settings, stale_after):
        self.settings = settings
        self.stale_after = stale_after
        self._stream = None
        self._enabled = False
        self._target = (0.0, 0.0, None)
        self._last_time = None
        self._generation = None
        self._closing = False
        self._silent = Event()

    def set_enabled(self, enabled):
        if enabled and self._stream is None:
            try:
                import sounddevice as sd

                rate, bank = load_loop(self.settings.engine_path)
                self._player = LoopPlayer(rate, bank)
                self._stream = sd.OutputStream(
                    samplerate=rate, channels=1, dtype="float32", blocksize=512,
                    callback=self._callback,
                )
                self._stream.start()
            except Exception as error:
                # Missing PortAudio, device errors and invalid files are local
                # to this optional output. Keep telemetry and controls running.
                logging.getLogger(__name__).warning("Engine sound unavailable: %s", error)
                self.close()
                return False
        self._enabled = enabled
        return True

    def update(self, rpm, sim_time, generation, paused=False):
        # A repeated timestamp is not evidence that the simulation is advancing.
        if not paused and self._last_time == (sim_time, generation):
            return
        self._last_time = None if paused else (sim_time, generation)
        speed = rpm / self.settings.reference_rpm
        if paused or not isfinite(speed) or speed <= 0:
            speed = 0.0
        # Publish one immutable snapshot without locking the audio thread.
        self._target = (speed, monotonic() + self.stale_after, generation)

    def _callback(self, outdata, frames, timing, status):
        speed, deadline, generation = self._target
        active = self._enabled and not self._closing and speed > 0 and monotonic() < deadline
        if generation != self._generation:
            if self._player.gain:
                active = False
            else:
                self._generation = generation
                self._player.phase = 0.0
        self._player.render(outdata[:, 0], speed, self.settings.volume if active else 0.0)
        if self._closing and self._player.gain == 0:
            self._silent.set()

    def close(self):
        if self._stream is None:
            return
        self._closing = True
        stream, self._stream = self._stream, None
        try:
            if stream.active:
                self._silent.wait(timeout=.2)
                stream.stop()
        except Exception as error:
            logging.getLogger(__name__).warning("Engine sound stop failed: %s", error)
        finally:
            stream.close(ignore_errors=True)
