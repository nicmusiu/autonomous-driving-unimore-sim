from importlib.util import find_spec
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase, skipUnless
from unittest.mock import Mock, patch
import wave

import numpy as np

from audio.engine import LoopPlayer
from audio.playback import EngineAudio
from audio.sample import load_loop
from communication.messages import TelemetrySample
from communication.runtime_control import FMU_WAITING
from configuration import load_config
from models.model import EngineSound


class AudioTests(TestCase):
    def setUp(self):
        self.path = Path(self.enterContext(TemporaryDirectory())) / "idle.wav"
        self.settings = EngineSound(self.path)
        # 24-bit stereo, with a second tone above Nyquist at four times speed.
        t = np.arange(8400) / 8000
        data = np.sin(2 * np.pi * 100 * t) + np.sin(2 * np.pi * 1500 * t)
        pcm = (data * 2**21).astype("<i4").repeat(2).view(np.uint8).reshape(-1, 4)
        with wave.open(str(self.path), "wb") as stream:
            stream.setparams((2, 3, 8000, 0, "NONE", ""))
            stream.writeframes(pcm[:, :3].tobytes())

    def test_constant_pitch_wrap_and_alias_rejection(self):
        rate, bank = load_loop(self.path)
        self.assertEqual(rate, 8000)
        for speed in (1, 1.5, 4):
            player = LoopPlayer(rate, bank)
            signal = np.empty(16000)
            for block in np.array_split(signal, 32):
                player.render(block, speed, .5)
            self.assertAlmostEqual(player.phase, 0)
            spectrum = abs(np.fft.rfft(signal[8000:]))
            self.assertGreater(spectrum[int(100 * speed)], 100)
            if speed == 4:
                self.assertLess(spectrum[2000], .001 * spectrum[400])
                self.assertLess(np.max(abs(np.diff(signal))), .15)

    def test_acceleration_shift_and_deceleration_preserve_phase(self):
        player = LoopPlayer(*load_loop(self.path))
        block = np.empty(80)
        player.render(block, 1, .5)
        for target in (4, 7, 4.5, 2, 1):
            start = player.rate
            phase = player.phase
            player.render(block, target, .5)
            self.assertLess(min(start, target), player.rate)
            self.assertLess(player.rate, max(start, target))
            self.assertTrue(min(start, target) * 80 < player.phase - phase < max(start, target) * 80)
            for _ in range(25):
                player.render(block, target, .5)
            self.assertAlmostEqual(player.rate, target, delta=.01)

    def test_stream_lifecycle_and_freshness(self):
        sd = Mock()
        clock = self.enterContext(patch("audio.playback.monotonic", return_value=10))
        self.enterContext(patch.dict("sys.modules", {"sounddevice": sd}))
        audio = EngineAudio(self.settings, .5)
        self.assertTrue(audio.set_enabled(True))
        callback = sd.OutputStream.call_args.kwargs["callback"]
        self.path.unlink()  # toggling must never reload the sample

        def play():
            block = np.empty((256, 1), dtype=np.float32)
            callback(block, len(block), None, None)
            return block[:, 0]

        self.assertFalse(play().any())
        audio.update(1000, 0, 0)
        self.assertTrue(play().any())
        audio.set_enabled(False)
        self.assertTrue(play().any())
        self.assertFalse(play().any())
        audio.set_enabled(True)
        self.assertTrue(play().any())
        audio.update(1000, 1, 0, paused=True)
        self.assertEqual(play()[-1], 0)
        audio.update(1000, 1, 0)
        self.assertTrue(play().any())
        audio.update(7000, 2, 1)
        self.assertEqual(play()[-1], 0)
        self.assertTrue(play().any())
        clock.return_value += .6
        audio.update(7000, 2, 1)
        self.assertEqual(play()[-1], 0)
        self.assertFalse(play().any())
        audio.update(0, 3, 1)
        self.assertFalse(play().any())
        sd.OutputStream.return_value.active = False
        audio.close()
        audio.close()
        sd.OutputStream.assert_called_once()
        sd.OutputStream.return_value.close.assert_called_once()

    def test_backend_failures_are_nonfatal(self):
        sd = Mock()
        sd.OutputStream.side_effect = OSError("no output")
        for backend in (None, sd):
            with patch.dict("sys.modules", {"sounddevice": backend}), self.assertLogs("audio.playback"):
                audio = EngineAudio(self.settings, 1)
                self.assertFalse(audio.set_enabled(True))
                audio.close()
        sd.OutputStream.assert_called_once()

    def test_audio_enabled_is_boolean_and_opt_in(self):
        self.assertFalse(load_config().audio.enabled)
        path = self.path.with_suffix(".yaml")
        path.write_text("audio: {enabled: true}")
        self.assertTrue(load_config(path).audio.enabled)
        path.write_text("audio: {enabled: 1}")
        with self.assertRaisesRegex(ValueError, "audio.enabled"):
            load_config(path)

    @skipUnless(find_spec("PySide6") and find_spec("pyqtgraph"), "GUI dependencies unavailable")
    def test_dashboard_checkbox_and_rpm(self):
        from pyqtgraph import mkQApp
        from visualization.dashboard import TelemetryDashboard
        from visualization.telemetry_buffer import TelemetryBuffer

        app = mkQApp()
        subscriber = Mock()
        subscriber.receive_sample.side_effect = [
            TelemetrySample(1, 0, 100 * np.pi, 3, (0,) * 4, additional_signals={FMU_WAITING: True}), None,
        ]
        audio = Mock()
        window = TelemetryDashboard(subscriber, TelemetryBuffer(), audio=audio, audio_enabled=True)
        self.addCleanup(window.close)
        window._timer.stop()
        audio.set_enabled.assert_called_once_with(True)
        window._refresh()
        self.assertAlmostEqual(audio.update.call_args.args[0], 3000)
        self.assertTrue(audio.update.call_args.kwargs["paused"])
        window._sound_checkbox.click()
        audio.set_enabled.assert_called_with(False)
        silent = TelemetryDashboard(subscriber, TelemetryBuffer(), audio_enabled=True)
        self.addCleanup(silent.close)
        silent._timer.stop()
        self.assertFalse(silent._sound_checkbox.isEnabled())
        self.assertFalse(silent._sound_checkbox.isChecked())
        app.processEvents()
