import subprocess
import sys
from unittest import TestCase

from communication.messages import TelemetrySample, decode_telemetry, encode_state
from visualization.telemetry_buffer import TelemetryBuffer, TelemetryStatus


def sample(sim_time, velocity=10.0):
    return TelemetrySample(sim_time, velocity, 20.0, 2, (1.0, 2.0, 3.0, 4.0))


class TelemetryBufferTests(TestCase):
    def test_retains_latest_samples_within_capacity(self):
        history = TelemetryBuffer(capacity=3)
        samples = [sample(index, velocity=index * 2) for index in range(5)]
        for index, state in enumerate(samples):
            history.append(state, received_at=10.0 + index)

        self.assertEqual(history.samples, tuple(samples[-3:]))
        self.assertIs(history.latest, samples[-1])

    def test_status_uses_receipt_age_and_recovers_after_delay(self):
        history = TelemetryBuffer(stale_after=1.0)
        self.assertIsNone(history.latest)
        self.assertEqual(history.status(now=50.0), TelemetryStatus.WAITING)

        first = sample(1000.0)
        history.append(first, received_at=51.0)
        self.assertEqual(history.status(now=51.5), TelemetryStatus.RECEIVING)
        self.assertEqual(history.status(now=52.0), TelemetryStatus.STALE)
        self.assertIs(history.latest, first)

        restarted = sample(0.0)
        history.append(restarted, received_at=54.0)
        self.assertEqual(history.status(now=54.5), TelemetryStatus.RECEIVING)
        self.assertEqual(history.samples, (first, restarted))

    def test_missing_messages_do_not_create_synthetic_samples(self):
        history = TelemetryBuffer()
        first, later = sample(0.02), sample(0.14)
        history.append(first, received_at=1.0)
        history.append(later, received_at=1.2)
        self.assertEqual(history.samples, (first, later))

    def test_rejects_invalid_configuration(self):
        with self.assertRaisesRegex(ValueError, "History size"):
            TelemetryBuffer(capacity=0)
        for threshold in (0.0, float("inf"), float("nan")):
            with self.subTest(threshold=threshold):
                with self.assertRaisesRegex(ValueError, "stale threshold"):
                    TelemetryBuffer(stale_after=threshold)

    def test_wire_telemetry_round_trip(self):
        state = sample(0.123)
        self.assertEqual(decode_telemetry(encode_state(state)), state)

    def test_monitor_and_subscriber_import_without_simulation_or_qt(self):
        result = subprocess.run(
            [
                sys.executable, "-B", "-c",
                "import sys; import run_gui; "
                "assert not {'simulator', 'controllers', 'fmpy', 'PySide6', 'pyqtgraph'} "
                ".intersection(sys.modules)",
            ],
            capture_output=True,
            text=True,
            timeout=5,
        )
        self.assertEqual(result.returncode, 0, result.stderr)
