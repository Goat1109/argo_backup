"""Deterministic host-counter checks; no ROS or hardware access."""
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from web_control.system_metrics import SystemMetrics


class SystemMetricsTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.monitor = SystemMetrics(self.root)
        (self.root/'meminfo').write_text('MemTotal: 10000 kB\nMemFree: 1000 kB\nMemAvailable: 6000 kB\n')

    def tearDown(self):
        self.temp.cleanup()

    def sample(self, time_s, counters):
        (self.root/'stat').write_text('cpu '+counters+'\n')
        with patch('web_control.system_metrics.time.monotonic', return_value=time_s):
            return self.monitor.snapshot()

    def test_cpu_uses_interval_guest_is_not_double_counted_memory_uses_available(self):
        self.assertIsNone(self.sample(0, '100 0 100 800 0 0 0 0 50 0')['cpu_percent'])
        result = self.sample(1, '120 0 110 850 20 0 0 0 70 0')
        self.assertEqual(result['cpu_percent'], 30.0)
        self.assertEqual(result['memory_percent'], 40.0)
        self.assertEqual(result['memory_used_bytes'], 4000*1024)

    def test_multiple_clients_share_one_sample_until_next_second(self):
        first = self.sample(0, '100 0 100 800 0 0 0 0')
        cached = self.sample(.5, '200 0 200 800 0 0 0 0')
        self.assertIsNone(cached['cpu_percent'])
        self.assertEqual(cached['age_s'], .5)
        self.assertEqual(self.sample(1, '200 0 200 800 0 0 0 0')['cpu_percent'], 100.0)

    def test_counter_reset_does_not_report_negative_load(self):
        self.sample(0, '100 0 100 800 0 0 0 0')
        self.assertIsNone(self.sample(1, '1 0 1 8 0 0 0 0')['cpu_percent'])

    def test_missing_proc_is_reported_without_breaking_web_state(self):
        with patch('web_control.system_metrics.time.monotonic', return_value=0):
            value = self.monitor.snapshot()
        self.assertIsNotNone(value['error'])
        self.assertIsNone(value['cpu_percent'])
