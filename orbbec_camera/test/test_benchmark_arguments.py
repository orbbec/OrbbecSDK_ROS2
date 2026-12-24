import io
import unittest
from contextlib import redirect_stderr
from unittest.mock import patch

from orbbec_camera.scripts import common_benchmark_node as benchmark


class BenchmarkArgumentsTest(unittest.TestCase):
    def test_invalid_duration_fails_before_ros_initialization(self):
        for value in ("nan", "inf", "1e308d", "broken", "-1", "0"):
            with self.subTest(value=value), patch.object(benchmark, "rclpy") as ros, \
                    patch.object(benchmark, "CameraMonitorNode") as node:
                error = io.StringIO()
                with redirect_stderr(error), self.assertRaises(SystemExit) as result:
                    benchmark.main(["--run_time", value])
                self.assertEqual(result.exception.code, 2)
                self.assertIn("--run_time", error.getvalue())
                self.assertIn(benchmark.DOCUMENTATION_URL, error.getvalue())
                ros.init.assert_not_called()
                node.assert_not_called()

    def test_valid_durations_reach_monitor_in_seconds(self):
        for args, expected in (([], 10), (["--run_time", "1.5m"], 90),
                               (["--run_time", "2.5"], 2.5)):
            with self.subTest(args=args), patch.object(benchmark, "rclpy") as ros, \
                    patch.object(benchmark, "CameraMonitorNode") as node:
                benchmark.main(args)
                ros.init.assert_called_once_with(args=args)
                self.assertEqual(node.call_args[0][0], expected)
