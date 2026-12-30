import unittest
from types import SimpleNamespace
from unittest.mock import patch

from orbbec_camera.scripts import common_benchmark_node as benchmark


class Process:
    """Model psutil's per-instance CPU baseline and process identity."""

    def __init__(self, pid, started=0):
        self.pid = pid
        self.started = started
        self.sampled = False

    def __hash__(self):
        return hash((self.pid, self.started))

    def __eq__(self, other):
        return (self.pid, self.started) == (other.pid, other.started)

    def children(self, recursive):
        return []

    def name(self):
        return "camera"

    def memory_info(self):
        return SimpleNamespace(rss=1024 * 1024)

    def cpu_percent(self, interval):
        value = 50 if self.sampled else 0
        self.sampled = True
        return value


@patch.object(benchmark.psutil, "cpu_count", return_value=2)
class BenchmarkProcessTest(unittest.TestCase):
    def setUp(self):
        self.root = Process(1)
        self.workers = {"left": [self.root]}
        self.monitor = SimpleNamespace(
            find_camera_nodes=lambda: self.workers, _camera_processes={}
        )

    def sample(self):
        return benchmark.CameraMonitorNode.get_camera_stats(self.monitor)

    def test_child_cpu_and_pid_reuse(self, cpu_count):
        self.root.children = lambda recursive: [Process(2)]
        self.assertEqual(self.sample()[1], 0)
        self.assertEqual(self.sample()[1], 50)
        self.root.children = lambda recursive: [Process(2, started=1)]
        self.assertEqual(self.sample()[1], 25)
        self.root.children = lambda recursive: []
        self.assertEqual(self.sample()[1:3], (25, 1))
        self.assertEqual(len(self.monitor._camera_processes), 1)

    def test_missing_roots_release_prior_samples(self, cpu_count):
        self.sample()
        self.workers["left"] = []
        cameras, cpu, ram, name = self.sample()
        self.assertEqual((cpu, ram, name), (0.0, 0.0, "Not Found"))
        self.assertEqual(cameras["left"], (0.0, 0.0, "Not Found"))
        self.assertFalse(self.monitor._camera_processes)

    def test_shared_workers_count_once_in_totals(self, cpu_count):
        self.root.children = lambda recursive: [Process(2)]
        self.workers["right"] = [Process(2)]
        self.sample()
        cameras, cpu, ram, name = self.sample()
        self.assertEqual(cameras["left"][:2], (50, 2))
        self.assertEqual(cameras["right"][:2], (25, 1))
        self.assertEqual((cpu, ram, name), (50, 2, "2 matched process(es)"))
