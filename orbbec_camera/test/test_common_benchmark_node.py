import unittest
from types import SimpleNamespace

from orbbec_camera.scripts.common_benchmark_node import TopicTracker, estimate_dropped_frames


class FrameLossTest(unittest.TestCase):
    def test_timestamp_rounding(self):
        tracker = TopicTracker()
        for ns in (0, 99_999_999):
            header = SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=ns))
            tracker.on_msg(header, ros_receive_time=1.2, ideal_fps=30)
        self.assertEqual(tracker.drop_frames, 2)
        self.assertEqual(tracker.frames_loss_rate(), 0.5)

    def test_learned_interval(self):
        tracker = TopicTracker()
        for ns in (0, 33_333_334, 133_333_333):
            header = SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=ns))
            tracker.on_msg(header, ros_receive_time=1.2, ideal_fps=0)
        self.assertEqual(tracker.drop_frames, 2)
        self.assertAlmostEqual(tracker.estimated_interval, 0.033333334)

    def test_interval_count(self):
        self.assertEqual(estimate_dropped_frames(1, 0), 0)
        self.assertEqual(estimate_dropped_frames(1.5, 1), 0)
        self.assertEqual(estimate_dropped_frames(1.51, 1), 1)
        self.assertEqual(estimate_dropped_frames(2.99, 1), 2)
        self.assertEqual(estimate_dropped_frames(3.01, 1), 2)
