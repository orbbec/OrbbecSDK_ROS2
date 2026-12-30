import unittest
from types import SimpleNamespace
from unittest.mock import patch

from orbbec_camera.scripts.common_benchmark_node import (
    CameraMonitorNode, TopicTracker, estimate_dropped_frames, make_stat,
)


class TopicRateTest(unittest.TestCase):
    def setUp(self):
        self.node = CameraMonitorNode.__new__(CameraMonitorNode)
        self.node.camera_names = ["left", "right"]
        self.node.requested_streams = {}

    def test_camera_and_transport_are_distinct(self):
        rates = self.node.resolve_topic_fps([
            ("color", 30), ("/left/depth/image_raw", 15),
            ("/left/depth/image_raw/compressedDepth", 7.5),
            ("/right/depth/points", 10),
        ])
        self.assertEqual(rates, {
            ("left", "color"): 30, ("right", "color"): 30,
            ("left", "depth"): 15, ("left", "depth_compressed_depth"): 7.5,
            ("right", "depth_points"): 10,
        })

    def test_mixed_rate_callbacks_count_only_the_missing_depth_frame(self):
        trackers = {"color": TopicTracker(), "depth": TopicTracker()}
        self.node.cameras = {"left": {
            "trackers": trackers, "stats": {"color_delay": make_stat(), "depth_delay": make_stat()}
        }}
        self.node.ideal_fps = 30
        self.node.topic_fps = self.node.resolve_topic_fps([("depth", 15)])
        with patch.object(CameraMonitorNode, "get_clock") as clock:
            clock.return_value.now.return_value.nanoseconds = 2_000_000_000
            for topic, times in (("color", [0, 33_333_333, 66_666_667]),
                                 ("depth", [0, 66_666_667, 200_000_000])):
                for ns in times:
                    header = SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=ns))
                    self.node.topic_callback(SimpleNamespace(header=header), "left", topic)
        self.assertEqual(trackers["color"].drop_frames, 0)
        self.assertEqual(trackers["depth"].drop_frames, 1)

    def test_conflicting_and_unselected_rates_are_rejected(self):
        with self.assertRaises(ValueError):
            self.node.resolve_topic_fps([("color", 30), ("/left/color/image_raw", 15)])
        self.node.requested_streams = self.node.parse_requested_topics("color")
        with self.assertRaises(ValueError):
            self.node.resolve_topic_fps([("depth", 15)])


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
