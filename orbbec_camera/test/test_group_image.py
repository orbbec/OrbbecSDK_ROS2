import unittest
from unittest.mock import patch

from orbbec_camera.scripts import group_image


def frame(stream, time):
    return {"stream_name": stream, "hardware_timestamp": time}


class GroupImageTest(unittest.TestCase):
    def groups(self, images):
        with patch.object(group_image.os, "makedirs"), patch.object(
            group_image, "copy_images_to_grouped_directory"
        ) as copy:
            group_image.group_images_by_time(images)
        return [args[0] for args, _ in copy.call_args_list]

    def test_unsorted_images_ties_duplicates_and_missing_streams(self):
        begin, middle, end = [frame("color", t) for t in (1, 5, 9)]
        depth = frame("depth", 7)
        first, second, duplicate = [frame("color", t) for t in (6, 4, 6)]
        groups = self.groups({
            "master": [end, depth, begin, middle],
            "other": [first, second, duplicate],
            "empty": [],
        })

        self.assertEqual(groups[0], [begin, depth, second])
        self.assertEqual(groups[1], [middle, depth, first])
        self.assertIs(groups[1][-1], first)
        self.assertIs(groups[2][-1], first)

    def test_candidate_list_is_not_rescanned_for_each_reference(self):
        class CountedFrames(list):
            scans = 0

            def __iter__(self):
                self.scans += 1
                return super().__iter__()

        other = CountedFrames([frame("depth", t) for t in range(20)])
        groups = self.groups({
            "master": [frame("color", t) for t in range(20)],
            "other": other,
        })
        self.assertEqual(len(groups), 20)
        self.assertEqual(other.scans, 1)
