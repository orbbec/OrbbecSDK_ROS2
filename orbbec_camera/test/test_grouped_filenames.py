import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from orbbec_camera.scripts import group_image


class GroupedImageNamesTest(unittest.TestCase):
    def test_fractional_offsets_keep_source_name_and_threshold(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            output = folder / "grouped"
            output.mkdir()
            images = []
            for i, stamp in enumerate((100.5, 134.0, 67.0, 133.5)):
                path = folder / f"color_{i}_1000.25_{stamp}_640x480_30hz.png"
                path.write_bytes(bytes([i]))
                info = group_image.parse_image_filename(path.name)
                images.append(dict(info, path=str(path), serial_no=f"cam{i}"))

            with patch.object(group_image, "time_domain", "hardware_timestamp"):
                group_image.copy_images_to_grouped_directory(images, 1, output)

            for i, suffix in enumerate(("[0]_ref", "[33.5]_anomaly", "[-33.5]_anomaly", "[33]")):
                stem = Path(images[i]["path"]).stem
                self.assertEqual((output / f"1_{stem}_cam{i}_{suffix}.png").read_bytes(), bytes([i]))

    def test_reference_order_uses_fractional_timestamps(self):
        frames = [{"stream_name": "color", "hardware_timestamp": t} for t in (9.8, 9.1)]
        with patch.object(group_image.os, "makedirs"), patch.object(
            group_image, "copy_images_to_grouped_directory"
        ) as copy:
            group_image.group_images_by_time({"master": frames})
        self.assertIs(copy.call_args_list[0].args[0][0], frames[1])
