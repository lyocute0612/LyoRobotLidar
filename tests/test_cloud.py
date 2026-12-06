"""RGB preservation and occlusion in the integrated 3D map viewer."""

import struct
import unittest

import numpy as np
from sensor_msgs.msg import PointCloud2, PointField

from lyo_robot.desktop.geometry import cloud_pixels, sample_cloud


def cloud(big=False, floating=True):
    fields = [PointField(name=name, offset=i*4, datatype=PointField.FLOAT32, count=1)
              for i, name in enumerate(("x", "y", "z"))]
    fields.append(PointField(name="rgb", offset=12,
                             datatype=PointField.FLOAT32 if floating else PointField.UINT32, count=1))
    rows = []
    for y, color in enumerate((0xff0000, 0x00ff00, 0x0000ff)):
        rows.append(struct.pack((">" if big else "<") + "3fI", 0., float(y), 0., color) + b"pad!")
    return PointCloud2(height=3, width=1, fields=fields, point_step=16, row_step=20,
                       is_bigendian=big, data=b"".join(rows))


class CloudTests(unittest.TestCase):
    def test_float_and_uint_rgb_preserved_with_row_padding_and_both_byte_orders(self):
        for big in (False, True):
            for floating in (False, True):
                msg = cloud(big, floating)
                before = bytes(msg.data)
                count, points, colors = sample_cloud(msg)
                self.assertEqual(count, 3)
                np.testing.assert_array_equal(points[:, 1], (0, 1, 2))
                np.testing.assert_array_equal(colors, np.eye(3))
                self.assertEqual(bytes(msg.data), before)

    def test_nan_coordinates_excluded_and_uncolored_cloud_supported(self):
        msg = cloud()
        msg.data = struct.pack("<f", float("nan")) + bytes(msg.data[4:])
        msg.fields.pop()
        count, points, colors = sample_cloud(msg)
        self.assertEqual(count, 2)
        self.assertEqual(colors.shape, (2, 3))
        self.assertTrue(np.isfinite(points).all())

    def test_near_point_occludes_far_point_and_gaps_remain_empty(self):
        pixels = cloud_pixels(np.array(((0, -1, 0), (0, 1, 0))),
                              np.array(((1, 0, 0), (0, 0, 1))), (0, 0), 20, 20, 2.)
        self.assertEqual(pixels[10, 10], 0xff0000ff)
        self.assertEqual(np.count_nonzero(pixels), 9)
        self.assertEqual(pixels[0, 0], 0)


if __name__ == "__main__":
    unittest.main()
