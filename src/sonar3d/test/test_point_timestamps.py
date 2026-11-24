import math
import struct
import unittest

from sensor_msgs.msg import PointCloud2, PointField

from sonar3d.point_timestamps import (
    add_time_field,
    inter_fov_delay_for_frame_frequency,
    point_transmit_time_offset_seconds,
    point_time_offset_seconds,
    vertical_row_from_ros_xyz,
)
from std_msgs.msg import Header


class PointTimestampModelTest(unittest.TestCase):

    def test_mode_frequency_selects_nominal_delay(self):
        self.assertEqual(inter_fov_delay_for_frame_frequency(5.0), 0.025)
        self.assertEqual(inter_fov_delay_for_frame_frequency(20.0), 0.00625)
        with self.assertRaises(ValueError):
            inter_fov_delay_for_frame_frequency(10.0)

    def test_manufacturer_example(self):
        expected = (-0.0406666667, -0.0156666667, 0.0093333333, 0.0343333333)
        for fov_id, expected_time in enumerate(expected):
            row = fov_id * 16
            actual = point_time_offset_seconds(row, 7.0, 1500.0)
            self.assertAlmostEqual(actual, expected_time, places=9)
            self.assertAlmostEqual(
                point_transmit_time_offset_seconds(row),
                (fov_id - 2) * 0.025,
                places=9,
            )

    def test_vertical_rows_are_recovered_from_ros_flu_geometry(self):
        for row in range(64):
            pitch = math.radians(-20.0 + row * 40.0 / 63.0)
            x = 7.0 * math.cos(pitch)
            z = 7.0 * math.sin(pitch)
            self.assertEqual(vertical_row_from_ros_xyz(x, 0.0, z), row)

    def test_add_time_preserves_existing_fields(self):
        cloud = PointCloud2()
        cloud.header = Header(frame_id='sonar_frame')
        cloud.header.stamp.sec = 100
        cloud.header.stamp.nanosec = 123
        cloud.height = 1
        cloud.width = 4
        cloud.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(
                name='intensity', offset=12,
                datatype=PointField.FLOAT32, count=1
            ),
        ]
        cloud.point_step = 16
        cloud.row_step = cloud.width * cloud.point_step
        source_data = bytearray(cloud.row_step)
        for fov_id in range(4):
            image_row = fov_id * 16
            pitch = math.radians(-20.0 + image_row * 40.0 / 63.0)
            point = (
                7.0 * math.cos(pitch),
                0.0,
                7.0 * math.sin(pitch),
                10.0 + fov_id,
            )
            struct.pack_into('<ffff', source_data, fov_id * 16, *point)
        cloud.data = bytes(source_data)

        result = add_time_field(cloud, speed_of_sound_m_s=1500.0)

        self.assertEqual(result.header, cloud.header)
        self.assertEqual(result.point_step, 24)
        self.assertEqual(result.row_step, 96)
        self.assertEqual(
            [(field.name, field.offset) for field in result.fields],
            [
                ('x', 0), ('y', 4), ('z', 8), ('intensity', 12),
                ('time', 16), ('transmit_time', 20),
            ],
        )
        for fov_id in range(4):
            source_point = source_data[fov_id * 16:(fov_id + 1) * 16]
            destination_offset = fov_id * result.point_step
            self.assertEqual(
                result.data[destination_offset:destination_offset + 16],
                source_point,
            )
            actual_time = struct.unpack_from(
                '<f', result.data, destination_offset + 16
            )[0]
            expected_time = (fov_id - 2) * 0.025 + 14.0 / 1500.0
            self.assertAlmostEqual(actual_time, expected_time, places=7)
            actual_transmit_time = struct.unpack_from(
                '<f', result.data, destination_offset + 20
            )[0]
            self.assertAlmostEqual(
                actual_transmit_time, (fov_id - 2) * 0.025, places=7
            )


if __name__ == '__main__':
    unittest.main()
