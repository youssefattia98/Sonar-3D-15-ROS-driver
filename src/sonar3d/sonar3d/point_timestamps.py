"""Per-point timing helpers for Water Linked Sonar 3D-15 clouds.

The ``transmit_time`` and ``time`` values produced by this module are relative
to the PointCloud2 header stamp.  They identify the start of transmission and
the estimated echo-reception time respectively.  Keeping both epochs permits
motion compensation to model the outgoing and returning acoustic path instead
of treating a sonar return like an instantaneous lidar sample.
"""

from __future__ import annotations

import math
import struct

from sensor_msgs.msg import PointCloud2, PointField


LOW_FREQUENCY_HZ = 5.0
HIGH_FREQUENCY_HZ = 20.0
LOW_FREQUENCY_INTER_FOV_DELAY_SECONDS = 0.025
# Water Linked publicly specifies the 20 Hz HF frame rate, but not this
# internal interval. This nominal value scales the manufacturer-confirmed LF
# interval by the 4x frame-rate ratio and must therefore remain configurable.
HIGH_FREQUENCY_INTER_FOV_DELAY_SECONDS = 0.00625
DEFAULT_INTER_FOV_DELAY_SECONDS = LOW_FREQUENCY_INTER_FOV_DELAY_SECONDS
FOV_COUNT = 4
DEFAULT_ROWS_PER_FOV = 16
DEFAULT_IMAGE_ROWS = 64
DEFAULT_VERTICAL_FOV_DEGREES = 40.0
TIME_FIELD_NAME = 'time'
TRANSMIT_TIME_FIELD_NAME = 'transmit_time'


_FLOAT_FORMATS = {
    PointField.FLOAT32: 'f',
    PointField.FLOAT64: 'd',
}


def inter_fov_delay_for_frame_frequency(frame_frequency_hz: float) -> float:
    """Return the nominal inter-FOV delay for a reported sonar mode."""
    if not math.isfinite(frame_frequency_hz) or frame_frequency_hz <= 0.0:
        raise ValueError('frame frequency must be a positive finite value')
    if math.isclose(frame_frequency_hz, LOW_FREQUENCY_HZ, abs_tol=0.5):
        return LOW_FREQUENCY_INTER_FOV_DELAY_SECONDS
    if math.isclose(frame_frequency_hz, HIGH_FREQUENCY_HZ, abs_tol=1.0):
        return HIGH_FREQUENCY_INTER_FOV_DELAY_SECONDS
    raise ValueError(
        f'unsupported sonar frame frequency {frame_frequency_hz:g} Hz; '
        'configure inter_fov_delay explicitly'
    )


def point_transmit_time_offset_seconds(
    vertical_row_from_bottom: int,
    inter_fov_delay_seconds: float = DEFAULT_INTER_FOV_DELAY_SECONDS,
    rows_per_fov: int = DEFAULT_ROWS_PER_FOV,
    reference_fov: int = 2,
) -> float:
    """Return acoustic transmission time relative to the frame header."""
    if inter_fov_delay_seconds < 0.0 or not math.isfinite(
        inter_fov_delay_seconds
    ):
        raise ValueError('inter-FOV delay must be a non-negative finite value')
    if rows_per_fov <= 0:
        raise ValueError('rows per FOV must be positive')
    if not 0 <= reference_fov < FOV_COUNT:
        raise ValueError(f'reference FOV must be between 0 and {FOV_COUNT - 1}')
    if not 0 <= vertical_row_from_bottom < FOV_COUNT * rows_per_fov:
        raise ValueError(
            f'vertical row must be between 0 and '
            f'{FOV_COUNT * rows_per_fov - 1}'
        )
    fov_id = vertical_row_from_bottom // rows_per_fov
    return (
        (fov_id - reference_fov) * inter_fov_delay_seconds
    )


def point_time_offset_seconds(
    vertical_row_from_bottom: int,
    range_m: float,
    speed_of_sound_m_s: float,
    inter_fov_delay_seconds: float = DEFAULT_INTER_FOV_DELAY_SECONDS,
    rows_per_fov: int = DEFAULT_ROWS_PER_FOV,
    reference_fov: int = 2,
) -> float:
    """Return estimated echo reception time relative to the frame header.

    The Sonar 3D-15 header timestamp is the start of FOV 2 transmission.
    FOVs are acquired from bottom to top, with ``rows_per_fov`` image rows
    in each acquisition.
    """
    if speed_of_sound_m_s <= 0.0 or not math.isfinite(speed_of_sound_m_s):
        raise ValueError('speed of sound must be a positive finite value')
    if range_m < 0.0 or not math.isfinite(range_m):
        raise ValueError('range must be a non-negative finite value')

    transmission_offset = point_transmit_time_offset_seconds(
        vertical_row_from_bottom,
        inter_fov_delay_seconds,
        rows_per_fov,
        reference_fov,
    )
    echo_delay = 2.0 * range_m / speed_of_sound_m_s
    return transmission_offset + echo_delay


def vertical_row_from_ros_xyz(
    x: float,
    y: float,
    z: float,
    image_rows: int = DEFAULT_IMAGE_ROWS,
    vertical_fov_degrees: float = DEFAULT_VERTICAL_FOV_DEGREES,
) -> int:
    """Recover a bottom-origin image row from a point in the ROS FLU frame."""
    if image_rows < 2:
        raise ValueError('image rows must be at least 2')
    if vertical_fov_degrees <= 0.0 or not math.isfinite(vertical_fov_degrees):
        raise ValueError('vertical FOV must be a positive finite value')
    if not all(math.isfinite(value) for value in (x, y, z)):
        raise ValueError('point coordinates must be finite')

    pitch_degrees = math.degrees(math.atan2(z, math.hypot(x, y)))
    row_position = (
        (pitch_degrees + vertical_fov_degrees / 2.0)
        * (image_rows - 1)
        / vertical_fov_degrees
    )
    row = int(round(row_position))

    # Permit normal floating-point error at the two edge rows, but reject a
    # cloud that clearly is not in the configured Sonar 3D-15 geometry.
    if row < -1 or row > image_rows:
        raise ValueError(
            f'point pitch {pitch_degrees:.3f} degrees is outside the configured '
            f'{vertical_fov_degrees:.3f}-degree vertical FOV'
        )
    return min(max(row, 0), image_rows - 1)


def _xyz_unpackers(cloud: PointCloud2):
    fields_by_name = {field.name: field for field in cloud.fields}
    missing = [name for name in ('x', 'y', 'z') if name not in fields_by_name]
    if missing:
        raise ValueError(f"point cloud is missing field(s): {', '.join(missing)}")

    byte_order = '>' if cloud.is_bigendian else '<'
    unpackers = []
    for name in ('x', 'y', 'z'):
        field = fields_by_name[name]
        if field.count != 1 or field.datatype not in _FLOAT_FORMATS:
            raise ValueError(
                f"field '{name}' must be a single FLOAT32 or FLOAT64 value"
            )
        value_size = 4 if field.datatype == PointField.FLOAT32 else 8
        if field.offset < 0 or field.offset + value_size > cloud.point_step:
            raise ValueError(f"field '{name}' lies outside point_step")
        unpackers.append(
            (field.offset, struct.Struct(byte_order + _FLOAT_FORMATS[field.datatype]))
        )
    return unpackers


def add_time_field(
    cloud: PointCloud2,
    speed_of_sound_m_s: float,
    inter_fov_delay_seconds: float = DEFAULT_INTER_FOV_DELAY_SECONDS,
    image_rows: int = DEFAULT_IMAGE_ROWS,
    rows_per_fov: int = DEFAULT_ROWS_PER_FOV,
    vertical_fov_degrees: float = DEFAULT_VERTICAL_FOV_DEGREES,
    overwrite_existing: bool = False,
) -> PointCloud2:
    """Return a PointCloud2 with transmission and reception time fields.

    Existing fields and their byte representation are preserved.  Old bags do
    not contain the source image row, so it is reconstructed from the vertical
    angle of each point.  The standard Sonar 3D-15 geometry is a 64-row,
    40-degree vertical image.
    """
    if cloud.height < 0 or cloud.width < 0:
        raise ValueError('point cloud dimensions cannot be negative')
    if cloud.point_step <= 0 and cloud.height * cloud.width:
        raise ValueError('point_step must be positive for a non-empty cloud')
    if cloud.row_step < cloud.width * cloud.point_step:
        raise ValueError('row_step is smaller than the point data in one row')
    required_data_size = cloud.row_step * cloud.height
    if len(cloud.data) < required_data_size:
        raise ValueError(
            f'point cloud data has {len(cloud.data)} bytes; expected at least '
            f'{required_data_size}'
        )
    if image_rows != FOV_COUNT * rows_per_fov:
        raise ValueError(
            f'image rows must equal four FOVs of {rows_per_fov} rows each'
        )

    # Validate shared timing parameters even for an empty cloud.
    point_time_offset_seconds(
        0,
        0.0,
        speed_of_sound_m_s,
        inter_fov_delay_seconds,
        rows_per_fov,
    )
    xyz_unpackers = _xyz_unpackers(cloud)
    byte_order = '>' if cloud.is_bigendian else '<'
    time_packer = struct.Struct(byte_order + 'f')

    fields_by_name = {field.name: field for field in cloud.fields}
    existing_time = fields_by_name.get(TIME_FIELD_NAME)
    existing_transmit_time = fields_by_name.get(TRANSMIT_TIME_FIELD_NAME)
    existing_timing_fields = [
        field for field in (existing_time, existing_transmit_time)
        if field is not None
    ]
    if existing_timing_fields and not overwrite_existing:
        names = ', '.join(repr(field.name) for field in existing_timing_fields)
        raise ValueError(
            f'point cloud already has timing field(s) {names}; use '
            'overwrite_existing to replace them'
        )
    for field in existing_timing_fields:
        if (
            field.datatype != PointField.FLOAT32
            or field.count != 1
            or field.offset < 0
            or field.offset + time_packer.size > cloud.point_step
        ):
            raise ValueError(
                f"existing '{field.name}' field must be one FLOAT32 value "
                'inside point_step'
            )

    new_fields = list(cloud.fields)
    next_offset = (cloud.point_step + 3) & ~3
    if existing_time is None:
        time_offset = next_offset
        next_offset += time_packer.size
        new_fields.append(PointField(
            name=TIME_FIELD_NAME, offset=time_offset,
            datatype=PointField.FLOAT32, count=1))
    else:
        time_offset = existing_time.offset
    if existing_transmit_time is None:
        transmit_time_offset = next_offset
        next_offset += time_packer.size
        new_fields.append(PointField(
            name=TRANSMIT_TIME_FIELD_NAME, offset=transmit_time_offset,
            datatype=PointField.FLOAT32, count=1))
    else:
        transmit_time_offset = existing_transmit_time.offset

    append_fields = next_offset > cloud.point_step
    new_point_step = next_offset if append_fields else cloud.point_step
    new_row_step = (
        cloud.width * new_point_step if append_fields else cloud.row_step
    )
    output_data = (
        bytearray(new_row_step * cloud.height)
        if append_fields else bytearray(cloud.data)
    )

    source_data = memoryview(cloud.data)
    for row_index in range(cloud.height):
        for column_index in range(cloud.width):
            source_offset = (
                row_index * cloud.row_step + column_index * cloud.point_step
            )
            if append_fields:
                destination_offset = (
                    row_index * new_row_step + column_index * new_point_step
                )
                output_data[
                    destination_offset:destination_offset + cloud.point_step
                ] = source_data[
                    source_offset:source_offset + cloud.point_step
                ]
            else:
                destination_offset = source_offset

            x, y, z = (
                unpacker.unpack_from(source_data, source_offset + field_offset)[0]
                for field_offset, unpacker in xyz_unpackers
            )
            try:
                image_row = vertical_row_from_ros_xyz(
                    x,
                    y,
                    z,
                    image_rows=image_rows,
                    vertical_fov_degrees=vertical_fov_degrees,
                )
                range_m = math.sqrt(x * x + y * y + z * z)
                relative_transmit_time = point_transmit_time_offset_seconds(
                    image_row,
                    inter_fov_delay_seconds,
                    rows_per_fov,
                )
                relative_time = point_time_offset_seconds(
                    image_row,
                    range_m,
                    speed_of_sound_m_s,
                    inter_fov_delay_seconds,
                    rows_per_fov,
                )
            except ValueError:
                # Keep malformed/non-finite points in their original position,
                # while explicitly marking their reconstructed time unavailable.
                relative_time = math.nan
                relative_transmit_time = math.nan
            time_packer.pack_into(
                output_data, destination_offset + time_offset, relative_time
            )
            time_packer.pack_into(
                output_data,
                destination_offset + transmit_time_offset,
                relative_transmit_time,
            )

    result = PointCloud2()
    result.header = cloud.header
    result.height = cloud.height
    result.width = cloud.width
    result.fields = new_fields
    result.is_bigendian = cloud.is_bigendian
    result.point_step = new_point_step
    result.row_step = new_row_step
    result.data = bytes(output_data)
    result.is_dense = cloud.is_dense
    return result
