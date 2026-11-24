"""Rewrite a ROS 2 bag with Sonar 3D-15 transmission/reception times."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
import time

from rclpy.serialization import deserialize_message, serialize_message
import rosbag2_py
from sensor_msgs.msg import PointCloud2

from sonar3d.point_timestamps import (
    add_time_field,
    DEFAULT_IMAGE_ROWS,
    DEFAULT_ROWS_PER_FOV,
    DEFAULT_VERTICAL_FOV_DEGREES,
    HIGH_FREQUENCY_INTER_FOV_DELAY_SECONDS,
    LOW_FREQUENCY_INTER_FOV_DELAY_SECONDS,
)
import yaml


DEFAULT_TOPIC = '/sonar_point_cloud'
DEFAULT_SPEED_OF_SOUND_M_S = 1491.0


def _bag_metadata(input_bag: Path) -> dict:
    metadata_path = input_bag / 'metadata.yaml'
    if not metadata_path.is_file():
        raise ValueError(f"'{input_bag}' is not a ROS 2 bag directory")
    with metadata_path.open('r', encoding='utf-8') as stream:
        content = yaml.safe_load(stream) or {}
    try:
        return content['rosbag2_bagfile_information']
    except (KeyError, TypeError) as error:
        raise ValueError(f"cannot read bag metadata from '{metadata_path}'") from error


def _topic_message_count(metadata: dict, topic_name: str) -> int | None:
    for entry in metadata.get('topics_with_message_count', []):
        topic_metadata = entry.get('topic_metadata', {})
        if topic_metadata.get('name') == topic_name:
            return int(entry.get('message_count', 0))
    return None


def rewrite_bag(
    input_bag: Path,
    output_bag: Path,
    *,
    topic_name: str = DEFAULT_TOPIC,
    speed_of_sound_m_s: float = DEFAULT_SPEED_OF_SOUND_M_S,
    inter_fov_delay_seconds: float = LOW_FREQUENCY_INTER_FOV_DELAY_SECONDS,
    image_rows: int = DEFAULT_IMAGE_ROWS,
    rows_per_fov: int = DEFAULT_ROWS_PER_FOV,
    vertical_fov_degrees: float = DEFAULT_VERTICAL_FOV_DEGREES,
    storage_id: str | None = None,
    overwrite_existing: bool = False,
) -> tuple[int, int]:
    """Stream all messages and add both acoustic epochs to each sonar point."""
    input_bag = input_bag.expanduser().resolve()
    output_bag = output_bag.expanduser().resolve()
    if output_bag.exists():
        raise ValueError(
            f"output path '{output_bag}' already exists; choose a new path"
        )
    if input_bag == output_bag:
        raise ValueError('input and output bags must be different')

    metadata = _bag_metadata(input_bag)
    cloud_count = _topic_message_count(metadata, topic_name)
    if cloud_count == 0:
        raise ValueError(f"bag contains no messages on topic '{topic_name}'")

    source_storage_id = str(metadata.get('storage_identifier', '')).strip()
    selected_storage_id = storage_id or source_storage_id
    if not selected_storage_id:
        raise ValueError('could not determine the bag storage identifier')

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(
            uri=str(input_bag), storage_id=source_storage_id
        ),
        rosbag2_py.ConverterOptions('', ''),
    )
    topics = reader.get_all_topics_and_types()
    matching_topics = [topic for topic in topics if topic.name == topic_name]
    if not matching_topics:
        raise ValueError(f"bag has no topic named '{topic_name}'")
    if matching_topics[0].type != 'sensor_msgs/msg/PointCloud2':
        raise ValueError(
            f"topic '{topic_name}' has type '{matching_topics[0].type}', not "
            'sensor_msgs/msg/PointCloud2'
        )

    output_bag.parent.mkdir(parents=True, exist_ok=True)
    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(
            uri=str(output_bag), storage_id=selected_storage_id
        ),
        rosbag2_py.ConverterOptions('', ''),
    )
    for topic in topics:
        writer.create_topic(topic)

    messages_copied = 0
    clouds_modified = 0
    started_at = time.monotonic()
    last_progress_at = started_at

    try:
        while reader.has_next():
            topic, serialized_data, bag_timestamp_ns = reader.read_next()
            if topic == topic_name:
                cloud = deserialize_message(serialized_data, PointCloud2)
                cloud = add_time_field(
                    cloud,
                    speed_of_sound_m_s=speed_of_sound_m_s,
                    inter_fov_delay_seconds=inter_fov_delay_seconds,
                    image_rows=image_rows,
                    rows_per_fov=rows_per_fov,
                    vertical_fov_degrees=vertical_fov_degrees,
                    overwrite_existing=overwrite_existing,
                )
                serialized_data = serialize_message(cloud)
                clouds_modified += 1

            writer.write(topic, serialized_data, bag_timestamp_ns)
            messages_copied += 1

            now = time.monotonic()
            if now - last_progress_at >= 5.0:
                print(
                    f'Copied {messages_copied:,} messages; modified '
                    f'{clouds_modified:,} point clouds...',
                    file=sys.stderr,
                    flush=True,
                )
                last_progress_at = now
    except Exception:
        print(
            f"Rewrite stopped. Partial output remains at '{output_bag}'.",
            file=sys.stderr,
        )
        raise
    finally:
        # rosbag2 finalizes its metadata when the writer is destroyed.
        del writer

    elapsed = time.monotonic() - started_at
    print(
        f"Wrote '{output_bag}' in {elapsed:.1f} s: copied "
        f'{messages_copied:,} messages and added acoustic timing to '
        f'{clouds_modified:,} point clouds.'
    )
    return messages_copied, clouds_modified


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            'Copy a ROS 2 bag and add FLOAT32 transmit_time and time fields to '
            'each Sonar 3D-15 point. They are the transmission and estimated '
            'echo-reception epochs in seconds relative to the PointCloud2 '
            'header stamp.'
        )
    )
    parser.add_argument('input_bag', type=Path, help='source ROS 2 bag directory')
    parser.add_argument(
        'output_bag', type=Path, help='new destination bag directory'
    )
    parser.add_argument('--topic', default=DEFAULT_TOPIC)
    parser.add_argument(
        '--mode',
        choices=('low', 'high'),
        default='low',
        help=(
            'sonar mode used for the recording; selects the nominal inter-FOV '
            'delay (default: %(default)s)'
        ),
    )
    parser.add_argument(
        '--speed-of-sound',
        type=float,
        default=DEFAULT_SPEED_OF_SOUND_M_S,
        metavar='M_PER_S',
        help='speed of sound used in the recording (default: %(default)s)',
    )
    parser.add_argument(
        '--inter-fov-delay',
        type=float,
        default=None,
        metavar='SECONDS',
        help='override the mode-specific time between FOV transmissions',
    )
    parser.add_argument(
        '--vertical-fov',
        type=float,
        default=DEFAULT_VERTICAL_FOV_DEGREES,
        metavar='DEGREES',
        help='recorded vertical FOV (default: %(default)s)',
    )
    parser.add_argument(
        '--image-rows',
        type=int,
        default=DEFAULT_IMAGE_ROWS,
        help='range-image row count (default: %(default)s)',
    )
    parser.add_argument(
        '--rows-per-fov',
        type=int,
        default=DEFAULT_ROWS_PER_FOV,
        help='vertical rows in one acquisition (default: %(default)s)',
    )
    parser.add_argument(
        '--storage-id',
        help='destination storage plugin (default: same as input)',
    )
    parser.add_argument(
        '--overwrite-existing-time',
        action='store_true',
        help="replace an existing FLOAT32 'time' field",
    )
    return parser


def main(args=None) -> int:
    parsed = _parser().parse_args(args)
    if parsed.inter_fov_delay is not None:
        inter_fov_delay = parsed.inter_fov_delay
    elif parsed.mode == 'high':
        inter_fov_delay = HIGH_FREQUENCY_INTER_FOV_DELAY_SECONDS
    else:
        inter_fov_delay = LOW_FREQUENCY_INTER_FOV_DELAY_SECONDS
    try:
        rewrite_bag(
            parsed.input_bag,
            parsed.output_bag,
            topic_name=parsed.topic,
            speed_of_sound_m_s=parsed.speed_of_sound,
            inter_fov_delay_seconds=inter_fov_delay,
            image_rows=parsed.image_rows,
            rows_per_fov=parsed.rows_per_fov,
            vertical_fov_degrees=parsed.vertical_fov,
            storage_id=parsed.storage_id,
            overwrite_existing=parsed.overwrite_existing_time,
        )
    except (RuntimeError, ValueError, OSError) as error:
        print(f'error: {error}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
