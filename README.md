# Sonar 3D-15 ROS Driver

## Overview

This package provides a ROS 2 driver for the **Water Linked Sonar 3D-15**, a real-time multibeam imaging sonar. The sonar streams 3D range images over UDP multicast, which are decoded and published as standard ROS messages:

- 3D point clouds: `sensor_msgs/PointCloud2` on `/sonar_point_cloud`, with
  `x`, `y`, `z`, `intensity`, and per-point `time` fields
- Raw internal IMU samples: `sensor_msgs/Imu` on `/sonar/imu/data_raw`, stamped per sample

The driver listens to RIP1 multicast packets, extracts and parses `RangeImage` protobuf messages, and converts the sonar data into formats usable by standard ROS visualization and processing tools.

---

## Features

- Receives and decodes **RIP1/RIP2** packets via UDP multicast
- Publishes point clouds at real-time rates using the sensor acquisition timestamp
- Reconstructs the echo reception time of every point from its FOV and range
- Enables and publishes the sonar's 100 Hz `ImuBatch` output in ROS FLU coordinates
- Publishes the static `sonar_frame` to `sonar_imu_frame` transform
- Does not advertise or publish a 2D sonar image topic
- Automatically enables sonar acoustics and udp multicast on startup
- Compatible with ROS 2 (tested on **Jazzy**)

---

## Topics

| Topic               | Message Type              | Description                        |
|--------------------|---------------------------|------------------------------------|
| `/sonar_point_cloud` | `sensor_msgs/PointCloud2` | 3D point cloud in ROS frame with signal `intensity`, relative `transmit_time`, and relative echo-reception `time` in seconds |
| `/sonar/imu/data_raw` | `sensor_msgs/Imu` | Raw specific force and rate of turn at 100 Hz |

The internal IMU is located at `(-0.022, +0.046, +0.003)` metres from the
point-cloud origin after converting Water Linked FRD coordinates to ROS FLU.
The raw packet has no orientation estimate, so the ROS message marks orientation
as unavailable.

### Per-point timestamps

The cloud header uses the encoded Protobuf timestamp, corrected by the optional
sonar-to-ROS clock offset. Water Linked defines that timestamp as the start of
FOV 2 transmission. Every point also contains two `FLOAT32` timing fields:

```text
transmit_time = (floor(vertical_row_from_bottom / 16) - 2) * inter_fov_delay
time = transmit_time + 2 * range / speed_of_sound
```

Both values are in seconds relative to `PointCloud2.header.stamp`; therefore
the absolute transmission and estimated echo-reception epochs are
`header.stamp + transmit_time` and `header.stamp + time`. The live
driver uses the speed of sound carried in each `RangeImage`. The nominal
In automatic mode (the default), the driver uses 0.025 seconds for the reported
5 Hz low-frequency mode and 0.00625 seconds for the reported 20 Hz
high-frequency mode. A non-negative `inter_fov_delay` ROS parameter overrides
automatic mode. Water Linked specifies 25 ms as an average for LF, while the HF
value is a nominal estimate scaled by the 4x frame-rate ratio because the public
HF documentation does not specify its internal transmission interval. These
reconstructed times are therefore estimates, especially in HF mode.

### Add timestamps to an existing ROS bag

Build and source the package, then stream the source bag into a new bag:

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select sonar3d --symlink-install
source install/local_setup.bash

ros2 run sonar3d sonar_add_point_timestamps \
  /path/to/input_bag \
  /path/to/output_bag \
  --speed-of-sound 1491
```

For a high-frequency 20 Hz recording, add `--mode high`. An explicitly measured
or manufacturer-confirmed value can instead be supplied with
`--inter-fov-delay SECONDS`.

The input is never modified, and the output directory must not already exist.
All topics and bag timestamps are copied; only `/sonar_point_cloud` messages are
deserialized and extended. Old clouds do not contain their image rows, so the
tool reconstructs them from the Sonar 3D-15's 64-row, 40-degree vertical
geometry. Use `--vertical-fov`, `--image-rows`, or `--rows-per-fov` only if the
recording used different geometry. Run with `--help` for all options.

---

## Usage

### 1. Clone the repository into your ros2 workspace

```bash
cd ~/ros2_ws/src
git clone --recurse-submodules https://github.com/waterlinked/Sonar-3D-15-ROS-driver.git
```

### 2. Install requirements

Install requirements:

```bash
pip install -r requirements.txt
```


### 3. Set IP-address of Sonar 3D-15

Change to your sonars IP-address in the sonar3d.launch.py file:

```python
    {'IP': '192.168.194.96'},  # Change to your sonar IP, '192.168.194.96' is the fallback ip.
```
Alternatively, you can modify the default parameter in `multicast_listener.py` directly.

```python
    self.declare_parameter('IP', '192.168.194.96')#  <-- your sonar's IP here, '192.168.194.96' is the fallback ip.
```

### 4. Build the package from the root of your ros project

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select sonar3d
source install/local_setup.bash
```

### 5. Run the package

```bash
ros2 launch sonar3d sonar3d.launch.py
```

### 6. License

This package is distributed under the MIT License.
