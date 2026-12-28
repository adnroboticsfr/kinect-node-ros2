# kinect-node-ros2 — ROS2 Foxy driver for Xbox 360 Kinect

ROS2 Foxy driver for the **Xbox 360 Kinect** (libfreenect), running on **Jetson Nano 4GB** (Ubuntu 20.04, aarch64).

Publishes:
- `/kinect/depth/image_raw` — 16UC1 depth image in millimetres (640×480)
- `/kinect/depth/camera_info` — intrinsics (fx=fy=525, cx=319.5, cy=239.5)
- `/kinect/rgb/image_raw` — RGB image (640×480), started on demand when subscribers connect
- `/kinect/rgb/camera_info`
- `/scan` — LaserScan from horizontal mid-slice (rows 232–248, FOV 57.8°, 640 rays)
- `/scan_kinect` — same as `/scan` (alias for filtering pipeline)

Subscribes:
- `/kinect/tilt` (`std_msgs/Float32`) — tilt motor control (−30° to +30°)

---

## Hardware

| Item | Detail |
|---|---|
| Sensor | Xbox 360 Kinect (PrimeSense) |
| Interface | USB 2.0 via libfreenect |
| Depth range | 0.45 m – 3.5 m |
| Horizontal FOV | 57.8° |
| LaserScan height | rows 232–248 (16 px median around vertical centre) |
| Tested on | Jetson Nano 4GB, Ubuntu 20.04, ROS2 Foxy |

---

## Dependencies

### System packages
```bash
sudo apt install libfreenect-dev python3-numpy
```

### libfreenect udev rule (required for non-root access)
```bash
sudo apt install freenect
# or manually:
echo 'SUBSYSTEM=="usb", ATTR{idVendor}=="045e", ATTR{idProduct}=="02ae", MODE="0666"' \
  | sudo tee /etc/udev/rules.d/51-kinect.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```

---

## Installation

```bash
cd ~/ros2_ws/src
git clone https://github.com/ADN-ROBOTICS-FR/kinect-node-ros2.git kinect_node_ros2
# (remplace ADN-ROBOTICS-FR par ton nom d'utilisateur GitHub)
cd ~/ros2_ws
colcon build --packages-select kinect_node_ros2 --symlink-install
source install/setup.bash
```

---

## Usage

```bash
ros2 run kinect_node_ros2 kinect_node
```

### Tilt control
```bash
ros2 topic pub /kinect/tilt std_msgs/msg/Float32 '{data: -5.0}'
```

---

## Static TF (add to your bringup)

The node publishes in the `kinect_depth` frame. Add a static transform from your robot's `base_link`:

```python
# In your launch file — Kinect at 30 cm height, 5 cm forward
Node(
    package='tf2_ros',
    executable='static_transform_publisher',
    arguments=['0.05', '0', '0.30', '0', '0', '0', 'base_link', 'kinect_depth'],
),
Node(
    package='tf2_ros',
    executable='static_transform_publisher',
    arguments=['0', '0', '0', '-1.5708', '0', '-1.5708',
               'kinect_depth', 'kinect_depth_optical'],
),
```

---

## LaserScan details

The scan is built from the median of rows 232–248 of the depth frame (16 pixels centred vertically), converted to metres, then:

1. `d_m = 1.0 / (raw * -0.0030711016 + 3.3309495161)` — libfreenect depth formula
2. Angular correction: `r = d_m / cos(angle)` — planar distance from depth along ray
3. `r = r[::-1]` — column 0 (left of image) maps to `angle_max` in ROS convention
4. Range clamp: 0.45 m – 3.5 m

```
angle_min = -0.5054 rad  (-28.9°)
angle_max = +0.5054 rad  (+28.9°)
angle_increment = 0.001578 rad
points = 640
```

---

## Performance

- Depth callback rate-limited to ~5 fps to avoid GIL starvation with ROS2 Python
- RGB stream started/stopped automatically based on subscriber count
- libfreenect event loop runs in a dedicated daemon thread, releases GIL between events

---

## License

MIT — ADN ROBOTICS FR — adnroboticsfr@gmail.com
