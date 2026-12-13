# TennisBot

A ball-boy robot: it finds tennis balls, collects one at a time, and pushes it back to the player.

## Hardware

- Raspberry Pi 4 (Ubuntu 24.04, ROS 2 Jazzy)
- Two ROB-27477 BLDC wheel motors, each with its own STM32 + DRV8313 controller on I2C (`0x10` left, `0x11` right)
- 80 mm wheels, 135 mm track
- IMX708 camera on the roof
- MPU6500 IMU
- SG90 servo closing the ball chamber arm (signal on physical pin 23)

## Layout

| Folder | Contents |
|--------|----------|
| `tennisbot_ws/src/` | ROS 2 packages |
| `tennisbot_ws/patches/` | Local changes to third-party code |
| `firmware/` | STM32 motor controller sketch |
| `tools/` | Standalone motor bench tool (no ROS needed) |
| `docs/history/` | Notes from earlier revisions |

## Setup

The camera driver is third-party and is not stored in this repository. Clone it at the tested commit and apply the local patch:

```bash
cd tennisbot_ws/src
git clone https://github.com/christianrauch/camera_ros.git
cd camera_ros
git checkout 809e39e2982458032579cbcb6bca2e029a7bc157
git apply ../../patches/camera_ros_stamp_now.patch
```

Build:

```bash
cd tennisbot_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Bench-testing the motors without ROS

```bash
cd tools
python3 motor_controller.py status
python3 -m pytest test_motor_controller.py
```

Do not run the bench tool while the ROS motor node is running; they share the I2C bus.
