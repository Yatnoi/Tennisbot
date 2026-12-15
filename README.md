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
| `tennisbot_ws/src/tennisbot_base/` | Wheel motors, odometry, arm servo, bench tool |
| `tennisbot_ws/src/tennisbot_vision/` | Ball and people detection |
| `tennisbot_ws/src/tennisbot_mission/` | Ball retrieval (later the main loop) |
| `tennisbot_ws/src/tennisbot_bringup/` | Launch files (not written yet) |
| `tennisbot_ws/patches/` | Local changes to third-party code |
| `firmware/` | STM32 motor controller sketch |
| `docs/history/` | Notes from earlier revisions |

All base settings (motor addresses, voltages, speed limit, wheel size, servo pin) are in one file: `tennisbot_ws/src/tennisbot_base/config/base.yaml`.

## Setup

System packages:

```bash
sudo apt install python3-smbus2 python3-lgpio
sudo usermod -aG dialout $USER    # GPIO access for the servo; log out and back in afterwards
```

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

## Running

Every command below needs `source install/setup.bash` first. `CONFIG` stands for `src/tennisbot_base/config/base.yaml`.

**Base.** On start it configures, calibrates and arms the motors. The wheels move about 2 cm during calibration.

```bash
ros2 run tennisbot_base base_node --ros-args --params-file CONFIG
```

| Interface | Purpose |
|-----------|---------|
| `/cmd_vel` (Twist) | Drive. The robot coasts if no command arrives for 0.5 s |
| `/odom`, TF `odom -> base_link` | Wheel odometry |
| `/base/status` | Motor state, faults, speeds |
| `/base/estop`, `/base/enable` (Trigger) | Stop and stay stopped; resume |

**Test moves** (base must be running):

```bash
ros2 run tennisbot_base move forward 0.5    # metres
ros2 run tennisbot_base move turn 90        # degrees, positive = left
```

**Arm servo:**

```bash
ros2 run tennisbot_base arm_node --ros-args --params-file CONFIG
ros2 service call /arm/close std_srvs/srv/Trigger
ros2 service call /arm/open std_srvs/srv/Trigger
```

**Motor bench tool.** Stop `base_node` first; only one program can use the motors.

```bash
ros2 run tennisbot_base motor_cli status        # read-only
ros2 run tennisbot_base motor_cli config        # read-only, shows all firmware settings
ros2 run tennisbot_base motor_cli drive 60 60   # wheel RPM for 2 s (calibrates first)
ros2 run tennisbot_base motor_cli stop
```

**Vision.** The camera runs at 1920x1080 (full-width view), RGB888, 10 fps; settings are in `src/tennisbot_vision/config/camera.yaml`. Tennis balls are found by colour (HSV) on every frame. People are found by YOLO, only while switched on, because it is expensive.

```bash
ros2 run camera_ros camera_node --ros-args -r __node:=camera --params-file src/tennisbot_vision/config/camera.yaml
ros2 run tennisbot_vision ball_detector_node --ros-args --params-file src/tennisbot_vision/config/vision.yaml
ros2 service call /vision/people/enable std_srvs/srv/SetBool "{data: true}"    # false to stop
```

| Topic | Contents |
|-------|----------|
| `/vision/balls_2d` | Ball candidates in pixels, every frame |
| `/vision/balls_3d` | Confirmed balls in metres (needs a camera calibration) |
| `/vision/people` | People in pixels, 2 per second while enabled |
| `/vision/debug_image` | Camera image with balls (red/amber) and people (blue) drawn on |

Measured on the Pi 4, as a share of one core: camera about 30%, vision about 80% with people detection off and about 150% with it on. With it on, balls run at about 8 fps instead of 10.

**People detection setup** (once). The model export needs Ultralytics in its own environment; ONNX Runtime goes in a separate folder so it cannot replace the numpy that ROS uses.

```bash
sudo apt install python3-venv python3-pip
python3 -m venv ~/yolo_export
~/yolo_export/bin/pip install --extra-index-url https://download.pytorch.org/whl/cpu ultralytics onnxruntime
mkdir -p ~/yolo_models && cd ~/yolo_models
~/yolo_export/bin/yolo export model=yolo11n.pt format=onnx imgsz=416 opset=12 simplify=True
mv yolo11n.onnx yolo11n_416.onnx
~/yolo_export/bin/pip install --no-deps --target ~/.local/tennisbot_py onnxruntime==1.32.0 flatbuffers protobuf
echo 'export PYTHONPATH=$HOME/.local/tennisbot_py:$PYTHONPATH' >> ~/.bashrc
```

YOLO11n is from Ultralytics and is licensed under AGPL-3.0.

**Ball retrieval** (base, arm, camera and vision must be running). Finds the nearest ball, drives to it, drives the last stretch blind once the ball is under the camera, closes the arm, then backs off and looks to check it was caught. Settings are in `src/tennisbot_mission/config/retrieve.yaml`.

```bash
ros2 run tennisbot_mission retrieve_node --ros-args --params-file src/tennisbot_mission/config/retrieve.yaml
ros2 service call /retrieve/start std_srvs/srv/Trigger
ros2 service call /retrieve/cancel std_srvs/srv/Trigger     # stops the robot
ros2 topic echo /retrieve/state
```

Add `-p dry_run:=true` to see its decisions in the log without it driving or moving the arm.

## Tests

```bash
cd tennisbot_ws/src/tennisbot_base && python3 -m pytest test      # uses simulated motor controllers
cd tennisbot_ws/src/tennisbot_vision && python3 -m pytest test
cd tennisbot_ws/src/tennisbot_mission && python3 -m pytest test    # retrieval against a simulated robot
python3 -m flake8 tennisbot_ws/src                                  # style check, from the repo root
```
