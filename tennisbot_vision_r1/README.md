# TennisBot vision R1
Existing Ubuntu 24.04 / ROS Jazzy / Raspberry Pi 4 / IMX708. No changes to movement nodes. Uses upstream camera_ros (not a custom camera driver). Camera ROS integration is not yet verified; the working system libcamera must not be replaced blindly.

## Install detector
From the extracted directory: `python3 install_into_workspace.py ~/TennisBot/tennisbot_ws`.
Then source `/opt/ros/jazzy/setup.bash`, cd to workspace and run `rosdep install --from-paths src/tennisbot_vision --ignore-src -r -y`, `colcon build --symlink-install --packages-select tennisbot_vision`, `source install/setup.bash`.

## Camera
Check `ros2 pkg executables camera_ros` and `apt-cache policy ros-jazzy-camera-ros libcamera-dev`. If unavailable, prefer building camera_ros against the already working system libcamera. See https://github.com/christianrauch/camera_ros for supported version and build instructions. Do not install an alternative libcamera or run rosdep for the camera without checking dependency resolution. System library headers must match installed runtime. Source release must support installed libcamera API; otherwise use a matching release. No camera driver included in this archive.
Start `ros2 run camera_ros camera_node --ros-args -r __node:=camera -p width:=1280 -p height:=720` once installed. Verify `/camera/image_raw` and `/camera/camera_info` and encoding, frame ID, stamp, rate. Camera parameter names and supported formats can vary by release. No assumed calibration or frame rate. Stop other camera clients first. No root ROS process; resolve device permissions if necessary.

## Detector
`ros2 run tennisbot_vision ball_detector_node --ros-args --params-file src/tennisbot_vision/config/vision.yaml`
Input `/camera/image_raw` sensor_msgs/Image, converted to BGR8 via cv_bridge. Output `/vision/balls_2d` vision_msgs/Detection2DArray, best effort depth 1, original image timestamp/frame, full-resolution pixel bbox, class tennis_ball, score is heuristic shape quality, not probability. Pose fields are unused; do not interpret as 3D. Empty array means processed image had no candidates; no fresh output means unavailable, never assume no balls. Diagnostic `/vision/status` reliable. Optional `/vision/debug_image` best effort enabled by YAML. Parameters are startup-only. Single threaded processing, latest queued frame only, rejects stale/future-dated images. Consumers must independently check source stamp. No tracking IDs, metric coordinates, motor commands or movement.
HSV values and shape thresholds are initial assumptions. Touching, occluded, distant and motion-blurred balls can be missed; circular green objects can be false positives. Calibration and actual court testing required. Use matching CameraInfo and camera-to-base transform in next localization node; approximate ball diameter 67 mm, not a fixed focal length. Autofocus changes may affect calibration. 
Pure tests `PYTHONPATH=. python3 -m unittest discover -s tests -v`. ROS runtime and hardware not verified.
