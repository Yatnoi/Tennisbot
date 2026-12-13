# TennisBot ROS motion revision R1 — V4 hardware, no mock runtime

This upgrades the two previously delivered ROS 2 Jazzy packages. It is a production-oriented source revision, not production-validated software. No firmware changes and no message/topic/service ABI changes. No actual ROS runtime or STM32 hardware was available. Keep motor power disconnected during installation and initial checks.

## Why revise

- The old cmd_vel node rejected wheel limits over 200 RPM, even if YAML was edited. Now up to 467 RPM is accepted (direct drive assumed). The operating limit is configurable.
- Motor command leases now expire from the original source timestamp, not the arrival of a repeated message. Out-of-order/duplicate messages do not renew a lease. Monotonic deadlines are checked before each motor write, and ROS clock age is checked too. cmd_vel publishes at most once per unique input stamp. A one-shot safety zero on stale cmd_vel remains; it is a new zero command, not a continuation of motion, and may delay disarm by its own 300 ms lease. Neither watchdog is a certified stop mechanism.
- No geometry confirmation Boolean. Default geometry is 80 mm nominal diameter, 135 mm assumed contact-centre spacing; confirm loaded dimensions and signs before driving. Positive, finite dimensions still validated.
- No mandatory separate allow_drive confirmation; default true. Optional false remains useful for passive commissioning. ARM still required through service, and requires READY, valid encoder/calibration, disabled gate and accepted voltage cap. Repeated ARM requests while already armed do not renew lease. Expected not-ready condition returns refusal without latching a host fault; actual faults still latch. No automatic rearm or fault clearing.
- Encoder invalidation after feedback started now latches loss of continuity rather than silently restarting from new counts. V4 has no boot counter, so some resets can still be indistinguishable. Odometry must be discarded after faults/restarts. No guarantee of stopping distance; zero is coast.

## Installation

Stop all motor processes first. Extract and run:

```
python3 install_revision.py ~/TennisBot/tennisbot_ws
cd ~/TennisBot/tennisbot_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-up-to tennisbot_hardware tennisbot_control
source install/setup.bash
ros2 pkg executables tennisbot_hardware
ros2 pkg executables tennisbot_control
```

Installer can upgrade the previous complete installations or use the original installers for empty packages. It backs up existing source/config files under `revision_backups/` before replacing them. It refuses partial installs or a different WheelCommand schema. Review/merge any custom YAML from the backup. No new ROS dependencies. Original package metadata and interface stay unchanged on upgrade.

## Configuration and operating envelope

`src/tennisbot_hardware/config/motors.yaml` and `src/tennisbot_control/config/control.yaml`:

- 0.040 m wheel radius, 0.135 m track, direct drive, left +1/right -1 (verify).
- 25 Hz motor/control update rate, 0.20 s body command timeout, 0.30 s original wheel-command lease, 0.15 s worker deadline.
- 200 RPM initial wheel and motor operating ceiling, matching V4 default, not a permanent hardcoded commissioning limit. 1.5 m/s body and 2 rad/s yaw design limits. At 200 RPM the effective straight-line cap is 0.838 m/s. At 360 RPM it is 1.508 m/s before the 1.5 m/s body cap.
- After validating the motor/driver, wheel mechanics, loaded speed/current/temperature, acceleration and stopping distance: set V4 `max_rpm` via the existing commissioning utility, `max_motor_rpm` in motors.yaml and `max_wheel_rpm` in cmd_vel_node's YAML section consistently (e.g. 360). Source supports up to 467 RPM, V4 firmware hard command limit. Do not set the ROS cap higher than the actual V4 configuration. This revision does NOT read the firmware max_rpm parameter ID because the complete V4 implementation is unavailable; verify readback using the existing utility. Do not automatically raise voltage to reach a target. The independently accepted configured Vq ceiling stays 1.0 V until validated; voltage mode is not current control. Firmware defaults/configuration are RAM-only and commissioning is separate.
- Odometry plausibility ceiling 550 RPM matches documented V4 measured overspeed threshold (not an authorized speed). If gear ratio changes, revisit wheel limits.
- V4 command watchdog 200 ms, encoder freshness 20 ms, driver faults, overspeed and local stall checks remain. No phase-current/temperature feedback or independent hardware watchdog in documented V4. Physical cutoff and commissioning are still required.

## Node contracts (unchanged)

`/cmd_vel` TwistStamped (base_link; x m/s, z rad/s) -> `/wheel_commands` WheelCommand (left/right rad/s, original source stamp) -> motor node. `/wheel_states` JointState -> odometry node -> `/odom` and TF `odom -> base_link`. `/motor/status` and `/odom/status` DiagnosticArray. `/motor/arm` and `/motor/stop` Trigger services. The future mission manager calls ARM once after successful preflight and then continuously publishes fresh commands including zero during deliberate idle. STOP on mission termination or safety event. If upstream stops publishing, motor node disarms, requiring another explicit ARM (not automatic). Only one command producer and one motor I2C owner. Do not run old commissioning scripts concurrently. No time-limited normal operation.

Launch later, after hardware commissioning, with each node's actual YAML using `--ros-args --params-file ...`; no launch file yet. The motor node will not run without both V4 STM32s. Do not enable powered operation merely because the packages build. Check diagnostic state and odometry freshness in future planner; no obstacle avoidance is implemented here.

## Verification

Pure Python unit tests (5 protocol tests and 8 kinematics tests) and Python compile checks. No ROS build, real I2C transactions, hardware-in-loop test, motor loading or electrical validation here. In particular the inherited V4 config layout, state flags and count encoding are assumptions pending verification with actual firmware. The `ros2` services are not an independent safety system. ROS packages installed on the Pi must still be built and tested.
