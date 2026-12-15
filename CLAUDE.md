# TennisBot: notes for Claude

These are shared project notes for any Claude session (Claude Code on the Pi, the desktop app, claude.ai Projects). Read them before starting work. When you learn something new about the hardware, the plan or the status, update this file and commit it. The README covers setup and commands.

## What the robot does

A ball-boy robot. It finds tennis balls, collects one at a time and pushes each back to the player when cued.

## Hardware (confirmed by the owner)

- **Computer:** Raspberry Pi 4 (8 GB), Ubuntu 24.04, ROS 2 Jazzy.
- **Drive:** two ROB-27477 BLDC motors. Each has its own STM32F103 + DRV8313 board running SimpleFOC "V4" firmware, on I2C at `0x10` (left) and `0x11` (right). The Pi is the I2C master. The firmware source is in `firmware/`. It can be changed, but the owner would rather not.
- **Firmware behaviour:**
  - Config is held in RAM only, so every boot needs CONFIG + CALIBRATE.
  - Any latched fault, including the 200 ms watchdog, clears `calibrated`, so the motor must be recalibrated afterwards.
  - Zero RPM coasts the motor.
  - The firmware already checks the watchdog, encoder loss, nFAULT, overspeed, stall and bounds.
- **Battery:** 4S 18650 Li-ion pack (16.8 V full, 14.8 V nominal, about 12 V empty). It has **no BMS and no voltage monitoring**. On 2026-12-12 the pack ran down to about 2.5 V per cell (about 10 V), and both DRV8313 boards latched DRIVER faults at once. A low battery shows up as simultaneous DRIVER faults on both boards and failed calibrations; check the battery first. A BMS or low-voltage alarm is recommended.
- **Geometry:** 80 mm wheels, 135 mm track (measured).
- **Camera:** Arducam 12 MP IMX708 module on the roof (since 2026-12-15), mounted 100 mm off the ground for now. Autofocus is not active. 1920x1080 uses the full-width sensor mode; smaller sizes crop the view. Keep the mount pose as editable parameters. Balls leave the camera's view during the final approach, so the last stretch is driven blind.
- **Collector:** a chamber with an arm the robot closes, which holds one ball. The ball rolls along with the robot. To deliver, the robot pushes the ball toward the player hard enough to reach their racquet, but not so far that it gets in the way of collecting the rest.
- **Arm servo:** SG90, signal on Pi physical pin 23 (GPIO11, software PWM). The pulse widths in `base.yaml` are untuned.
- **IMU:** MPU6500 at `0x68` on I2C bus 1, mounted flat with Z up. Gyro Z zero offset is about -1.04 deg/s, with noise about 0.1 deg/s.
- **Known quirks:** the robot curved left on straight commands, now corrected by gyro heading hold. The left motor has failed calibration before, so `align_mv` was raised to 1500 (possibly the low battery was to blame).

## How the owner likes to work

- **MVP first.** Keep the host-side safety thin: STOP on exit or exception, one `cmd_vel` timeout, and an e-stop. The firmware does the protection. Don't add layers of validation unless asked.
- Keep steps small, with one commit each, and push to GitHub (`Yatnoi/Tennisbot`, public). Commits use the Yatnoi GitHub noreply identity.
- The owner is new to git, so explain git steps plainly.
- Ask about the hardware rather than assume.
- Expect backtracking. The roadmap is not fixed.
- The repo is public, so don't put secrets or personal details in it.

## Roadmap

1. ✅ Cleanup and refactor: one `tennisbot_base` package (motors, odometry, arm servo, `motor_cli`), vision reformatted, style check added.
2. 🔄 **Structured movement working on the real robot (current).**
3. Retrieval: the control loop after the approach, once the ball has left the camera's view.
4. Main loop and return loop (still vague).
5. Player cue. Left blank on purpose for now; keep it pluggable.

## Vision (decided 2026-12-15)

Hybrid, to save CPU on the Pi 4:
- **Tennis balls:** HSV colour detection on every frame. The camera runs at 1080p, RGB888, 10 fps, which costs about 1.1 cores for camera plus detector.
- **People:** YOLO11n (ONNX, 320 px, 2 threads), 2 per second, only while enabled through `/vision/people/enable`. It is for finding the player on the return trip.
- **Range target:** reliable ball detection from near a net post out to slightly past the service line. The far corner is about 14 m away, about 7 px at 1080p.
- **Measured costs:** YOLO11n takes 158 ms per frame on 2 threads at 320 px. OpenCV 4.6 cannot load the model, so ONNX Runtime is installed in `~/.local/tennisbot_py`, outside the system Python.
- **First real test (2026-12-15, indoors, one ball about 1–2 m away):**
  - The ball was missed at first, because its shadowed underside is very dark (V down to 20) and the logo cuts into the mask. Fixed by lowering `hsv_lower` to [23, 100, 20] and judging shape on the convex hull, plus a solidity check. After the fix it was found on 34 of 34 frames.
  - A backlit person scored 0.11 at 320 px and 0.78 at 416 px, so the model is now 416 px.
  - Yellow floor tape can give 10 px false positives with the lower V floor. Courts have white lines, so this is not fixed yet; a ground-plane size check is the fix if needed.
- Still to test: far balls (5–14 m), several balls, a person at court distance, outdoor light. A camera calibration is still to do.

## Status (2026-12-12)

- Done:
  - Gyro heading hold with a damping term (`heading_damping`).
  - `record` tool that shows which loop oscillates; it also handles turns and records motor voltage.
  - `motor_cli calibrate`.
  - Speed loop tuned (kp 0.5, voltage ramp 12000 mV/s).
  - `base_node` gives up after 3 failed bring-ups.
- Last test: during a 90° turn, both drivers faulted together. The cause was the flat battery (see above).
- Next:
  1. Recharge the pack carefully and check each cell.
  2. Power-cycle the motor boards.
  3. Lift the wheels and run `motor_cli calibrate`.
  4. Start `base_node` and record a 90° turn with `record` and `move turn 90`.
  5. Hand-test the left wheel for stiffness.
