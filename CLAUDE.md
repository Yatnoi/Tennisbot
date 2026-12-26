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
- **Arm servo:** SG90, signal on Pi physical pin 12 (GPIO18) since 2026-12-16; software PWM until the hardware PWM overlay is enabled. Tuned 2026-12-15: open 610 µs (45° up), closed 1110 µs (bottom); a shorter pulse raises the arm. If nothing drives the signal pin, it floats and the servo jitters.
- **IMU:** MPU6500 at `0x68` on I2C bus 1, mounted flat with Z up. Gyro Z zero offset is about -1.04 deg/s, with noise about 0.1 deg/s.
- **Networking:** hostname `Ballboy`. Wi-Fi was netplan + systemd-networkd. `scripts/setup_hotspot.sh` (written 2026-12-16; the owner runs it with sudo) switches to NetworkManager: home Wi-Fi first, and a `TennisBot` hotspot (robot at 10.42.0.1) whenever home Wi-Fi is out of range. Verified 2026-12-16: a laptop joined and got 10.42.0.x. It must be WPA2-only (rsn/ccmp, PMF off): with the default WPA/WPA2 mix, the Pi 4's chip turned clients away as "wrong password". The first switch-over left wlan0 unavailable until a reboot. Once the hotspot is up, it does not return to home Wi-Fi by itself (reboot, or `nmcli connection up` the home profile).
- **Known quirks:** the robot curved left on straight commands, now corrected by gyro heading hold. The left motor has failed calibration before, so `align_mv` was raised to 1500 (possibly the low battery was to blame).

## How the owner likes to work

- **MVP first.** Keep the host-side safety thin: STOP on exit or exception, one `cmd_vel` timeout, and an e-stop. The firmware does the protection. Don't add layers of validation unless asked.
- Keep steps small, with one commit each, and push to GitHub (`Yatnoi/Tennisbot`, public). Commits use the Yatnoi GitHub noreply identity.
- The owner is new to git, so explain git steps plainly.
- Ask about the hardware rather than assume.
- **Accept drift.** Heading and odometry drift are expected (wheel slip, surfaces) and fine over a few metres. Plan around visual re-acquisition and short blind stretches rather than chasing heading precision. The gyro is a nice-to-have.
- Expect backtracking. The roadmap is not fixed.
- The repo is public, so don't put secrets or personal details in it.

## Next hardware revision

The running list of hardware improvements is in `docs/next_revision.md`. Add to it whenever the owner names one.

## Roadmap

1. ✅ Cleanup and refactor: one `tennisbot_base` package (motors, odometry, arm servo, `motor_cli`), vision reformatted, style check added.
2. 🔄 Structured movement working on the real robot.
3. 🔄 **Retrieval (current):** the control loop after the approach, once the ball has left the camera's view.
4. 🔄 Main loop and return loop: running in the simulation (see Status 2026-12-25); not yet on the real robot.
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
- **Start cue (chosen 2026-12-16): a high five.** Elbow out at shoulder height, forearm up, hand beside the head, the other arm down; either hand, held about 1.5 s. The gesturing person also becomes the return target. It uses YOLO11n-pose (`~/yolo_models/yolo11n-pose_416.onnx`, about 0.35 s per check on 3 threads); the rules are in `tennisbot_vision/gestures.py`, and `gesture_probe` is the tool for trying gestures. Measured indoors at 5 m: clean skeletons (keypoint confidence 0.8 or more), detected on nearly every check while held. Overhead gestures were rejected for now: the camera is 10 cm off the floor, so the top of its view is only about 0.1 m + 0.3 × distance high, and raised hands are cut off nearer than about 7 m. Still to do: right-hand and false-trigger tests, and a crop-and-enlarge step so a player 12 m away (about 44 px tall at the model's 416 px) gets enough pixels.
- Still to test: far balls (5–14 m), several balls, a person at court distance, outdoor light. A camera calibration is still to do.

## Simulation (started 2026-12-16)

- Runs on the owner's Windows PC (RTX 5060, 32 GB) in WSL2: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic. Not on the Pi (its GPU cannot run Gazebo's renderer). Setup and use: `docs/simulation.md`.
- Package `tennisbot_sim`: `urdf/tennisbot.urdf.xacro` (simple shapes, 0.987 kg measured; `PLACEHOLDER` values to come from the owner's SolidWorks CAD), `worlds/three_courts.sdf` generated by `tools/make_courts.py` (three ITF courts side by side, nets, benches between courts, balls), `config/bridge.yaml`, `launch/sim.launch.py`, and `sim_arm_node` (same `/arm/*` services).
- Gazebo replaces `base_node` and the camera; vision and mission nodes run unchanged with `use_sim_time:=true`. **The robot uses `ROS_DOMAIN_ID=42`** (in the Pi's `~/.bashrc`); the PC simulation must use a different one (7), or it could drive the real robot over the network. An earlier version of the guide wrongly put the PC on 42 (fixed 2026-12-18).
- First run on the PC (2026-12-16): spawns, drives (0.63 m in 3 s at 0.2 m/s), arm opens and closes, camera 10 fps into ROS. Two PC-side fixes, both in `docs/simulation.md`:
  - WSL's Mesa defaulted to `llvmpipe` (CPU): Gazebo used about 10 cores and the camera ran far below 10 fps. `GALLIUM_DRIVER=d3d12` plus `MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA` (the laptop also has an AMD iGPU, which D3D12 picks by default).
  - 6 MB camera frames were too big for Fast DDS's default shared memory; about 1 in 100 reached ROS. `config/fastdds_sim.xml` (64 MB segment) via `FASTRTPS_DEFAULT_PROFILES_FILE`.
- Model reworked from the owner's measurements, photos and CAD screenshots (2026-12-16): body 120 x 192 mm (measured) from the mouth face at +60 mm back to -132 mm, rounded rear corners, caster 40 mm from the rear (measured). The arm is a U-shaped loop (about 95 mm wide) on the servo shaft about 10 mm behind the front face: 45 deg down when closed, 45 deg up when open, i.e. 90 deg of servo travel (`open_rad` 1.571). `ESTIMATE` values in the xacro came from screenshots; heights, wheel width and the mass split are still `PLACEHOLDER`.

## Retrieval (started 2026-12-15)

The owner chose to do retrieval before the remaining vision tests. The code is in `tennisbot_mission`:
- `retrieval.py` is plain Python and tested against a simulated robot. `retrieve_node` wraps it.
- Every sighting becomes a fixed floor point in the odom frame, so the last stretch, after the ball drops under the camera, is driven on odometry plus gyro heading hold.
- States: search → align → approach → blind → capture (close arm) → back off → look. If a ball is still there, it reopens the arm and retries, up to 3 attempts.

Hardware facts from the owner:
- The camera sits right at the mouth opening, 60 mm ahead of the axle centre; the chamber runs back from the mouth. The mouth is 80 mm wide (the ball is 67 mm, so about 6 mm to spare each side).
- The arm stays open while driving and closes once a ball is in the chamber.
- There is no chamber sensor, so a capture is verified by backing off and looking. A sensor can be added if that proves unreliable.
- Speeds start slow and get raised once runs are repeatable.

Still unknown or unchecked:
- `camera_x_m` = `mouth_x_m` = 0.06 m (measured).
- `focal_px` = 1420, measured with a ball at 1.00 m (95 px).
- `base.yaml` has `bus_voltage: 12.0`, but the battery is 4S (14.8–16.8 V). Check how the firmware uses it before changing it.

## Status (2026-12-26): robot back on, network moves

- The simulation work of 2026-12-25 is all committed (ba09b49). Nothing in the sim changed today.
- **Hotspot confirmed working on boot:** the owner booted the robot away from the home Wi-Fi, and `TennisBot` came up (2.4 GHz, channel 6). Windows labels it "WPA-Personal", but the profile is WPA2-only (`rsn`, see `scripts/setup_hotspot.sh`), so that label is harmless.
- The Pi's Wi-Fi hardware ID starts `d8:3a:dd` (a Raspberry Pi prefix); `ip link show wlan0` gives the full one.
- **The owner is moving the robot onto another Wi-Fi** (no access to that router's settings) and will then work from Claude in VS Code. Steps given:
  1. Join `TennisBot`, then `ssh` to 10.42.0.1.
  2. `sudo nmcli connection add type wifi ifname wlan0 con-name NAME ssid "NAME" wifi-sec.key-mgmt wpa-psk connection.autoconnect-priority 10`. The priority beats the hotspot's −10.
  3. Set the password with `read -rs P; sudo nmcli connection modify NAME wifi-sec.psk "$P"; unset P`.
  4. `sudo nmcli connection up NAME`. SSH drops here.
- **Finding the robot on a network without router access:**
  - First `ping Ballboy.local`. This needs `avahi-daemon` on the Pi, which is not yet checked.
  - Otherwise ping-sweep the /24 from Windows (async `SendPingAsync`, about 1 s), then look for the robot's hardware ID in `arp -a`.
  - It won't work on networks that keep devices from seeing each other (hotels, public hotspots).
  - If the robot can't join the network, it should fall back to the hotspot at 10.42.0.1.
  - A `scripts/find_robot.ps1` doing this was offered but not written.
- **Windows git sees mode-only changes** (`100755 → 100644`) on four scripts in the WSL checkout. Their content is unchanged, so don't commit them. Use git inside WSL, or `core.fileMode false`.

## Status (2026-12-25): the full ball-boy loop runs in the simulation

- **The loop** (`tennisbot_mission/mission.py`, tested in `test/test_mission.py`): wait at a net post facing the player → signal (`ros2 run tennisbot_mission fetch signal --player X Y` for now; the high-five cue plugs in later) → sweep only our half of the court (about 86° from a post) and count the balls → retrieve the nearest → push it to the player → repeat until the count is 0 → park beside the nearer net post on odometry → wait. Gazebo: a full round worked (3 of 3 balls, parked 5.7 cm from the start spot, waiting); a second signal started a second sweep correctly (it also counts earlier delivered balls lying on our half) but was stopped early.
- **Owner's decisions (2026-12-25):**
  - Only balls from the sweep count; a delivered ball that rolls away is the player's to pick up.
  - No check that a pushed ball reaches the player, and no pause after a push (`stop_s` and `settle_s` are 0).
  - Release no more than about 0.5 m past the service line (`deliver.release_line_x_m: 6.5` in the sim's odom frame).
  - The player position is the typed spot, not found by camera, until the cue works.
  - Parking: odometry for now. If real drift proves bad, ArUco/AprilTag cards on both net posts (different codes, low on the post, about 10–15 cm square) to fine-tune parking; needs the camera calibration.
- **Retrieval changes:** when the ball is lost it always drives blind to the remembered spot (no new search); it slows to `blind_speed` by `blind_range` (at 1.5 m/s the ball bounced out); far blind driving is capped at 0.5 m/s; a ball from the sweep must be seen again from beyond 1.5 m before it is driven to (stops false catches on ghost sightings); the after-capture miss check is 0.6 m wide.
- **Sim fixes:** cylinder wheel collisions touched the ground at their inner edges, so the robot turned about 15% more than odometry counted, which scattered the ball map; now spheres (odometry matches to about 1 mm). The player's shirt is red (yellow was detected as a ball). The ball past the service line is left out for now. `max_linear_velocity` is 1.6 in the sim; mission speeds of 1.5 m/s are sim-only: the saved base.yaml caps the real robot at 0.84 m/s (about 2 m/s only with the V4.2 launch overrides).
- **ROS domain:** until 2026-12-25 the PC sim ran on domain 42, the robot's domain (the guide had it wrong; fixed upstream 2026-12-18). It moves to 7.
- **Open:** the sim's court numbers (`mission.court_*`, `mission.other_post_y_m: 12.0`) describe the court from the start spot and will differ on a real court. Gazebo balls barely slow down, so delivered balls roll far along the baseline. Once, a return turn went quiet for about 26 s and a cancel did not show in the log; not seen again.
- **Later on 2026-12-25: faster, and random balls.**
  - **Sim settings** now live in `config/retrieve_sim.yaml`, loaded after `retrieve.yaml`: 2 m/s, braking planned at 1.0 m/s², crawl only the last 0.15 m (`crawl_m`). The model's wheel ramp is 1.26 m/s² (= `rpm_ramp` 300). `retrieve.yaml` alone is back to the real robot's slow speeds. 2 s stop after each push (`deliver.stop_s`).
  - **Random balls:** `tools/make_courts.py --random N [--seed S]`.
  - **Fixes found with random layouts** (4 of 72 fully cleared before, 65 of 72 after; a 4-ball round averages 94 s):
    - `to_base` ranged off-centre balls about 15% short (it divided by cos instead of cos² of the bearing). This changes the real robot too.
    - Map spots carry a `tol` (rough if only seen from far), and the mission removes the exact entry it fetched; stale spots had caused catches of nothing.
    - The blind drive closed the arm at once when the target was behind the robot (after a push); it now turns first.
    - The "nearer ball first" switch no longer swaps between a close pair.
    - The sweep's merge is long along the line of sight (15%) and narrow across it (3%).

## Status (2026-12-24): one-ball fetch in the simulation

- The owner's plan: one ball first (collect it, keep it in the chamber, push it to the player), then chain several balls along an optimised path, then the full loop. Manual trigger from the terminal for now; the gesture cue comes last.
- **Delivery chosen: push and brake** (`tennisbot_mission/delivery.py`, tested in `test/test_delivery.py`): face the player, carry with the arm closed, open the arm `release_m` (1.5 m) short at `push_speed_m_s` (0.4), keep driving `release_s` while the arm swings up, then stop; the wheel ramp (about 0.34 m/s²) means the ball rolls out on its own. Backs up first if it starts too close.
- `retrieve_node` now also offers `/deliver/start` and `/fetch/start` (retrieve, then deliver) and listens on `/player/point` (PointStamped, odom frame, latched). That topic is where the start cue will plug in. Manual trigger: `ros2 run tennisbot_mission fetch --player X Y`.
- **Sim world:** a player at world (12.4, -1.0) behind the centre court's near baseline, the assumed cue giver (odom (12.0, 5.0) with the default spawn). Bystanders for edge cases: opponent, coach by the centre court, players on both side courts, a walker behind the baselines, four people seated on the benches. Simple shapes; not yet checked against YOLO.
- Not yet run in Gazebo: the first fetch run is next. Watch whether the ball leaves the chamber cleanly and how far it rolls.

## Status (2026-12-18)

- **Retrieval at about 4x** (approach 0.50, blind 0.25, back-off 0.40 m/s, turn max 2.5 rad/s, search turn 0.8 rad/s): caught in 11.9 s from 0.8 m, 31 deg off. Peak 0.5 m/s, motors at 1.8 V of 3.0 V. Launch overrides only, not saved in `retrieve.yaml`.
- **Search at 1.6 rad/s failed twice:** the vision pipeline was down to about 2 frames/s (normally 10), because the Pi was overloaded (load about 4, VS Code's C/C++ extension `cpptools` indexing a firmware `.ino` used a whole core, CPU at 74 C). At 2 frames/s a 1.6 rad/s turn moves about 45 deg per frame. Keep the search turn at 0.8 rad/s, and keep heavy editor extensions off the Pi during runs.
- **Ground check rejected a real ball:** the floor-wall line in the image sloped (lower on the left), suggesting the robot or camera is tilted or rolled since the horizon was measured; distance estimates also jumped (5.3 m, then 2.2 m, for a ball about 1.4–2 m away). Worked around with `horizon_tolerance_px` 90 (launch override). Ask the owner whether the camera or robot moved; otherwise re-measure the horizon and roll.
- Firmware V4.2 is flashed (confirmed: `base_node` armed with `voltage_cap` 5.4). Lifted sweep up to 350 RPM (1.43 m/s at about 2.5 V) was steady.
- **Fetch loop works end to end (throwaway scripts in `scripts/fetch_demo/`, see its README):** fast retrieval (approach 0.80 m/s, `approach_gain` 1.5, blind 0.30, back-off 0.50, turn max 2.5, search 0.8; needs `base_node` with `voltage_cap` 5.4, `max_rpm` 467, `rpm_ramp` 300) caught a ball 1.53 m out in 9.2 s. Then: YOLO person detector, turn in 30 deg steps until someone is seen, steer on the box's bearing, distance from the feet row (0.10 x 1420 / (feet_y - 432)), stop about 1 m out, open the arm, back off 0.35 m. A second ball in view made it switch targets (target lock is weak once the ball is lost).
- **End of session 2026-12-18:** the fetch loop did a full round (ball 1.0 m out caught, person found, dropped off about 0.9 m from them) plus two returns. Failures seen: lost the person on the way (the low camera sees only legs up close; the detector flickers below its 0.4 score), so the return now keeps going 4 s on the last bearing and re-looks up to 4 times. Ideas: lower `people_min_score` to 0.3 for the return, use the pose model's ankles for distance. The fast retrieval settings are still launch overrides; ask before saving them to `retrieve.yaml` and `base.yaml`.
- **"Gyro and wheels disagree on turn direction" also appeared on the floor** during the fetch runs (not only with the wheels lifted). Turns and alignment still worked, so it may be a false alarm in `check_imu_sign` (e.g. wheel slip at fast turns), but check it next session before trusting the heading hold at speed.
- **Ball against a wall or net (to pick up next time):** came at an angle by a wall and missed 3 times. Plan: wall mode = staging point about 0.45 m straight out from the ball, turn square to the barrier, creep in, stop with the mouth at the barrier (no 55 mm push-past), back straight out. Knowing where the barrier is: (A) map: the net line from the start pose at the post (recommended for the net; still needs the start-orientation answer); (B) camera: for walls, find the floor/wall edge in the ball's image column and compare with the ball's bottom row (tilt-proof, good to about 2 m; plan: snapshots of a ball at 0, 10, 20, 30 cm from a wall, test offline, then wire in); nets are hard (see-through), would need a trained model; (C) stall or a ToF sensor: fine for walls, poor for nets.
- **Pi cleaned up (2026-12-18):** removed the VS Code C/C++ extensions (`cpptools` kept using a whole core and starved vision; firmware is edited and flashed from the PC), the ChatGPT/Codex extensions, old VS Code servers, caches and pre-repo test scripts; disk use went from 16 GB to under 10 GB. Don't reinstall C/C++ tooling on the Pi. `scripts/debloat_pi.sh` (sudo, owner runs it) clears apt/log space and disables ModemManager, fwupd, lttng, udisks2 and automatic upgrades.

## Status (2026-12-16, end of day): handover to the desktop instance

- **Power:** the robot is moving to a bench power supply instead of the 4S battery for development. Set it to exactly 12.0 V (matches `bus_voltage`, so recorded motor voltages are true) with about a 3 A limit. On the battery, `bus_voltage` 12 understates a 14.8–16.8 V pack, so the motors got 25–40% more than commanded; set it to the pack's voltage before going back.
- **Firmware V4.2 written (not flashed yet):** motor voltage ceiling 6.0 V (was 3.0 V) and at most 45% of the supply (was 25%). At 117 RPM/V, 3 V tops out at about 1.3 m/s; 5.4 V and up reach the 467 RPM limit (about 1.96 m/s). The owner wants 1.5–2 m/s. After flashing, raise `voltage_cap` in steps (for example 4.5, then 5.4 on the 12 V supply) using `speed_sweep` (wheels lifted first, then floor), and measure a motor's phase-to-phase resistance to confirm the estimated 7 ohm.
- **Runtime estimate** (4S 3500 mAh, about 40 Wh usable): about 9–12 W while working (the Pi is 6–7 W of that), so 3–3.5 h of non-stop driving or 4–5 h of play. The owner is designing a BMS (next-revision item 3).
- **Retrieval at higher speed:** caught the ball at 2x and 3x the original speeds. At 3x (approach 0.36, blind 0.20, back-off 0.30 m/s, turn max 2.0 rad/s) the retrieval part took 10 s, and the motors peaked at 1.53 V of 3.0 V. The 3x values were passed as launch overrides only; they are **not saved in `retrieve.yaml` yet** (ask the owner before committing them). Search is slow, but path planning will replace it.
- **Arm:** `closed_hold_s` 0. The ball stayed in on the last 3 runs.
- **Start cue: a high five** (see Vision). Next: right-hand and false-trigger tests, crop-and-enlarge for far players, publish the cue (and the player's floor position) from the detector, then the loop: cue → search a cone in front → retrieve → return to the player who gave the cue. The owner wants the gesturing player as the return target, which filters out people on other courts and on the benches.
- **Open design questions:**
  - **Ball against the net:** approach perpendicular to the net from a staging point about 0.5 m out, with a smaller push past the ball. The net line comes from a known start pose at the post. Needs the start-orientation convention from the owner: facing into the court, or along the net?
  - **Delivery:** push and brake, chosen 2026-12-24 (see the status above). The release distance and push speed are still to tune.
- **Simulation:** started, see the Simulation section. The owner sets up the Windows PC next, then exports numbers from SolidWorks (or a URDF via the SolidWorks to URDF Exporter add-in) to replace the `PLACEHOLDER` values in the model.
- **Pending one-time sudo tasks for the owner,** all in `scripts/setup_pi_extras.sh` (run with sudo, then reboot). After it runs, `servo.py` still needs switching to sysfs hardware PWM (with `hold_closed` back to true), and `base_node` needs to raise its own priority:
  - hardware PWM overlay for the arm,
  - CPU priority (nice) for `base_node`,
  - a 60 s hotspot fallback service, so the hotspot doesn't start at home before the home Wi-Fi is found.

## Status (2026-12-16)

- **Turns:** 45.0°, 89.0° and 179.7° after raising the slowest turn speed to 0.8 rad/s (a wheel stalled at about 6 RPM). Peak motor voltage 1.4 V of the 3.0 V cap.
- **Retrieval works repeatedly:** three captures (1.3–1.6 m, up to 21° off, one after a search), about 24 s each. Arm tuning: `push_past_m` 0.055; the arm used to land on the ball and spring back up. A 3 s `closed_hold_s` fixed that but made the servo jitter on software PWM, so on 2026-12-16 it was set to 0 (lets go 0.2 s after closing). Holding properly needs hardware PWM on pin 12. The owner wants `back_off_m` kept at 0.35.
- **Motor faults recover by themselves** in about 2 s using the stored zeros. Watchdog trips still happen when many nodes start at once (CPU load). Fix: CPU priority for `base_node`, which needs a one-time `sudo` limits entry from the owner.
- **Next:** harder retrievals (a ball directly to the right, 2–3 m away, several balls), hardware PWM for the arm, a launch file, the vision tests.
- **Firmware V4.1 flashed (2026-12-16):** both boards run `firmware/TennisBot_V4_1`. Stored zeros in `base.yaml` (left −1/247.0°, right −1/278.0°) make start-up and fault recovery instant, with no sweep. Re-measure with `motor_cli calibrate`, wheels lifted, if a motor, magnet or encoder is moved or swapped. The left motor now calibrates at 11.6–11.8 pole pairs (it used to be 11.1–11.2): check that wheel for drag.

## Status (2026-12-15)

- **First real retrieval worked:** a ball 1 m ahead was caught on the first try in 17 s. The ball went under the camera at 0.16 m and the rest was driven blind.
- **Arm:** tuned to open 610 µs and closed 1110 µs, with smooth ramps. The servo no longer pulses while closed, because software PWM on GPIO11 jitters. Moving the signal to GPIO18 (physical pin 12, hardware PWM) is the proper fix, deferred for now.
- **Turn failure:** a 180° turn struggled, then both motors latched WATCHDOG. The likely cause is the flaky IMU: a failing I2C read can block about 0.3 s. `base_node` now drops the gyro after 3 failed reads in a row. The left motor then failed recalibration on the floor; it calibrates fine with the wheels lifted.
- **Next:**
  1. Secure the IMU wiring.
  2. Lift the wheels and run `motor_cli bringup`.
  3. Start `base_node` with the robot still on the floor.
  4. Redo the turn while running `record`, to see whether the motors hit the 3.0 V cap.
  5. Then the remaining vision tests: a person at 3–5 m, far balls, several balls.
- **Lesson:** don't loop-probe I2C while `base_node` runs. A long IMU probe loop hung the whole bus, and only a power cycle freed it.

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
