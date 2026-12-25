# Simulation (Gazebo)

The simulation runs on a Windows PC, not the Pi: Gazebo needs a desktop GPU to render
the 1080p camera. It uses the same versions as the robot (Ubuntu 24.04, ROS 2 Jazzy)
with Gazebo Harmonic, the Gazebo release paired with Jazzy.

Gazebo stands in for the hardware: its diff-drive plugin replaces `base_node`
(`/cmd_vel` in, `/odom` out), its camera and IMU publish `/camera/image_raw` and
`/imu/data`, and `sim_arm_node` offers the same `/arm/open` and `/arm/close`. The
vision and mission nodes run unchanged.

## 1. Set up the PC (once)

### Ubuntu in WSL2

In PowerShell **as administrator**:

```powershell
wsl --install -d Ubuntu-24.04
```

Restart when asked, then open "Ubuntu 24.04" from the Start menu and choose a
username and password. Keep the NVIDIA driver up to date on Windows (do not install
one inside Ubuntu).

Point OpenGL at the NVIDIA GPU. Without this, Mesa falls back to `llvmpipe`, which
renders on the CPU: Gazebo then used about 10 cores and the camera managed one
frame every few seconds. Forcing D3D12 alone picked the laptop's integrated AMD
GPU, hence the adapter name. In Ubuntu:

```bash
echo "export GALLIUM_DRIVER=d3d12" >> ~/.bashrc
echo "export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA" >> ~/.bashrc
source ~/.bashrc
sudo apt update && sudo apt install -y mesa-utils
glxinfo -B | grep -i "renderer"     # should say D3D12 (NVIDIA GeForce ...)
```

### ROS 2 Jazzy and Gazebo

In Ubuntu:

```bash
sudo apt install -y software-properties-common curl git
sudo add-apt-repository -y universe
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update
sudo apt install -y ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-xacro \
    ros-jazzy-cv-bridge ros-jazzy-vision-msgs python3-colcon-common-extensions python3-opencv
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
# Keep the simulation from talking to the real robot on the same Wi-Fi:
echo "export ROS_DOMAIN_ID=7" >> ~/.bashrc
source ~/.bashrc
gz sim shapes.sdf       # a test world should open; close it when it does
```

`ROS_DOMAIN_ID` matters: a simulation on the same channel as the robot, on the same
network, could send `/cmd_vel` to the real robot. **The robot uses domain 42** (set in
the Pi's `~/.bashrc`), so the PC must use anything else; 7 here. If the PC was set up
with 42 (an earlier version of this guide said so), change it:

```bash
sed -i 's/^export ROS_DOMAIN_ID=42$/export ROS_DOMAIN_ID=7/' ~/.bashrc && source ~/.bashrc
```

### The code

```bash
git clone https://github.com/Yatnoi/Tennisbot.git ~/TennisBot
cd ~/TennisBot/tennisbot_ws
colcon build --symlink-install --packages-select tennisbot_sim tennisbot_vision tennisbot_mission tennisbot_base
echo "source ~/TennisBot/tennisbot_ws/install/setup.bash" >> ~/.bashrc
# Let 1080p camera frames (about 6 MB each) through ROS 2 shared memory:
echo "export FASTRTPS_DEFAULT_PROFILES_FILE=~/TennisBot/tennisbot_ws/src/tennisbot_sim/config/fastdds_sim.xml" >> ~/.bashrc
source ~/.bashrc
```

The Fast DDS profile matters: with the default 0.5 MB shared-memory segment the
frames fell back to UDP, and only about 1 in 100 reached ROS. Every terminal that
runs a ROS node needs it, which `~/.bashrc` takes care of.

`git pull` then `colcon build` again picks up later changes.

## 2. Run it

```bash
ros2 launch tennisbot_sim sim.launch.py
```

Gazebo opens with three courts side by side, a few balls on the centre court, and
TennisBot beside the centre court's right net post, facing into the court.
Drive it by hand from a second terminal:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard     # sudo apt install ros-jazzy-teleop-twist-keyboard
```

Run the robot's own nodes against it, with `use_sim_time` so they follow
Gazebo's clock (each in its own terminal, from `~/TennisBot/tennisbot_ws`):

```bash
ros2 run tennisbot_vision ball_detector_node --ros-args \
    --params-file src/tennisbot_vision/config/vision.yaml -p use_sim_time:=true
ros2 run tennisbot_mission retrieve_node --ros-args \
    --params-file src/tennisbot_mission/config/retrieve.yaml \
    --params-file src/tennisbot_mission/config/retrieve_sim.yaml -p use_sim_time:=true
ros2 service call /retrieve/start std_srvs/srv/Trigger
```

`retrieve_sim.yaml` holds the sim's fast settings (2 m/s, braking planned at 1.0 m/s²,
a 0.15 m final crawl). The model's wheels ramp at 1.26 m/s², the same as `base_node`
with `rpm_ramp: 300`. `retrieve.yaml` alone keeps the real robot's slow speeds.

Random balls: `python3 tools/make_courts.py --random 5` (from `src/tennisbot_sim`)
puts 5 balls anywhere on our half and prints a seed; `--seed N` repeats a layout and no
options goes back to the fixed list. Then `colcon build --packages-select tennisbot_sim`
and restart Gazebo.

### The ball-boy loop

The world has a player (red shirt; a yellow one was detected as a ball) just behind
the centre court's near baseline, standing in for whoever gave the start cue. With the
default spawn they are at odom (12.0, 5.0). With the camera, vision and
`retrieve_node` running as above:

```bash
ros2 run tennisbot_mission fetch signal --player 12.0 5.0   # the player's signal
ros2 run tennisbot_mission fetch --player 12.0 5.0          # the same, nearest ball only
ros2 run tennisbot_mission fetch deliver                    # push a ball already held
ros2 run tennisbot_mission fetch cancel
```

On the signal the robot:

1. **Sweeps** only our half of the court (about 86 deg from a net post; the camera
   sees 34 deg either side) and counts the balls it finds. Only those are fetched; a
   ball seen later, such as a delivered one rolling away, is the player's.
2. **Retrieves the nearest** counted ball, driving blind for the last stretch.
3. **Delivers it, push and brake:** carries it with the arm closed, opens the arm at
   1.0 m/s 1.5 m short of the player, or so that it stops about 0.5 m past the service
   line (`deliver.release_line_x_m`), and goes straight on to the next ball while
   braking. It does not check that the ball arrives.
4. Repeats from where it is until the count is 0 (a ball it fails on twice counts too).
5. **Parks beside the nearer net post** on odometry, faces the player and waits for
   the next signal.

Everything is plain Python (`retrieval.py`, `delivery.py`, `mission.py`) with tests;
tune it with the values in `retrieve.yaml` (restart `retrieve_node` to pick them up).
Speeds (2 m/s) are sim-only: the saved `base.yaml` caps the real robot at 0.84 m/s
(`max_rpm: 200`).
Known limit: two balls nearly in line from the post (within about 2 deg) and within
about 15% of each other's distance look like one ball in the sweep, so only one is
counted. Distance comes from the ball's size, which can't tell them apart from there.
Gazebo balls roll with almost no resistance, so delivered balls roll far past the
player. The court is described from the start spot (`mission.court_*`,
`mission.other_post_y_m`); those numbers fit the sim and will differ on a real court.

Two sim helpers: move a ball with
`gz service -s /world/three_courts/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --req "name: 'ball0', position: {x: 3.4, y: -3.0, z: 0.0335}"`,
and see the true positions with `gz topic -e -n 1 -t /world/three_courts/dynamic_pose/info`.

The other people (an opponent, a coach by the centre court, players on both side
courts, a walker behind the baselines and people on the benches) are there to test
people detection and the cue against. They are built from simple shapes, so check
that YOLO sees them as people before relying on them.

## 3. The world

`worlds/three_courts.sdf` is generated by `tools/make_courts.py` (ITF dimensions:
23.77 m x 10.97 m courts, 3.66 m between neighbours, net posts 0.914 m outside the
doubles lines, benches between courts). Edit the script, for example the `BALLS`
list, and rerun it rather than editing the SDF:

```bash
cd ~/TennisBot/tennisbot_ws/src/tennisbot_sim && python3 tools/make_courts.py
```

World frame: the centre court's net lies along y at x = 0; the centre court is at
y = 0, its neighbours at y = +/-14.63 m.

## 4. The robot model and the SolidWorks CAD

`urdf/tennisbot.urdf.xacro` describes the robot with simple shapes, which keep the
physics fast and stable. Measured values (wheels, track, camera, mouth, 0.987 kg,
the 120 x 192 mm body and the caster 40 mm from the rear) are in place; values
marked `ESTIMATE` were read off CAD screenshots and photos (rear corner radius,
chamber length, the U-shaped arm and its pivot), so confirm them from the CAD.
Values marked `PLACEHOLDER` (body height and ground clearance, wheel width,
caster size, mass split) should come from the CAD. Two things to export from SolidWorks:

1. **Numbers** (Tools > Evaluate > Mass Properties, with materials assigned):
   total mass and centre of mass relative to the midpoint between the wheel
   centres at floor level; outer length, width and height of the body; the
   caster or skid position; the arm hinge position, arm length and open angle.
2. **Looks** (optional): each moving part (body, one wheel, arm) as an STL, saved
   in metres, with the part's origin where the model expects it (body: floor
   point under the axle centre; wheel: its centre; arm: its hinge). Put them in
   `meshes/` and the model can use them for the visuals while keeping the simple
   shapes for collisions.

The SolidWorks to URDF Exporter add-in can write a whole model, but it needs
reference axes and frames set up for every joint; the two steps above are
simpler and enough.
