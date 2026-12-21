# neck_body_description_v2

ROS 2 (Jazzy) URDF/xacro, meshes, RViz + Gazebo launch files and motion record/playback tools for
the **NECK BODY Updated** Fusion 360 design (version 2 of the neck, with the real STS3215 servos,
aluminium profiles and the new head included). Version 1 is the sibling package
[`neck_body_description`](../neck_body_description).

```
base_link ──lower_pitch_joint──> lower_neck_link ──upper_pitch_joint──> upper_neck_link ──head_yaw_joint──> head_link
```

| URDF joint | Fusion joint | Axis | Limits (rad) | Home |
|---|---|---|---|---|
| `lower_pitch_joint` | Revolute 4 | -Y | -1.571 … 1.571 (assumed) | 0 |
| `upper_pitch_joint` | Revolute 1 | -Y | -3.142 … 0.175 (from Fusion) | 0 |
| `head_yaw_joint` | Revolute 8 | +Z | -1.571 … 1.571 (assumed) | 0 |

Joint angle 0 = Fusion joint value 0, and positive angles turn the same way as in Fusion.

| URDF link | What is in it (Fusion occurrences) | Mass |
|---|---|---|
| `base_link` | stand, servo base, 30 mm profile, base servo | 0.51 kg |
| `lower_neck_link` | servo rotate bracket, servo base, 50 mm profile, lower servo | 0.17 kg |
| `upper_neck_link` | merge/servo base, upper servo | 0.11 kg |
| `head_link` | wrist, wrist servo, new head + head core, PCB holder, headpiece connector | 0.42 kg |

## Build

```bash
# Ubuntu 24.04 with ROS 2 Jazzy (WSL works, Windows 11 shows RViz/Gazebo through WSLg)
mkdir -p ~/neck_ws && cd ~/neck_ws
git clone https://github.com/Aqid2108/neck_body_description.git .
source /opt/ros/jazzy/setup.bash
colcon build --packages-select neck_body_description_v2
source install/setup.bash
```

## Run

**RViz + sliders** (pose the neck by hand):
```bash
ros2 launch neck_body_description_v2 display.launch.py
```

**Gazebo + ros2_control + RViz + sliders** (physics; sliders drive `joint_trajectory_controller`):
```bash
ros2 launch neck_body_description_v2 gazebo.launch.py
# headless: gz_args:='-s -r -v 2 empty.sdf' rviz:=false
```

**Command a joint from the terminal** (Gazebo running):
```bash
ros2 topic pub --once /joint_trajectory_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
  "{joint_names: [head_yaw_joint], points: [{positions: [0.5], time_from_start: {sec: 1}}]}"
```

**Use the model in your own launch file:**
```python
Command(['xacro ', PathJoinSubstitution([FindPackageShare('neck_body_description_v2'), 'urdf', 'neck_body.urdf.xacro'])])
```
xacro arguments: `use_gazebo:=true` adds ros2_control + the Gazebo plugin, `fix_to_world:=false` drops the
`world` link so you can attach `base_link` to your own robot.

## Record and play back a motion

Same tools as v1, in a second terminal while a launch file is running:
```bash
ros2 run neck_body_description_v2 motion_recorder.py --ros-args -p name:=wave   # Ctrl+C to stop
ros2 run neck_body_description_v2 motion_player.py --ros-args -p file:=~/neck_body_recordings/wave/wave.json
```
Add `-p use_sim_time:=true` in Gazebo, `-p mode:=trajectory` to play through the controller,
`-p speed:=2.0` / `-p loop:=true` for playback options. Recordings land in `~/neck_body_recordings/<name>/`
as `.json`, `.csv`, `.yaml` (a `JointTrajectory`) and a rosbag.

## Check the model

```bash
bash test/check_v2.sh    # from the repo root: xacro -> check_urdf -> gz sdf
```

## Assumptions to review

- **Joint limits:** Fusion only had limits on Revolute 1. The other two default to ±90° (`--limit` in
  `tools/generate_urdf.py`); set them to your real range before using the real hardware.
- **Head parts:** `new head`, `PCB Holder` and `Headpiece Connector` are not jointed to anything in Fusion
  (they don't move when the wrist turns there). They are attached to `head_link` here. The hidden `motor cover`
  body and the empty `STS3215_ROS`/`SERVO ROTATE v1` shells are left out.
- **Mass:** Fusion had every body as Steel. Printed parts are rescaled to PLA (1.24 g/cm³), each STS3215 servo
  is 55 g, aluminium profiles 2.70 g/cm³ (total ≈ 1.2 kg). Change with `python3 tools/generate_urdf.py --density <g/cm3>`.
- **Effort/velocity:** Feetech STS3215 at 12 V (2.9 N·m, 4.7 rad/s).
- **Collision** meshes are the same parts tessellated coarser.
- Axes were measured by turning each joint in Fusion (residual to the Fusion joint origin < 1e-12 cm).

## Regenerate from Fusion

1. Open **NECK BODY Updated** in Fusion with every joint at 0 and run `tools/fusion_export.py`
   (Utilities > Scripts and Add-ins). It nudges each joint, restores it, writes `meshes/` and `config/fusion_export.json`.
2. `python3 tools/generate_urdf.py` rewrites `urdf/neck_body.urdf.xacro` and `config/home_pose.yaml`.
