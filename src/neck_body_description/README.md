# neck_body_description

ROS 2 (Jazzy, tested in WSL Ubuntu 24.04) description, simulation and motion record/playback
for the **NECK BODY** Fusion 360 design.

```
base_link (stand) ──lower_pitch_joint──> pan_link (SERVO ROTATE)
                  ──upper_pitch_joint──> mid_link (merge)
                  ──head_yaw_joint─────> head_link (Wrist rotation + head)
```

| URDF joint | Fusion joint | Axis (base frame at zero) | Limits (rad) | Home (saved Fusion pose) |
|---|---|---|---|---|
| lower_pitch_joint | Revolute 1 | +Y | -2.356 … 0.436 | 0.436 |
| upper_pitch_joint | Revolute 2 | -Y | -2.531 … 0.698 | 0.698 |
| head_yaw_joint | Revolute 3 | (0.174, 0, 0.985), Z tilted 10° | -1.047 … 1.134 | -1.047 |

Joint angle 0 equals Fusion joint value 0, so angles map 1:1 to Fusion. The sliders and Gazebo
start in the **home** pose (the upright pose the design was saved in).

## Build

```bash
# in WSL (or any Ubuntu with ROS 2 Jazzy)
cd /mnt/c/Users/aqidR/neck_body_ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

## Run

**RViz + sliders** (pose the neck by hand):
```bash
ros2 launch neck_body_description display.launch.py
```

**Gazebo (gz sim) + ros2_control + RViz + sliders** (physics; sliders drive the
`joint_trajectory_controller` through `joint_command_relay.py`):
```bash
ros2 launch neck_body_description gazebo.launch.py
# headless: gz_args:='-s -r -v 2 empty.sdf' rviz:=false
```

## Record what you move by hand

In a second terminal while either launch is running:
```bash
ros2 run neck_body_description motion_recorder.py --ros-args -p name:=wave
# move the sliders ... then Ctrl+C (or: ros2 service call /motion_recorder/stop std_srvs/srv/Trigger)
```
In Gazebo add `-p use_sim_time:=true`. Start/stop several takes without restarting with
`-p autostart:=false` and the `~/start` / `~/stop` services.

Output in `~/neck_body_recordings/wave/`:

| File | What it is | Plays with |
|---|---|---|
| `wave.json` | joint names + `[t, positions]` | `motion_player.py`, any script |
| `wave.csv` | `time,<joint>…` | `motion_player.py`, Excel, numpy, MATLAB |
| `wave.yaml` | a `trajectory_msgs/JointTrajectory` (+1 s lead-in) | `ros2 topic pub`, any trajectory controller |
| `bag/` | rosbag2 (sqlite3) of `/joint_states` | `ros2 bag play`, `motion_player.py`, PlotJuggler, Foxglove |

## Play it back

RViz only (turn the sliders off so they don't fight the player):
```bash
ros2 launch neck_body_description display.launch.py gui:=false
ros2 run neck_body_description motion_player.py --ros-args -p file:=~/neck_body_recordings/wave/wave.json
# or straight from the bag:
ros2 bag play ~/neck_body_recordings/wave/bag
```

Gazebo / real ros2_control robot (sends one FollowJointTrajectory goal):
```bash
ros2 run neck_body_description motion_player.py --ros-args \
  -p file:=~/neck_body_recordings/wave/wave.yaml -p mode:=trajectory   # also .json, .csv or bag/
# without the player:
ros2 topic pub --once /joint_trajectory_controller/joint_trajectory \
  trajectory_msgs/msg/JointTrajectory "$(cat ~/neck_body_recordings/wave/wave.yaml)"
```
Player options: `speed:=2.0`, `loop:=true`, `action:=/<controller>/follow_joint_trajectory`.

A sample take recorded in Gazebo is in `recordings/demo_gazebo/`.

## Assumptions (from the Fusion model)

- **Links** are the three as-built revolute joints' rigid parts; components with no geometry
  (the empty `STS3215_ROS`, `SERVO BASE`, aluminium profile placeholders) and hidden bodies
  (`new head`, the servo adapter PCB) are left out. Up is +Z, as in the design.
- **Axes** were measured by turning each joint in Fusion, not read from joint metadata.
- **Mass/inertia**: Fusion had every body as *Steel*, which makes the head ~1.9 kg. The URDF
  uses the Fusion volumes and inertia tensors rescaled to **PLA, 1.24 g/cm³** (total ≈ 1.0 kg).
  Change with `python3 tools/generate_urdf.py --density <g/cm3>`. Servo mass is not added
  separately.
- **Effort/velocity**: Feetech STS3215 at 12 V (2.9 N·m, 4.7 rad/s).
- **Collision** meshes are the same parts tessellated coarser.

## Regenerate from Fusion

1. Open NECK BODY in Fusion, run `tools/fusion_export.py` (Scripts and Add-ins). It zeroes the
   joints, measures axes, writes `meshes/` and `config/fusion_export.json`, then restores
   the joints.
2. `python3 tools/generate_urdf.py` rewrites `urdf/neck_body.urdf.xacro` and `config/home_pose.yaml`.
