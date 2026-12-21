# neck_body_description

ROS 2 description packages for the robot neck designed in Fusion 360 (project MORE-TEA).

| Package | Fusion design | Notes |
|---|---|---|
| [`src/neck_body_description_v2`](src/neck_body_description_v2) | **NECK BODY Updated** | Version 2: real servos, profiles and new head. Start here. |
| [`src/neck_body_description`](src/neck_body_description) | NECK BODY | Version 1, kept as it was. |

Each package has its own `urdf/`, `meshes/`, `launch/`, `config/` and `tools/` folders, so the two never clash.
`test/` holds the check scripts (`check.sh` for v1, `check_v2.sh` for v2).

## Quick start (Ubuntu 24.04 + ROS 2 Jazzy, WSL is fine)

```bash
mkdir -p ~/neck_ws && cd ~/neck_ws
git clone https://github.com/Aqid2108/neck_body_description.git .
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash

ros2 launch neck_body_description_v2 display.launch.py   # RViz + joint sliders
ros2 launch neck_body_description_v2 gazebo.launch.py    # Gazebo physics + sliders
```

Full guide (joints, limits, recording/playback, using the URDF in your own launch file, regenerating
from Fusion): [`src/neck_body_description_v2/README.md`](src/neck_body_description_v2/README.md).
