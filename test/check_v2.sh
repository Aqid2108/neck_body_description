#!/bin/bash
source /opt/ros/jazzy/setup.bash
cd "$(dirname "$0")/.."
source install/setup.bash
P=$(ros2 pkg prefix neck_body_description_v2)/share/neck_body_description_v2
xacro $P/urdf/neck_body.urdf.xacro > /tmp/nb.urdf && check_urdf /tmp/nb.urdf
xacro $P/urdf/neck_body.urdf.xacro use_gazebo:=true > /tmp/nbg.urdf && check_urdf /tmp/nbg.urdf | tail -1
gz sdf -p /tmp/nbg.urdf > /tmp/nb.sdf && echo SDF_OK links=$(grep -c "<link " /tmp/nb.sdf) joints=$(grep -c "<joint " /tmp/nb.sdf)
