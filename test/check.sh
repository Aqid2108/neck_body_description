#!/bin/bash
source /opt/ros/jazzy/setup.bash
cd /mnt/c/Users/aqidR/neck_body_ros2_ws
source install/setup.bash
P=$(ros2 pkg prefix neck_body_description)/share/neck_body_description
xacro $P/urdf/neck_body.urdf.xacro > /tmp/nb.urdf && check_urdf /tmp/nb.urdf
xacro $P/urdf/neck_body.urdf.xacro use_gazebo:=true > /tmp/nbg.urdf && check_urdf /tmp/nbg.urdf | tail -1
gz sdf -p /tmp/nbg.urdf > /tmp/nb.sdf && echo SDF_OK links=$(grep -c "<link " /tmp/nb.sdf) joints=$(grep -c "<joint " /tmp/nb.sdf)
