#!/bin/bash
source /opt/ros/jazzy/setup.bash
cd /mnt/c/Users/aqidR/neck_body_ros2_ws && source install/setup.bash
export ROS_DOMAIN_ID=58
pkill -9 -f 'gz sim'; pkill -9 -f parameter_bridge; pkill -9 -f joint_command_relay; pkill -9 -f robot_state_publisher; sleep 1
colcon build >/dev/null 2>&1; source install/setup.bash
ros2 launch neck_body_description gazebo.launch.py gz_args:='-s -r -v 1 empty.sdf' rviz:=false gui:=false > /tmp/gz2.log 2>&1 &
for i in $(seq 1 60); do ros2 control list_controllers 2>/dev/null | grep -q "joint_trajectory_controller.*active" && break; sleep 1; done
for target in "0.0 0.3 0.5" "-0.5 0.0 -0.3"; do
 set -- $target
 ros2 action send_goal /joint_trajectory_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{trajectory: {joint_names: [lower_pitch_joint, upper_pitch_joint, head_yaw_joint], points: [{positions: [$1, $2, $3], time_from_start: {sec: 2}}]}}" | grep -E "error_code|status"
 sleep 1; echo "target $target"; timeout 5 ros2 topic echo --once /joint_states --field position 2>/dev/null | head -2
 timeout 3 ros2 topic echo --once /joint_states --field name 2>/dev/null | head -2
done
for k in 1 2 3; do timeout 3 ros2 topic echo --once /joint_states --field position | head -1; sleep 1; done
kill -TERM %1; sleep 2; pkill -9 -f 'gz sim'; pkill -9 -f parameter_bridge; pkill -9 -f joint_command_relay; pkill -9 -f robot_state_publisher
