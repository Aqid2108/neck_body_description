#!/bin/bash
# Headless end-to-end test: Gazebo + controllers, synthetic "manual" posing -> recorder -> files -> playback
source /opt/ros/jazzy/setup.bash
cd /mnt/c/Users/aqidR/neck_body_ros2_ws
colcon build >/dev/null 2>&1 || { echo BUILD_FAIL; exit 1; }
source install/setup.bash
export ROS_DOMAIN_ID=57
pkill -9 -f 'gz sim'; pkill -9 -f parameter_bridge; pkill -9 -f joint_command_relay; pkill -9 -f motion_; pkill -9 -f robot_state_publisher; ros2 daemon stop >/dev/null 2>&1; sleep 1
OUT=/tmp/nb_rec; rm -rf $OUT
ros2 launch neck_body_description gazebo.launch.py gz_args:='-s -r -v 1 empty.sdf' rviz:=false gui:=false > /tmp/gz.log 2>&1 &
LP=$!
for i in $(seq 1 60); do ros2 control list_controllers 2>/dev/null | grep -q "joint_trajectory_controller.*active" && break; sleep 1; done
ros2 control list_controllers
echo "--- joint_states sample"; timeout 5 ros2 topic echo --once /joint_states | head -12
# recorder on gazebo's /joint_states
ros2 run neck_body_description motion_recorder.py --ros-args -p output_dir:=$OUT -p name:=demo -p use_sim_time:=true > /tmp/rec.log 2>&1 &
RP=$!
sleep 2
# simulate a person dragging sliders: publish /joint_commands like joint_state_publisher_gui does
python3 - <<'PY'
import rclpy, math, time
from sensor_msgs.msg import JointState
rclpy.init(); n=rclpy.create_node('fake_gui'); p=n.create_publisher(JointState,'/joint_commands',10)
t0=time.time()
while time.time()-t0<6.0:
    t=time.time()-t0; m=JointState(); m.header.stamp=n.get_clock().now().to_msg()
    m.name=['lower_pitch_joint','upper_pitch_joint','head_yaw_joint']
    m.position=[-0.4*math.sin(t), 0.2-0.4*math.sin(0.5*t), 0.6*math.sin(1.3*t)]
    p.publish(m); time.sleep(0.1)
PY
sleep 1
ros2 service call /motion_recorder/stop std_srvs/srv/Trigger
sleep 1; kill -TERM $RP; sleep 2
cat /tmp/rec.log | tail -8
ls -la $OUT/demo $OUT/demo/bag
head -3 $OUT/demo/demo.csv; tail -2 $OUT/demo/demo.csv
ros2 bag info $OUT/demo/bag | grep -E "Duration|Count|Topic"
echo "--- playback through joint_trajectory_controller (yaml file)"
timeout 60 ros2 run neck_body_description motion_player.py --ros-args -p file:=$OUT/demo/demo.yaml -p mode:=trajectory 2>&1 | tail -3
echo '--- playback from rosbag folder'
timeout 60 ros2 run neck_body_description motion_player.py --ros-args -p file:=$OUT/demo/bag -p mode:=trajectory -p speed:=2.0 2>&1 | tail -2
echo "--- final state vs last recorded point"
timeout 5 ros2 topic echo --once /joint_states --field position
tail -1 $OUT/demo/demo.csv
echo "--- also publish YAML directly with ros2 topic pub"
timeout 8 ros2 topic pub --once /joint_trajectory_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory "$(cat $OUT/demo/demo.yaml)" | tail -1
kill -TERM $LP; sleep 3; pkill -f "gz sim"; pkill -f parameter_bridge; pkill -f joint_command_relay; true
grep -iE "error|fail" /tmp/gz.log | grep -v -i "warn" | head -10
cp -r $OUT/demo /mnt/c/Users/aqidR/neck_body_ros2_ws/src/neck_body_description/recordings/demo_gazebo
echo '--- RViz-mode check: display.launch with sliders, home pose'
ros2 launch neck_body_description display.launch.py rviz:=false > /tmp/disp.log 2>&1 &
DP=$!; sleep 8
timeout 5 ros2 topic echo --once /joint_states --field position
timeout 5 ros2 run tf2_ros tf2_echo world head_link 2>&1 | grep -m2 -E "Translation|Rotation"
kill -TERM $DP; sleep 2; pkill -f joint_state_publisher; pkill -f robot_state_publisher
echo '--- RViz-mode playback from json (gui off)'
ros2 launch neck_body_description display.launch.py rviz:=false gui:=false > /tmp/disp2.log 2>&1 &
DP=$!; sleep 4
timeout 60 ros2 run neck_body_description motion_player.py --ros-args -p file:=$OUT/demo/demo.json -p speed:=4.0 2>&1 | tail -1
kill -TERM $DP; sleep 2; pkill -f robot_state_publisher
grep -iE "error" /tmp/disp.log /tmp/disp2.log | head -5
echo DONE
