#!/usr/bin/env python3
"""Play back a recording made by motion_recorder.py (or any compatible file).

Accepted inputs (parameter `file`):
  *.json   neck_body_motion/v1 (joint_names + points[t, positions])
  *.csv    header: time,<joint1>,<joint2>,...
  *.yaml   trajectory_msgs/JointTrajectory (joint_names + points[positions, time_from_start])
  <dir>    a rosbag2 folder containing sensor_msgs/JointState, or a recording folder
           (the .json inside it is used)

Modes (parameter `mode`):
  joint_states  publish sensor_msgs/JointState on /joint_states at the recorded timing.
                Use with: ros2 launch neck_body_description_v2 display.launch.py gui:=false
  trajectory    send one FollowJointTrajectory goal to the joint_trajectory_controller
                (Gazebo, or a real robot running ros2_control). Waits for the result.

Other parameters:
  speed  (float) 1.0   playback speed factor (2.0 = twice as fast)
  loop   (bool)  false repeat forever
  action (str)   /joint_trajectory_controller/follow_joint_trajectory
  topic  (str)   /joint_states (joint_states mode)
  lead_in (float) 1.0  seconds to move to the first pose (trajectory mode)
"""
import csv
import json
import os
import time

import rclpy
from rclpy.executors import ExternalShutdownException
import yaml
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


def load_recording(path):
    """Return (joint_names, [(t, [positions])]) with t starting at 0."""
    path = os.path.expanduser(path)
    if os.path.isdir(path):
        jsons = [f for f in os.listdir(path) if f.endswith('.json')]
        if jsons:
            return load_recording(os.path.join(path, sorted(jsons)[0]))
        if os.path.isdir(os.path.join(path, 'bag')):
            path = os.path.join(path, 'bag')
        return load_bag(path)
    ext = os.path.splitext(path)[1].lower()
    if ext == '.json':
        d = json.load(open(path))
        names = d['joint_names']
        pts = [(p['t'], p['positions']) for p in d['points']]
    elif ext == '.csv':
        with open(path, newline='') as fh:
            r = csv.reader(fh)
            header = next(r)
            names = header[1:]
            pts = [(float(row[0]), [float(x) for x in row[1:]]) for row in r if row]
    elif ext in ('.yaml', '.yml'):
        d = yaml.safe_load(open(path))
        names = d['joint_names']
        pts = []
        for p in d['points']:
            tfs = p.get('time_from_start', {})
            pts.append((tfs.get('sec', 0) + tfs.get('nanosec', 0) * 1e-9, p['positions']))
    else:
        raise ValueError(f'Unknown recording type: {path}')
    t0 = pts[0][0]
    return names, [(t - t0, p) for t, p in pts]


def load_bag(path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=''),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    names, pts, t0 = None, [], None
    while reader.has_next():
        topic, data, ns = reader.read_next()
        if types.get(topic) != 'sensor_msgs/msg/JointState':
            continue
        m = deserialize_message(data, JointState)
        if names is None:
            names = list(m.name)
        pos = dict(zip(m.name, m.position))
        stamp = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec or ns
        t0 = stamp if t0 is None else t0
        pts.append(((stamp - t0) / 1e9, [pos.get(j, 0.0) for j in names]))
    if not pts:
        raise ValueError(f'No sensor_msgs/JointState messages in bag {path}')
    return names, pts


def to_duration(t):
    ns = int(round(t * 1e9))
    return Duration(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


class MotionPlayer(Node):
    def __init__(self):
        super().__init__('motion_player')
        self.declare_parameter('file', '')
        self.declare_parameter('mode', 'joint_states')
        self.declare_parameter('speed', 1.0)
        self.declare_parameter('loop', False)
        self.declare_parameter('topic', '/joint_states')
        self.declare_parameter('action', '/joint_trajectory_controller/follow_joint_trajectory')
        self.declare_parameter('lead_in', 1.0)
        f = self.get_parameter('file').value
        if not f:
            raise SystemExit('Set the recording: --ros-args -p file:=<path>')
        self.names, self.pts = load_recording(f)
        speed = float(self.get_parameter('speed').value)
        self.pts = [(t / speed, p) for t, p in self.pts]
        self.get_logger().info(
            f'Loaded {len(self.pts)} points, {self.pts[-1][0]:.2f} s, joints {self.names}')

    def play_joint_states(self):
        pub = self.create_publisher(JointState, self.get_parameter('topic').value, 10)
        time.sleep(0.5)  # let subscribers connect
        start = time.monotonic()
        for t, p in self.pts:
            delay = start + t - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = self.names
            msg.position = [float(x) for x in p]
            pub.publish(msg)

    def play_trajectory(self):
        client = ActionClient(self, FollowJointTrajectory, self.get_parameter('action').value)
        if not client.wait_for_server(timeout_sec=10.0):
            raise SystemExit('joint_trajectory_controller action server not available')
        lead = float(self.get_parameter('lead_in').value)
        traj = JointTrajectory()
        traj.joint_names = self.names
        for t, p in self.pts:
            pt = JointTrajectoryPoint()
            pt.positions = [float(x) for x in p]
            pt.time_from_start = to_duration(t + lead)
            traj.points.append(pt)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        fut = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut)
        handle = fut.result()
        if not handle.accepted:
            raise SystemExit('Trajectory goal rejected (check joint names and limits)')
        res = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res)
        code = res.result().result.error_code
        self.get_logger().info('Playback finished' if code == 0 else f'Controller error code {code}')

    def run(self):
        mode = self.get_parameter('mode').value
        while rclpy.ok():
            if mode == 'trajectory':
                self.play_trajectory()
            else:
                self.play_joint_states()
                self.get_logger().info('Playback finished')
            if not self.get_parameter('loop').value:
                break


def main():
    rclpy.init()
    node = MotionPlayer()
    try:
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
