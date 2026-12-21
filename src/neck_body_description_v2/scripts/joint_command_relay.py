#!/usr/bin/env python3
"""Forward joint_state_publisher_gui sliders (/joint_commands) to joint_trajectory_controller.

Only sends a command when a slider actually moves, so a motion_player.py playback is not
overridden by an idle GUI.
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class JointCommandRelay(Node):
    def __init__(self):
        super().__init__('joint_command_relay')
        self.declare_parameter('input_topic', '/joint_commands')
        self.declare_parameter('output_topic', '/joint_trajectory_controller/joint_trajectory')
        self.declare_parameter('move_time', 0.15)
        self.declare_parameter('tolerance', 1e-4)
        self.move_time = self.get_parameter('move_time').value
        self.tol = self.get_parameter('tolerance').value
        self.last = None
        self.pub = self.create_publisher(
            JointTrajectory, self.get_parameter('output_topic').value, 10)
        self.create_subscription(
            JointState, self.get_parameter('input_topic').value, self.cb, 10)

    def cb(self, msg: JointState):
        cur = dict(zip(msg.name, msg.position))
        if self.last is not None and all(
                abs(cur[k] - self.last.get(k, 1e9)) < self.tol for k in cur):
            return
        self.last = cur
        traj = JointTrajectory()
        traj.joint_names = list(msg.name)
        pt = JointTrajectoryPoint()
        pt.positions = list(msg.position)
        sec = int(self.move_time)
        pt.time_from_start = Duration(sec=sec, nanosec=int((self.move_time - sec) * 1e9))
        traj.points = [pt]
        self.pub.publish(traj)


def main():
    rclpy.init()
    node = JointCommandRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
