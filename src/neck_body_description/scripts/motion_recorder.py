#!/usr/bin/env python3
"""Record joint motion that someone poses by hand, then save it as a reusable recording.

Subscribes to a sensor_msgs/JointState topic (default /joint_states) and stores every sample.
On stop (service call or Ctrl+C) it writes, into <output_dir>/<name>/:
  <name>.json   joint_names + timestamped positions (easy to load anywhere)
  <name>.csv    time,<joint1>,<joint2>,...  (spreadsheets, MATLAB, numpy)
  <name>.yaml   a trajectory_msgs/msg/JointTrajectory message, publishable as-is with
                ros2 topic pub --once <topic> trajectory_msgs/msg/JointTrajectory "$(cat <name>.yaml)"
  bag/          rosbag2 with the recorded /joint_states, playable with `ros2 bag play`

Services (std_srvs/Trigger):
  ~/start   begin a new recording (clears the buffer)
  ~/stop    stop and write the files (the response message holds the folder path)

Parameters:
  topic        (str)   /joint_states
  output_dir   (str)   ~/neck_body_recordings
  name         (str)   '' -> recording_YYYYmmdd_HHMMSS
  autostart    (bool)  true: start recording as soon as the node runs
  formats      (str[]) [json, csv, yaml, bag]
  min_delta    (float) 0.0: skip samples whose positions moved less than this (rad) from the
                       last stored one (idle time is still kept because timestamps are kept)
"""
import csv
import json
import os
from datetime import datetime

import signal

import rclpy
import yaml
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.serialization import serialize_message
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger


class MotionRecorder(Node):
    def __init__(self):
        super().__init__('motion_recorder')
        self.declare_parameter('topic', '/joint_states')
        self.declare_parameter('output_dir', '~/neck_body_recordings')
        self.declare_parameter('name', '')
        self.declare_parameter('autostart', True)
        self.declare_parameter('formats', ['json', 'csv', 'yaml', 'bag'])
        self.declare_parameter('min_delta', 0.0)

        self.topic = self.get_parameter('topic').value
        self.formats = set(self.get_parameter('formats').value)
        self.min_delta = float(self.get_parameter('min_delta').value)
        self.recording = False
        self.samples = []   # (t_sec_since_start, {joint: pos})
        self.msgs = []      # (ros time ns, JointState) for the bag
        self.joint_names = []
        self.t0 = None
        self.n_files = 0

        self.create_subscription(JointState, self.topic, self.cb, 50)
        self.create_service(Trigger, '~/start', self.srv_start)
        self.create_service(Trigger, '~/stop', self.srv_stop)
        if self.get_parameter('autostart').value:
            self.start()
        else:
            self.get_logger().info(
                f'Ready. Call ~/start to record {self.topic}, ~/stop to save.')

    # ------------------------------------------------------------------ control
    def start(self):
        self.samples.clear()
        self.msgs.clear()
        self.joint_names = []
        self.t0 = None
        self.recording = True
        self.get_logger().info(f'Recording {self.topic} ... (Ctrl+C or ~/stop to save)')

    def srv_start(self, _req, res):
        self.start()
        res.success = True
        res.message = 'recording'
        return res

    def srv_stop(self, _req, res):
        path = self.stop_and_save()
        res.success = path is not None
        res.message = path or 'nothing recorded'
        return res

    # ------------------------------------------------------------------ data
    @staticmethod
    def stamp_ns(msg):
        return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec

    def cb(self, msg: JointState):
        if not self.recording or not msg.name:
            return
        ns = self.stamp_ns(msg) or self.get_clock().now().nanoseconds
        if self.t0 is None:
            self.t0 = ns
            self.joint_names = list(msg.name)
            self.get_logger().info(f'First sample, joints: {self.joint_names}')
        pos = dict(zip(msg.name, msg.position))
        for j in pos:
            if j not in self.joint_names:
                self.joint_names.append(j)
        if self.samples and self.min_delta > 0.0:
            last = self.samples[-1][1]
            if all(abs(pos[j] - last.get(j, pos[j])) < self.min_delta for j in pos):
                return
        if self.samples:  # carry over joints missing from this message
            pos = {**self.samples[-1][1], **pos}
        t = (ns - self.t0) / 1e9
        if self.samples and t <= self.samples[-1][0]:
            return  # out-of-order / duplicate stamp
        self.samples.append((t, pos))
        self.msgs.append((ns, msg))

    # ------------------------------------------------------------------ output
    def stop_and_save(self):
        self.recording = False
        if len(self.samples) < 2:
            self.get_logger().warn('Fewer than 2 samples recorded, nothing saved.')
            return None
        name = self.get_parameter('name').value or datetime.now().strftime('recording_%Y%m%d_%H%M%S')
        if self.n_files and self.get_parameter('name').value:
            name = f'{name}_{self.n_files}'
        self.n_files += 1
        out = os.path.join(os.path.expanduser(self.get_parameter('output_dir').value), name)
        os.makedirs(out, exist_ok=True)
        names = self.joint_names
        rows = [(t, [p.get(j, 0.0) for j in names]) for t, p in self.samples]
        written = []

        if 'json' in self.formats:
            f = os.path.join(out, name + '.json')
            with open(f, 'w') as fh:
                json.dump({
                    'format': 'neck_body_motion/v1',
                    'source_topic': self.topic,
                    'recorded_at': datetime.now().isoformat(timespec='seconds'),
                    'units': {'time': 's', 'position': 'rad'},
                    'joint_names': names,
                    'duration': rows[-1][0],
                    'points': [{'t': round(t, 6), 'positions': [round(x, 6) for x in p]}
                               for t, p in rows],
                }, fh, indent=1)
            written.append(f)

        if 'csv' in self.formats:
            f = os.path.join(out, name + '.csv')
            with open(f, 'w', newline='') as fh:
                w = csv.writer(fh)
                w.writerow(['time'] + names)
                for t, p in rows:
                    w.writerow([f'{t:.6f}'] + [f'{x:.6f}' for x in p])
            written.append(f)

        if 'yaml' in self.formats:
            f = os.path.join(out, name + '.yaml')
            pts = []
            for t, p in rows:
                ns = int(round((t + 1.0) * 1e9))  # +1 s: time to reach the start pose
                pts.append({'positions': [round(x, 6) for x in p],
                            'time_from_start': {'sec': ns // 1_000_000_000,
                                                'nanosec': ns % 1_000_000_000}})
            with open(f, 'w') as fh:
                fh.write('# trajectory_msgs/msg/JointTrajectory (times shifted +1 s so the\n'
                         '# controller has time to reach the first pose)\n')
                yaml.safe_dump({'joint_names': names, 'points': pts}, fh,
                               default_flow_style=None, sort_keys=False)
            written.append(f)

        if 'bag' in self.formats:
            try:
                import rosbag2_py
                bag_dir = os.path.join(out, 'bag')
                writer = rosbag2_py.SequentialWriter()
                writer.open(rosbag2_py.StorageOptions(uri=bag_dir, storage_id='sqlite3'),
                            rosbag2_py.ConverterOptions('cdr', 'cdr'))
                meta = dict(name=self.topic, type='sensor_msgs/msg/JointState',
                            serialization_format='cdr')
                try:  # Jazzy+ requires an id
                    tm = rosbag2_py.TopicMetadata(id=0, **meta)
                except TypeError:  # Humble
                    tm = rosbag2_py.TopicMetadata(**meta)
                writer.create_topic(tm)
                for ns, m in self.msgs:
                    writer.write(self.topic, serialize_message(m), ns)
                del writer
                written.append(bag_dir)
            except Exception as e:  # rosbag2 optional; other formats still saved
                self.get_logger().error(f'rosbag2 write failed: {e}')

        self.get_logger().info(
            f'Saved {len(rows)} samples, {rows[-1][0]:.2f} s, joints {names} ->\n  ' +
            '\n  '.join(written))
        return out


def main():
    rclpy.init()
    node = MotionRecorder()
    # also save when killed with SIGTERM (e.g. by ros2 launch or a process manager)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.recording:
            node.stop_and_save()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
