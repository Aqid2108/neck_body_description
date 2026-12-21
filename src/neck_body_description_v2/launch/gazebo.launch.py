"""Gazebo (gz sim Harmonic) + ros2_control + RViz, with sliders that drive the simulated joints.

  ros2 launch neck_body_description_v2 gazebo.launch.py
  ros2 launch neck_body_description_v2 gazebo.launch.py gui:=false   # leave the controller to a player
  ros2 launch neck_body_description_v2 gazebo.launch.py gz_args:='-s -r -v 2 empty.sdf' rviz:=false gui:=false  # headless

The joint_state_publisher_gui publishes to /joint_commands; joint_command_relay.py turns those
slider values into JointTrajectory commands for joint_trajectory_controller. The real joint
states come from joint_state_broadcaster on /joint_states (that is what the recorder records).
"""
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('neck_body_description_v2')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    gz_args = LaunchConfiguration('gz_args')
    robot_description = ParameterValue(
        Command(['xacro ', PathJoinSubstitution([pkg, 'urdf', 'neck_body.urdf.xacro']),
                 ' use_gazebo:=true']),
        value_type=str)

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())

    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-topic', 'robot_description', '-name', 'neck_body', '-z', '0.0'])

    jsb = Node(package='controller_manager', executable='spawner',
               arguments=['joint_state_broadcaster'])
    jtc = Node(package='controller_manager', executable='spawner',
               arguments=['joint_trajectory_controller'])

    return LaunchDescription([
        # lets gz resolve package://neck_body_description_v2/meshes/...
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
                                  PathJoinSubstitution([pkg, '..'])),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('gz_args', default_value='-r -v 2 empty.sdf',
                              description="gz sim args; '-s -r -v 2 empty.sdf' = headless"),
        gz,
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description, 'use_sim_time': True}]),
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[jtc])),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             parameters=[PathJoinSubstitution([pkg, 'config', 'home_pose.yaml'])],
             condition=IfCondition(gui),
             remappings=[('joint_states', 'joint_commands')]),
        Node(package='neck_body_description_v2', executable='joint_command_relay.py',
             parameters=[{'use_sim_time': True}]),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(rviz),
             arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'neck_body.rviz'])],
             parameters=[{'use_sim_time': True}]),
    ])
