"""RViz only: robot_state_publisher + joint_state_publisher_gui sliders.

  ros2 launch neck_body_description_v2 display.launch.py            # pose with sliders
  ros2 launch neck_body_description_v2 display.launch.py gui:=false # let a player / bag drive /joint_states
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('neck_body_description_v2')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    robot_description = ParameterValue(
        Command(['xacro ', PathJoinSubstitution([pkg, 'urdf', 'neck_body.urdf.xacro'])]),
        value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='Start joint_state_publisher_gui sliders'),
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             parameters=[PathJoinSubstitution([pkg, 'config', 'home_pose.yaml'])],
             condition=IfCondition(gui)),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(rviz),
             arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'neck_body.rviz'])]),
    ])
