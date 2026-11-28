"""Gazebo + robot + walking person.

ros2 launch followmap_bringup sim.launch.py world:=office gui:=false rviz:=true
"""
import os
import re

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    gazebo_share = FindPackageShare('followmap_gazebo')
    sim_time = {'use_sim_time': True}

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('gazebo_ros'), 'launch', 'gazebo.launch.py'])),
        launch_arguments={
            'world': [PathJoinSubstitution([gazebo_share, 'worlds', LaunchConfiguration('world')]),
                      '.world'],
            'gui': LaunchConfiguration('gui'),
            'params_file': PathJoinSubstitution([gazebo_share, 'config', 'gazebo.yaml']),
        }.items())

    # gazebo_ros2_control re-parses the URDF as a YAML parameter value, and a ": " inside
    # an XML comment breaks that, so strip the comments.
    xacro_file = os.path.join(get_package_share_directory('followmap_description'),
                              'urdf', 'robot.urdf.xacro')
    urdf = re.sub(r'<!--.*?-->', '', xacro.process_file(xacro_file).toxml(), flags=re.DOTALL)

    # Spawned at the world origin, so that SLAM's map frame == the world frame.
    # The name must match <ignore_obstacles> in the worlds.
    spawn = Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
                 arguments=['-topic', 'robot_description', '-entity', 'followmap_robot',
                            '-timeout', '60'])
    controllers = Node(package='controller_manager', executable='spawner', output='screen',
                       arguments=['joint_state_broadcaster', 'diff_drive_controller'])

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='corridor',
                              choices=['corridor', 'l_junction', 'office', 'cluttered']),
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='false'),
        gazebo,
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[sim_time, {'robot_description': urdf}]),
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[controllers])),
        Node(package='rviz2', executable='rviz2', parameters=[sim_time],
             arguments=['-d', PathJoinSubstitution(
                 [FindPackageShare('followmap_bringup'), 'rviz', 'sim.rviz'])],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
