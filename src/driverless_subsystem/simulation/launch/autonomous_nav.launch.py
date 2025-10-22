from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    
    # Gazebo launch
    gazebo_launch = ExecuteProcess(
        cmd=['gazebo', '--verbose', 'worlds/closed_track.world', '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so'],
        output='screen'
    )
    
    # Spawn robot
    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-entity', 'track_robot', '-file', 'models/differential_robot/model.sdf', '-x', '3', '-y', '0', '-z', '0.1'],
        output='screen'
    )
    
    # Cone Detector
    cone_detector = Node(
        package='driverless_subsystem',
        executable='cone_detector',
        name='cone_detector',
        output='screen'
    )
    
    # Midline Planner
    midline_planner = Node(
        package='driverless_subsystem',
        executable='midline_planner',
        name='midline_planner',
        output='screen'
    )
    
    # Pure Pursuit Controller
    pure_pursuit = Node(
        package='driverless_subsystem',
        executable='pure_pursuit_controller',
        name='pure_pursuit_controller',
        output='screen'
    )
    
    return LaunchDescription([
        gazebo_launch,
        spawn_robot,
        cone_detector,
        midline_planner,
        pure_pursuit
    ])