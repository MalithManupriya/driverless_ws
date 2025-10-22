from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
import os

def generate_launch_description():
    
    # Gazebo launch
    gazebo_launch = ExecuteProcess(
        cmd=['gazebo', '--verbose', 'worlds/closed_track.world', '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so'],
        output='screen'
    )
    
    # Spawn robot
    spawn_robot = ExecuteProcess(
        cmd=['ros2', 'run', 'gazebo_ros', 'spawn_entity.py', '-entity', 'track_robot', '-file', 'src/driverless_subsystem/models/differential_robot.sdf', '-x', '3', '-y', '0', '-z', '0.1'],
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
        RegisterEventHandler(
            OnProcessExit(
                target_action=gazebo_launch,
                on_exit=[spawn_robot]
            )
        ),
        cone_detector,
        midline_planner,
        pure_pursuit
    ])