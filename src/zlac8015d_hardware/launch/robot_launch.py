#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    # Get package directory
    pkg_dir = get_package_share_directory('zlac8015d_hardware')
    
    # Launch arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    port_name = LaunchConfiguration('port_name', default='/dev/ttyUSB0')
    fake_mode = LaunchConfiguration('fake_mode', default='false')
    
    # Robot description from URDF file
    urdf_file = os.path.join(pkg_dir, 'robot.urdf.xacro')
    robot_description_content = Command([
        'xacro ', urdf_file, 
        ' port_name:=', port_name,
        ' baud_rate:=115200',
        ' slave_id:=1',
        ' wheel_radius:=0.1',
        ' encoder_resolution:=4096',
        ' fake_mode:=', fake_mode
    ])
    
    # Robot State Publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_description': robot_description_content,
        }]
    )

    # Controller Manager
    controller_manager = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[
            {
                'use_sim_time': use_sim_time,
                'robot_description': robot_description_content,
            },
            os.path.join(pkg_dir, 'config', 'diffdrive_controller.yaml')
        ],
        output='screen'
    )

    # Spawn Joint State Broadcaster
    spawn_joint_state = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen'
    )

    # Spawn Diff Drive Controller
    spawn_diff_drive = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['diffdrive_controller', '--controller-manager', '/controller_manager'],
        output='screen'
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation time'
        ),
        DeclareLaunchArgument(
            'port_name',
            default_value='/dev/ttyUSB0',
            description='Serial port name for ZLAC8015D (e.g., /dev/ttyUSB0)'
        ),
        DeclareLaunchArgument(
            'fake_mode',
            default_value='false',
            description='Enable fake mode for testing without hardware (true/false)'
        ),
        robot_state_publisher,
        controller_manager,
        spawn_joint_state,
        spawn_diff_drive,
    ])
