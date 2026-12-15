from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution([
        FindPackageShare('wheeled_gen3_simulation'), 'config', 'rack_docking.yaml',
    ])
    return LaunchDescription([
        DeclareLaunchArgument('cmd_vel_topic', default_value='/diff_drive_controller/cmd_vel'),
        Node(
            package='robot_tag_detection', executable='rack_tag_detector',
            parameters=[{'use_sim_time': True}], output='screen',
        ),
        Node(
            package='opennav_docking', executable='opennav_docking',
            name='docking_server', parameters=[params], output='screen',
            remappings=[
                ('cmd_vel', LaunchConfiguration('cmd_vel_topic')),
                ('detected_dock_pose', '/rack_b/dock_pose'),
            ],
        ),
        # Let DDS discover both service endpoints before the first state change.
        TimerAction(period=2.0, actions=[
            Node(
                package='nav2_lifecycle_manager', executable='lifecycle_manager',
                name='lifecycle_manager_rack_docking', output='screen',
                parameters=[{
                    'use_sim_time': True, 'autostart': True,
                    'node_names': ['docking_server'],
                }],
            ),
        ]),
    ])
