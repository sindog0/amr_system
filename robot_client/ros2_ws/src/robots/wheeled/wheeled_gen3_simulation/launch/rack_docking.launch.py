from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution([
        FindPackageShare('wheeled_gen3_simulation'), 'config', 'rack_docking.yaml',
    ])
    return LaunchDescription([
        Node(
            package='wheeled_gen3_simulation', executable='rack_tag_detector.py',
            parameters=[{'use_sim_time': True}], output='screen',
        ),
        Node(
            package='opennav_docking', executable='opennav_docking',
            name='docking_server', parameters=[params], output='screen',
            remappings=[
                ('cmd_vel', '/diff_drive_controller/cmd_vel'),
                ('detected_dock_pose', '/rack_b/dock_pose'),
            ],
        ),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_rack_docking', output='screen',
            parameters=[{
                'use_sim_time': True, 'autostart': True,
                'node_names': ['docking_server'],
            }],
        ),
    ])
