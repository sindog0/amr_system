from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    slam_params = RewrittenYaml(
        source_file=PathJoinSubstitution([
            FindPackageShare('slam_toolbox'), 'config', 'mapper_params_online_async.yaml'
        ]),
        root_key=None,
        param_rewrites={'restamp_tf': 'true', 'transform_timeout': '0.5'},
        convert_types=True,
    )
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('slam_toolbox'), 'launch', 'online_async_launch.py'
        ])),
        launch_arguments={'use_sim_time': 'true', 'slam_params_file': slam_params}.items(),
    )
    explorer = Node(
        package='wheeled_navigation',
        executable='frontier_explorer',
        output='screen',
        parameters=[{'use_sim_time': True, 'save_path': LaunchConfiguration('save_path')}],
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['-d', PathJoinSubstitution([
            FindPackageShare('wheeled_navigation'), 'rviz', 'navigation.rviz'
        ])],
        parameters=[{'use_sim_time': True}],
    )
    return LaunchDescription([
        DeclareLaunchArgument('save_path', default_value='explored_factory'),
        slam,
        explorer,
        rviz,
    ])
