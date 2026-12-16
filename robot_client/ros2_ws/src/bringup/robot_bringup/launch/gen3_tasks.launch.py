"""Run after robot controllers and Nav2. Telemetry can own the executor."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def include(package, filename, **arguments):
    path = PathJoinSubstitution([FindPackageShare(package), 'launch', filename])
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments=arguments.items())


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('pick_mode', default_value='simulation', choices=['simulation', 'vision']),
        DeclareLaunchArgument('start_executor', default_value='true'),
        include('wheeled_gen3_gazebo', 'rack_docking.launch.py',
                cmd_vel_topic='/gen3/cmd_vel_raw'),
        include('wheeled_gen3_moveit_config', 'demo.launch.py', use_rviz='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('robot_bringup'), 'launch', 'vision_pick.launch.py'])),
            condition=LaunchConfigurationEquals('pick_mode', 'vision')),
        Node(condition=LaunchConfigurationEquals('pick_mode', 'simulation'),
             package='robot_sim_evaluation', executable='sim_pick_server',
             parameters=[{'use_sim_time': True}], output='screen'),
        Node(package='robot_task_executor', executable='task_executor',
             condition=IfCondition(LaunchConfiguration('start_executor')),
             parameters=[{'use_sim_time': True}], output='screen'),
    ])
