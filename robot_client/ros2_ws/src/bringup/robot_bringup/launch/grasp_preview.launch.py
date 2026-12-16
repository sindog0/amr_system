"""Use a local MoveIt planning scene, without an execution client."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    config = MoveItConfigsBuilder(
        'wheeled_gen3', package_name='wheeled_gen3_moveit_config'
    ).planning_pipelines(pipelines=['ompl']).to_moveit_configs()
    share = get_package_share_directory('robot_manipulation')
    rviz = get_package_share_directory('robot_bringup')
    model = [config.robot_description, config.robot_description_semantic,
             config.robot_description_kinematics, {'use_sim_time': True}]
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('start_detector', default_value='false'),
        Node(package='robot_tag_detection', executable='rack_tag_detector',
             condition=IfCondition(LaunchConfiguration('start_detector')),
             parameters=[{'use_sim_time': True}], output='screen'),
        Node(package='robot_manipulation', executable='grasp_preview', output='screen',
             parameters=model + [config.joint_limits, config.planning_pipelines,
                                 os.path.join(share, 'config', 'grasp.yaml'),
                                 os.path.join(share, 'config', 'rack_geometry.yaml')]),
        Node(package='rviz2', executable='rviz2',
             condition=IfCondition(LaunchConfiguration('rviz')), parameters=model,
             arguments=['-d', os.path.join(rviz, 'config', 'grasp_preview.rviz')]),
    ])
