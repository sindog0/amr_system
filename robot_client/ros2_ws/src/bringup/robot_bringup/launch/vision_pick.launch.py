"""Vision pick backend. The caller supplies MoveIt, TF, sensors and controllers."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    config = MoveItConfigsBuilder(
        'wheeled_gen3', package_name='wheeled_gen3_moveit_config'
    ).planning_pipelines(pipelines=['ompl']).to_moveit_configs()
    share = get_package_share_directory('robot_manipulation')
    return LaunchDescription([
        Node(package='robot_manipulation', executable='vision_pick_server', output='screen',
             parameters=[config.robot_description, config.robot_description_semantic,
                         config.robot_description_kinematics, config.joint_limits,
                         config.planning_pipelines, {'use_sim_time': True},
                         os.path.join(share, 'config', 'grasp.yaml'),
                         os.path.join(share, 'config', 'rack_geometry.yaml')]),
    ])
