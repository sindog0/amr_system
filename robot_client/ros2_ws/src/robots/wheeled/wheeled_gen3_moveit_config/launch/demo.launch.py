"""Start MoveIt for the Gen3 robot already running in Gazebo."""

from launch import LaunchDescription
from launch.actions import GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetParameter
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launch_utils import DeclareBooleanLaunchArg
from moveit_configs_utils.launches import (
    generate_move_group_launch,
    generate_moveit_rviz_launch,
)


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        "wheeled_gen3", package_name="wheeled_gen3_moveit_config"
    ).to_moveit_configs()

    return LaunchDescription([
        DeclareBooleanLaunchArg("use_rviz", default_value=True),
        SetParameter(name="use_sim_time", value=True),
        generate_move_group_launch(moveit_config),
        # Gazebo already provides ros2_control, joint states and robot TF.
        GroupAction(
            actions=[generate_moveit_rviz_launch(moveit_config)],
            condition=IfCondition(LaunchConfiguration("use_rviz")),
        ),
    ])
