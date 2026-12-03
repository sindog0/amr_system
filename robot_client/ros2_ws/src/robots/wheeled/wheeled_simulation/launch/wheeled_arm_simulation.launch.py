from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package = FindPackageShare('wheeled_simulation')
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            package, 'launch', 'wheeled_simulation.launch.py'
        ])),
        launch_arguments={'model': PathJoinSubstitution([
            package, 'urdf', 'wheeled_robot_with_arm.sim.urdf.xacro'
        ])}.items(),
    )
    arm = Node(
        package='controller_manager',
        executable='spawner',
        name='arm_controller_spawner',
        output='screen',
        arguments=[
            'arm_controller', '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '120', '--param-file',
            PathJoinSubstitution([package, 'config', 'arm_controller.yaml']),
        ],
    )
    return LaunchDescription([robot, arm])
