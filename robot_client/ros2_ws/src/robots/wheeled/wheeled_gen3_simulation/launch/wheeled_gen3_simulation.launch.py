from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package = FindPackageShare('wheeled_gen3_simulation')
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('wheeled_simulation'), 'launch', 'wheeled_simulation.launch.py'
        ])),
        launch_arguments={'model': PathJoinSubstitution([
            package, 'urdf', 'wheeled_gen3.sim.urdf.xacro'
        ])}.items(),
    )
    controllers = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
        arguments=[
            'gen3_arm_controller', 'gen3_gripper_controller', '--activate-as-group',
            '--controller-manager', '/controller_manager', '--controller-manager-timeout', '120',
            '--param-file', PathJoinSubstitution([package, 'config', 'controllers.yaml']),
        ],
    )
    return LaunchDescription([robot, controllers])
