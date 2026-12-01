import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_path = FindPackageShare('edu_robot')
    namespace = LaunchConfiguration('edu_robot_namespace')
    namespace_arg = DeclareLaunchArgument(
        'edu_robot_namespace',
        default_value=os.getenv('EDU_ROBOT_NAMESPACE', default='eduard')
    )
    motor_model_arg = DeclareLaunchArgument(
        'motor_model',
        default_value=os.getenv('EDU_MOTOR_MODEL', default='faulhaber'),
        description='Motor model to use (faulhaber or leison)'
    )
    parameter_file = PathJoinSubstitution([
        package_path, 'parameter', 'eduard-360-pi-bot.yaml'
    ])
    motor_parameter_file = PathJoinSubstitution([
        package_path,
        'parameter',
        PythonExpression([
            "'motor_faulhaber.yaml' if '",
            LaunchConfiguration('motor_model'),
            "' == 'faulhaber' else 'motor_leison.yaml'"
        ])
    ])
    robot = Node(
        package='edu_robot',
        executable='eduard-v3-ethernet-gateway-bot',
        name='eduard',
        namespace=namespace,
        parameters=[parameter_file, motor_parameter_file],
        output='screen',
    )
    return LaunchDescription([namespace_arg, motor_model_arg, robot])
