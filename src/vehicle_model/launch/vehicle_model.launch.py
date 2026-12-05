from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_config = PathJoinSubstitution(
        [FindPackageShare('vehicle_model'), 'config', 'vehicle_model.yaml']
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'config_file',
                default_value=default_config,
                description='Path to vehicle_model YAML parameter file.',
            ),
            # 起点由所选赛道 YAML 的 track.start_pose 注入，保留为运行时覆盖。
            DeclareLaunchArgument('start_x', default_value='0.0'),
            DeclareLaunchArgument('start_y', default_value='0.0'),
            DeclareLaunchArgument('start_yaw', default_value='0.0'),
            Node(
                package='vehicle_model',
                executable='vehicle_model',
                name='vehicle_model',
                output='screen',
                parameters=[
                    LaunchConfiguration('config_file'),
                    {
                        'start_x': ParameterValue(
                            LaunchConfiguration('start_x'), value_type=float),
                        'start_y': ParameterValue(
                            LaunchConfiguration('start_y'), value_type=float),
                        'start_yaw': ParameterValue(
                            LaunchConfiguration('start_yaw'), value_type=float),
                    },
                ],
            ),
        ]
    )
