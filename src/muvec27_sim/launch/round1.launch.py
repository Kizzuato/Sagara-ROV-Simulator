from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_hud', default_value='true'),
        DeclareLaunchArgument('window_res_x', default_value='1280'),
        DeclareLaunchArgument('window_res_y', default_value='720'),
        DeclareLaunchArgument('rendering_quality', default_value='medium'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([FindPackageShare('muvec27_sim'), 'launch', 'muvec27.launch.py'])
            ]),
            launch_arguments={
                'scenario_file': 'muvec27_round1.scn',
                'use_hud': LaunchConfiguration('use_hud'),
                'window_res_x': LaunchConfiguration('window_res_x'),
                'window_res_y': LaunchConfiguration('window_res_y'),
                'rendering_quality': LaunchConfiguration('rendering_quality'),
            }.items(),
        ),
    ])
