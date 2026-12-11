from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('muvec27_sim')
    scenario_file = LaunchConfiguration('scenario_file')
    use_hud = LaunchConfiguration('use_hud')
    res_x = LaunchConfiguration('window_res_x')
    res_y = LaunchConfiguration('window_res_y')
    quality = LaunchConfiguration('rendering_quality')

    return LaunchDescription([
        DeclareLaunchArgument('scenario_file', default_value='muvec27_round1.scn'),
        DeclareLaunchArgument('use_hud', default_value='true'),
        DeclareLaunchArgument('window_res_x', default_value='1280'),
        DeclareLaunchArgument('window_res_y', default_value='720'),
        DeclareLaunchArgument('rendering_quality', default_value='low'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('stonefish_ros2'),
                    'launch',
                    'stonefish_simulator.launch.py',
                ])
            ]),
            launch_arguments={
                'simulation_data': PathJoinSubstitution([pkg_share, 'data']),
                'scenario_desc': PathJoinSubstitution([pkg_share, 'scenarios', scenario_file]),
                'simulation_rate': '240.0',
                'window_res_x': res_x,
                'window_res_y': res_y,
                'rendering_quality': quality,
            }.items(),
        ),

        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            parameters=[{'deadzone': 0.05, 'autorepeat_rate': 20.0}],
            output='screen',
        ),

        Node(
            package='muvec27_sim',
            executable='rov_controller.py',
            name='rov_controller',
            output='screen',
        ),

        Node(
            package='muvec27_sim',
            executable='rov_hud.py',
            name='rov_hud',
            condition=IfCondition(use_hud),
            output='screen',
        ),
    ])
