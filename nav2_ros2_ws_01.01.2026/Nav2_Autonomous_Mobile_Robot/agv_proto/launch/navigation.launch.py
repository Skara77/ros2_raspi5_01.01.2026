import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rclpy.executors import MultiThreadedExecutor


def generate_launch_description():
    # Get package share directory
    bringup_dir = get_package_share_directory('agv_proto')

    # Define file paths
    nav2_yaml = os.path.join(bringup_dir, 'config', 'nav2_params.yaml')
    map_file = os.path.join(bringup_dir, 'maps', 'my_home_map.yaml')

    # Lifecycle managed nodes
    lifecycle_nodes = [
	'map_server',
	'amcl', 'planner_server',
	'controller_server',
	'recoveries_server',
	'bt_navigator'
    ]

   # remappings = [('/cmd_vel', '/diffbot_base_controller/cmd_vel_unstamped')]
    remappings = [('/cmd_vel', '/diffbot_base_controller/cmd_vel')]

    return LaunchDescription([
        # Set environment variable for logging
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),

        # Map Server Node
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[{'use_sim_time': False}, {'yaml_filename': map_file}]
        ),

        # AMCL Node
        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            parameters=[nav2_yaml]
        ),

        # Controller Server Node
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[nav2_yaml],
#            remappings=remappings
        ),

        # Planner Server Node
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[nav2_yaml]
        ),

        # Recovery Behaviors Server Node
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='recoveries_server',
            output='screen',
            parameters=[nav2_yaml],
        ),

        # Behavior Tree Navigator Node
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[nav2_yaml]
        ),

        # Lifecycle Manager for Localization
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            output='screen',
            parameters=[
                {'use_sim_time': False},
                {'autostart': True},
                {'node_names': lifecycle_nodes},
                {'bond_timeout': 10.0}
            ]
        ),

    ])
