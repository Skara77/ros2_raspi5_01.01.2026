import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rclpy.executors import MultiThreadedExecutor


def generate_launch_description():
    ld = LaunchDescription()

    # Include other launch files
    diff_controller = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('agv_proto'), 'launch', 'diffbot_system.launch.py'))
    )
    
    ydlidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ydlidar_ros2_driver'), 'launch', 'ydlidar_launch.py'))
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('agv_proto'), 'launch', 'navigation.launch.py'))
    )

    # Service call to load the map
    load_map_service = ExecuteProcess(
        cmd=['ros2', 'service', 'call', '/map_server/load_map', 'nav2_msgs/srv/LoadMap',
             '{map_url: /home/tuna/ros2_ws/src/Nav2_Autonomous_Mobile_Robot/agv_proto/maps/my_home_map.yaml}'],
        output='screen'
    )

    # Micro-ROS Agent Node
    micro_ros_agent = Node(
        package='micro_ros_agent',
        executable='micro_ros_agent',
        arguments=['serial', '--dev', '/dev/ttyUSB1', '-b', '921600'],
        output='screen'
    )

    # Add everything to actions list
    actions = [
    	micro_ros_agent,
        ydlidar,
        diff_controller,
        navigation,
        #load_map_service
        ]

    # Return the launch description with all actions
    return LaunchDescription(actions)
