import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource



def generate_launch_description():
    # Create an instance of LaunchDescription
    ld = LaunchDescription()

     # Include another launch file
    diff_controller = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('agv_proto'), 'launch', 'diffbot_system.launch.py'))
    )


    ydlidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ydlidar_ros2_driver'), 'launch', 'ydlidar_launch_view.py'))
    )

   # mapping = IncludeLaunchDescription(
   #     PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('slam_toolbox'), 'launch', #'online_async_launch.py'))
   # )

    # Micro-ROS Agent Node
    micro_ros_agent = Node(
        package='micro_ros_agent',
        executable='micro_ros_agent',
        arguments=['serial', '--dev', '/dev/ttyUSB1', '-b', '921600'],
        output='screen'
    )


    actions = [
        diff_controller,  # Include the other launch file
        ydlidar,
        micro_ros_agent,
        #mapping,
    ]

    return LaunchDescription(actions)

