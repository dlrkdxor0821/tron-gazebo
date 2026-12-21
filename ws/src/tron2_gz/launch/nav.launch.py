"""ros2 launch tron2_gz nav.launch.py [gui:=true] [map_rviz:=true] [world:=obstacles]
Robot + SLAM Toolbox + Nav2. Send goals with RViz "Nav2 Goal"."""
import os

from ament_index_python.packages import get_package_share_directory as share_of
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include(package, name, args):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share_of(package), 'launch', name)),
        launch_arguments=args.items())


def generate_launch_description():
    cfg = os.path.join(share_of('tron2_gz'), 'config')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='obstacles'),
        DeclareLaunchArgument('map_rviz', default_value='true'),
        include('tron2_gz', 'tron2.launch.py', {'world': LaunchConfiguration('world')}),
        Node(package='rviz2', executable='rviz2', name='tron2_rviz',   # stop.sh finds it by this
             parameters=[{'use_sim_time': True}],
             arguments=['-d', os.path.join(share_of('nav2_bringup'), 'rviz', 'nav2_default_view.rviz')],
             condition=IfCondition(LaunchConfiguration('map_rviz'))),
        # after the robot has been released and is standing
        TimerAction(period=10.0, actions=[
            include('slam_toolbox', 'online_async_launch.py', {
                'use_sim_time': 'true', 'slam_params_file': os.path.join(cfg, 'slam.yaml')}),
            include('nav2_bringup', 'navigation_launch.py', {
                'use_sim_time': 'true', 'params_file': os.path.join(cfg, 'nav2.yaml')}),
        ]),
    ])
