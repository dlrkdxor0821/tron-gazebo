"""ros2 launch tron2_sim sim.launch.py [gui:=true] [rviz:=false] [ws_api:=true]
    [world:=/path/to/world.sdf] [x:=0 y:=0 yaw:=0] [ws_host:=127.0.0.1] [ws_port:=5000]"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable,
                            TimerAction)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('tron2_sim')
    with open(os.path.join(share, 'urdf', 'tron2.urdf')) as f:
        urdf = f.read().replace('$(find tron2_sim)', share)
    sim_time = {'use_sim_time': True}
    spawner = ['joint_state_broadcaster', 'pd', '--controller-manager-timeout', '60']

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        # own world: copy worlds/empty.sdf (keeps name "empty", plugins and the hanger)
        DeclareLaunchArgument('world', default_value=os.path.join(share, 'worlds', 'empty.sdf')),
        DeclareLaunchArgument('x', default_value='0'),
        DeclareLaunchArgument('y', default_value='0'),
        DeclareLaunchArgument('yaw', default_value='0'),
        DeclareLaunchArgument('ws_api', default_value='true'),
        DeclareLaunchArgument('ws_host', default_value='127.0.0.1'),   # no authentication
        DeclareLaunchArgument('ws_port', default_value='5000'),
        Node(package='tron2_sim', executable='ws_api.py', output='screen',
             condition=IfCondition(LaunchConfiguration('ws_api')),
             parameters=[{'host': LaunchConfiguration('ws_host'),
                          'port': ParameterValue(LaunchConfiguration('ws_port'), value_type=int)}]),
        Node(package='rviz2', executable='rviz2', parameters=[sim_time],
             arguments=['-d', os.path.join(share, 'rviz', 'tron2.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(share)),
        ExecuteProcess(cmd=['gz', 'sim', '-r', '-s', '-v', '2',
                            LaunchConfiguration('world')],
                       output='screen', sigterm_timeout='10'),
        ExecuteProcess(cmd=['gz', 'sim', '-g', '-v', '2'], output='screen',
                       condition=IfCondition(LaunchConfiguration('gui'))),
        # point the GUI camera at the robot once it exists
        TimerAction(period=8.0, condition=IfCondition(LaunchConfiguration('gui')), actions=[
            ExecuteProcess(cmd=['gz', 'service', '-s', '/gui/follow', '--reqtype', 'gz.msgs.StringMsg',
                                '--reptype', 'gz.msgs.Boolean', '--timeout', '5000',
                                '--req', 'data: "tron2"'])]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf}, sim_time]),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': os.path.join(share, 'config', 'bridge.yaml')}, sim_time]),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-world', 'empty', '-name', 'tron2', '-topic', 'robot_description',
                        '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                        '-Y', LaunchConfiguration('yaw'), '-z', '0.754']),
        Node(package='controller_manager', executable='spawner', arguments=spawner),
        # no use_sim_time: it runs off message stamps, a 500 Hz /clock sub is costly
        Node(package='tron2_sim', executable='tron2_policy.py', output='screen'),
    ])
