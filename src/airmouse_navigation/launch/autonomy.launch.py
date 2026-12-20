from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    slam=os.path.join(get_package_share_directory('slam_toolbox'),'launch','online_async_launch.py')
    config=os.path.join(get_package_share_directory('airmouse_sim'),'config','slam_params.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('start_slam', default_value='true'),
        DeclareLaunchArgument('enabled', default_value='false'),
        DeclareLaunchArgument('mode',default_value='explore'),
        DeclareLaunchArgument('planner',default_value='dstar_lite'),
        DeclareLaunchArgument('command_frame',default_value='body'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(slam),
            launch_arguments={'slam_params_file':config,'use_sim_time':'true'}.items(),
            condition=IfCondition(LaunchConfiguration('start_slam'))),
        Node(package='airmouse_navigation',executable='navigator',output='screen',
             parameters=[{'use_sim_time':True,
                 'enabled':ParameterValue(LaunchConfiguration('enabled'),value_type=bool),
                 'mode':LaunchConfiguration('mode'),
                 'planner':LaunchConfiguration('planner'),
                 'command_frame':LaunchConfiguration('command_frame')}]),
    ])
