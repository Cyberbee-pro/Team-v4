import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch.actions import SetEnvironmentVariable
from launch.actions import TimerAction
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('airmouse_sim')
    world_file = os.path.join(pkg_share, 'worlds', 'nidar_airmouse_arena.sdf')
    models_dir = os.path.join(pkg_share, 'models')

    existing_res = os.environ.get('IGN_GAZEBO_RESOURCE_PATH', '')
    res_path = f'{models_dir}:{existing_res}' if existing_res else models_dir

    gazebo_server = ExecuteProcess(
        cmd=['ign', 'gazebo', '-s', '-v', '4', '-r', world_file],
        output='screen',
    )

    gazebo_gui = TimerAction(
        period=2.0,
        actions=[
            ExecuteProcess(
                cmd=['ign', 'gazebo', '-g', '-v', '4'],
                output='screen',
            )
        ],
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
            '/tf@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
            '/lidar/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
            '/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU',
            '/barometer@sensor_msgs/msg/FluidPressure[ignition.msgs.FluidPressure',
            '/magnetometer@sensor_msgs/msg/MagneticField[ignition.msgs.Magnetometer',
            '/camera/image@sensor_msgs/msg/Image[ignition.msgs.Image',
            '/camera/depth_image@sensor_msgs/msg/Image[ignition.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
            '/optical_flow/image@sensor_msgs/msg/Image[ignition.msgs.Image',
        ],
        output='screen',
    )

    tf_lidar = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=[
            '0',
            '0',
            '0.05',
            '0',
            '0',
            '0',
            'base_link',
            'airmouse_drone/base_link/lidar_2d',
        ],
    )
    tf_rgbd = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=[
            '0.09',
            '0',
            '0.01',
            '0',
            '0.15',
            '0',
            'base_link',
            'airmouse_drone/base_link/front_rgbd',
        ],
    )
    tf_flow = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=[
            '0',
            '0',
            '-0.03',
            '0',
            '1.5708',
            '0',
            'base_link',
            'airmouse_drone/base_link/down_flow_cam',
        ],
    )

    return LaunchDescription(
        [
            SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', res_path),
            SetEnvironmentVariable('QT_QPA_PLATFORM', 'xcb'),
            SetEnvironmentVariable('QT_AUTO_SCREEN_SCALE_FACTOR', '0'),
            SetEnvironmentVariable('QT_SCALE_FACTOR', '1'),
            SetEnvironmentVariable('__GLX_VENDOR_LIBRARY_NAME', 'nvidia'),
            gazebo_server,
            gazebo_gui,
            bridge,
            tf_lidar,
            tf_rgbd,
            tf_flow,
        ]
    )
