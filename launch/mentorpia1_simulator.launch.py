import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration, TextSubstitution


def generate_launch_description():
    pkg_mentorpia1 = get_package_share_directory('mentorpia1_simulator')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    # model:// URIs are resolved from the folder that contains the package
    share_path = os.path.dirname(pkg_mentorpia1)
    # Fortress reads IGN_GAZEBO_RESOURCE_PATH, newer releases GZ_SIM_RESOURCE_PATH
    for var in ('IGN_GAZEBO_RESOURCE_PATH', 'GZ_SIM_RESOURCE_PATH'):
        current_paths = os.environ.get(var, '')
        os.environ[var] = share_path + ':' + current_paths

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    # Xacro -> URDF
    robot_description_path = os.path.join(pkg_mentorpia1, 'urdf', 'mentorpi.xacro')
    robot_description_config = xacro.process_file(robot_description_path)
    robot_description = {'robot_description': robot_description_config.toxml()}

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='both',
        parameters=[robot_description, {'use_sim_time': use_sim_time}],
    )

    # World
    world = LaunchConfiguration("world")
    world_path = os.path.join(pkg_mentorpia1, 'worlds', 'empty_world.sdf')
    declare_world_cmd = DeclareLaunchArgument(
        "world",
        default_value=world_path,
        description="Path to the world file."
    )
    world_str_path = [TextSubstitution(text='-r '), world]

    # Gazebo
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': world_str_path}.items(),
    )

    # Spawn SDF
    mentorpi_sdf_path = os.path.join(pkg_mentorpia1, 'urdf', 'mentorpia1.sdf')
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'mentorpia1',
            '-file', mentorpi_sdf_path,
            '-z', '0.1',
            '-x', '0.0',
        ],
        output='screen'
    )

    def bridge(name, topics, frame=None):
        params = {'use_sim_time': use_sim_time}
        if frame:
            params['override_frame_id'] = frame
        return Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name=name,
            parameters=[params],
            arguments=topics,
            output='screen',
        )

    bridges = [
        bridge('vehicle_bridge', [
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        ]),
        bridge('lidar_bridge', [
            '/lidar@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
        ], 'lidar_frame'),
        bridge('imu_bridge', [
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
        ], 'imu_link'),
        bridge('camera_bridge', [
            '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ], 'camera_link_optical'),
    ]

    # Node that converts AckermannDrive -> Twist, so you can publish Ackermann on /cmd_ackermann
    ackermann_to_twist = Node(
        package='mentorpia1_simulator',
        executable='ackermann_to_twist',  # if you set it up as a console script
        # or use a direct path if not installed as console script
        name='ackermann_to_twist',
        output='screen',
        # Must match <wheel_base> in urdf/mentorpia1.sdf
        parameters=[{'wheelbase': 0.14, 'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        declare_world_cmd,
        gazebo,
        spawn,
        *bridges,
        robot_state_publisher,
        ackermann_to_twist,
    ])
