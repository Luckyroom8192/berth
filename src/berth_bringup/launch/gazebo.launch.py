import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def flt(name: str) -> ParameterValue:
    return ParameterValue(LaunchConfiguration(name), value_type=float)


def generate_launch_description():
    bringup_dir = get_package_share_directory("berth_bringup")
    nav2_dir = get_package_share_directory("nav2_bringup")
    tb3_dir = get_package_share_directory("turtlebot3_description")

    world_sdf = os.path.join(bringup_dir, "worlds", "arena.sdf")
    robot_sdf = os.path.join(bringup_dir, "worlds", "waffle_gz.sdf")
    urdf_path = os.path.join(tb3_dir, "urdf", "turtlebot3_waffle.urdf")
    with open(urdf_path, "r", encoding="utf-8") as f:
        robot_description = f.read().replace("${namespace}", "")

    return LaunchDescription(
        [
            DeclareLaunchArgument("start_x", default_value="2.0"),
            DeclareLaunchArgument("start_y", default_value="3.0"),
            DeclareLaunchArgument("start_yaw", default_value="0.0"),
            DeclareLaunchArgument("wheel_slip", default_value="0.0"),
            DeclareLaunchArgument("imu_bias", default_value="0.0"),
            DeclareLaunchArgument("spike_every", default_value="0.0"),
            DeclareLaunchArgument("spike_dist", default_value="1.5"),
            DeclareLaunchArgument("pose_gate_sq", default_value="11.345"),
            DeclareLaunchArgument("pose_source", default_value="amcl"),
            DeclareLaunchArgument(
                "map", default_value=os.path.join(bringup_dir, "maps", "arena.yaml")
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=os.path.join(bringup_dir, "config", "nav2_params.yaml"),
            ),
            ExecuteProcess(
                cmd=["gz", "sim", "-s", "-r", "--headless-rendering", world_sdf],
                output="screen",
            ),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                arguments=[
                    "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                    "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
                    "/gz/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
                    "/gz/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
                    "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
                    "/ground_truth/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
                ],
                output="screen",
            ),
            TimerAction(
                period=3.0,
                actions=[
                    Node(
                        package="ros_gz_sim",
                        executable="create",
                        arguments=[
                            "-world", "arena",
                            "-file", robot_sdf,
                            "-name", "waffle",
                            "-x", LaunchConfiguration("start_x"),
                            "-y", LaunchConfiguration("start_y"),
                            "-z", "0.01",
                            "-Y", LaunchConfiguration("start_yaw"),
                        ],
                        output="screen",
                    )
                ],
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[{"use_sim_time": True, "robot_description": robot_description}],
                output="screen",
            ),
            Node(
                package="berth_bringup",
                executable="sensor_fault_node.py",
                name="sensor_fault_node",
                parameters=[
                    {
                        "use_sim_time": True,
                        "start_x": flt("start_x"),
                        "start_y": flt("start_y"),
                        "start_yaw": flt("start_yaw"),
                        "wheel_slip": flt("wheel_slip"),
                        "imu_bias": flt("imu_bias"),
                        "spike_every": flt("spike_every"),
                        "spike_dist": flt("spike_dist"),
                        "pose_source": LaunchConfiguration("pose_source"),
                    }
                ],
                output="screen",
            ),
            Node(
                package="berth_ekf",
                executable="ekf_node",
                name="berth_ekf_node",
                parameters=[{"use_sim_time": True, "pose_gate_sq": flt("pose_gate_sq")}],
                output="screen",
            ),
            Node(
                package="nav2_map_server",
                executable="map_server",
                name="map_server",
                parameters=[{"use_sim_time": True, "yaml_filename": LaunchConfiguration("map")}],
                output="screen",
            ),
            Node(
                package="nav2_amcl",
                executable="amcl",
                name="amcl",
                parameters=[
                    LaunchConfiguration("params_file"),
                    {
                        "use_sim_time": True,
                        "tf_broadcast": False,
                        "set_initial_pose": True,
                        "initial_pose": {
                            "x": flt("start_x"),
                            "y": flt("start_y"),
                            "z": 0.0,
                            "yaw": flt("start_yaw"),
                        },
                    },
                ],
                output="screen",
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_map",
                parameters=[
                    {"use_sim_time": True, "autostart": True, "node_names": ["map_server", "amcl"]}
                ],
                output="screen",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav2_dir, "launch", "navigation_launch.py")
                ),
                launch_arguments={
                    "use_sim_time": "true",
                    "autostart": "true",
                    "params_file": LaunchConfiguration("params_file"),
                }.items(),
            ),
        ]
    )