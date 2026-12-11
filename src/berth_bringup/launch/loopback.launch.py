import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_dir = get_package_share_directory("berth_bringup")
    nav2_dir = get_package_share_directory("nav2_bringup")
    tb3_dir = get_package_share_directory("turtlebot3_description")

    use_rviz = LaunchConfiguration("use_rviz")
    map_yaml = LaunchConfiguration("map")
    params_file = LaunchConfiguration("params_file")

    urdf_path = os.path.join(tb3_dir, "urdf", "turtlebot3_waffle.urdf")
    with open(urdf_path, "r", encoding="utf-8") as f:
        robot_description = f.read().replace("${namespace}", "")

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument(
                "map",
                default_value=os.path.join(bringup_dir, "maps", "arena.yaml"),
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=os.path.join(bringup_dir, "config", "nav2_params.yaml"),
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                output="screen",
                parameters=[
                    {"use_sim_time": True, "robot_description": robot_description}
                ],
            ),
            Node(
                package="nav2_loopback_sim",
                executable="loopback_simulator",
                name="loopback_simulator",
                output="screen",
                parameters=[
                    {
                        "update_duration": 0.01,
                        "scan_publish_dur": 0.1,
                        "base_frame_id": "base_footprint",
                        "odom_frame_id": "odom",
                        "map_frame_id": "map",
                        "scan_frame_id": "base_scan",
                        "publish_map_odom_tf": True,
                        "publish_clock": True,
                        "enable_stamped_cmd_vel": False,
                    }
                ],
            ),
            Node(
                package="nav2_map_server",
                executable="map_server",
                name="map_server",
                output="screen",
                parameters=[{"use_sim_time": True, "yaml_filename": map_yaml}],
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_map",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": True,
                        "autostart": True,
                        "node_names": ["map_server"],
                    }
                ],
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav2_dir, "launch", "navigation_launch.py")
                ),
                launch_arguments={
                    "use_sim_time": "true",
                    "autostart": "true",
                    "params_file": params_file,
                }.items(),
            ),
            Node(
                condition=IfCondition(use_rviz),
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=[
                    "-d",
                    os.path.join(nav2_dir, "rviz", "nav2_default_view.rviz"),
                ],
                parameters=[{"use_sim_time": True}],
                output="screen",
            ),
        ]
    )
