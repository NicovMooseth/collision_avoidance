from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    use_sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)

    def config(package, name):
        return PathJoinSubstitution([FindPackageShare(package), "config", LaunchConfiguration(name)])

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("cbf_config", default_value="cbf.yaml"),
        DeclareLaunchArgument("map_config", default_value="map.yaml"),
        DeclareLaunchArgument("collision_config", default_value="collision_checking.yaml"),
        DeclareLaunchArgument("clustering_config", default_value="flic_clustering.yaml"),

        Node(package="cbf_safety_filter", executable="cbf_app", output="screen",
             parameters=[config("map_obstacles", "map_config"), config("cbf_safety_filter", "cbf_config"),
                         config("cbf_safety_filter", "collision_config"), {"use_sim_time": use_sim_time}]),
        Node(package="clustering", executable="flic_clustering_app", output="screen",
             parameters=[config("map_obstacles", "map_config"), config("clustering", "clustering_config"), {"use_sim_time": use_sim_time}])
    ])