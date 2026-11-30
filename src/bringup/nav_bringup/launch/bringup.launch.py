import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    bringup_share = get_package_share_directory("nav_bringup")

    explore_config_file = os.path.join(bringup_share, "config", "explore.yaml")
    nav2_config_file = os.path.join(bringup_share, "config", "nav2.yaml")
    mid360_config_file = os.path.join(bringup_share, "config", "MID360s_config.json")
    rko_lio_config_file = os.path.join(get_package_share_directory("rko_lio"), "config", "rko_lio_mid360s.yaml")

    # ---- 启动参数 ----
    use_sim_time = LaunchConfiguration("use_sim_time")
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time", default_value="false", description="回放 bag 时设 true"
    )

    driver = LaunchConfiguration("driver")
    declare_driver_cmd = DeclareLaunchArgument(
        "driver", default_value="true", description="是否启动雷达驱动"
    )

    pgo = LaunchConfiguration("pgo")
    declare_pgo_cmd = DeclareLaunchArgument(
        "pgo", default_value="true", description="是否启用位姿图回环；关闭时 map 与 odom 重合"
    )

    nav = LaunchConfiguration("nav")
    declare_nav_cmd = DeclareLaunchArgument(
        "nav", default_value="true", description="是否启动导航"
    )

    # ---- 雷达驱动 ----
    livox_driver_node = Node(
        package="livox_ros_driver2",
        executable="livox_ros_driver2_node",
        name="livox_lidar_publisher",
        output="screen",
        parameters=[{
            "xfer_format": 0,
            "multi_topic": 0,
            "data_src": 0,
            "publish_freq": 10.0,
            "output_data_type": 0,
            "frame_id": "livox_frame",
            "user_config_path": mid360_config_file,
        }],
        condition=IfCondition(driver),
    )

    # ---- 里程计 ----
    rko_lio_node = Node(
        package="rko_lio",
        executable="online_node",
        name="rko_lio_node",
        output="screen",
        parameters=[rko_lio_config_file],
    )

    # ---- 坐标维护 ----
    lio_pgo_node = Node(
        package="lio_pgo",
        executable="pgo_node",
        name="lio_pgo",
        output="screen",
        parameters=[explore_config_file],
        condition=IfCondition(pgo),
    )

    map_odom_tf_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="map_odom_tf",
        arguments=["--frame-id", "map", "--child-frame-id", "odom"],
        condition=UnlessCondition(pgo),
    )

    # ---- 建图 ----
    voxel_mapper_node = Node(
        package="voxel_mapper",
        executable="voxel_mapper_node",
        name="voxel_mapper",
        output="screen",
        parameters=[explore_config_file],
    )

    # ---- 导航 ----
    nav2_controller_server_node = Node(
        package="nav2_controller",
        executable="controller_server",
        name="controller_server",
        output="screen",
        parameters=[nav2_config_file],
        condition=IfCondition(nav),
    )

    nav2_planner_server_node = Node(
        package="nav2_planner",
        executable="planner_server",
        name="planner_server",
        output="screen",
        parameters=[nav2_config_file],
        condition=IfCondition(nav),
    )

    nav2_behavior_server_node = Node(
        package="nav2_behaviors",
        executable="behavior_server",
        name="behavior_server",
        output="screen",
        parameters=[nav2_config_file],
        condition=IfCondition(nav),
    )

    nav2_bt_navigator_node = Node(
        package="nav2_bt_navigator",
        executable="bt_navigator",
        name="bt_navigator",
        output="screen",
        parameters=[nav2_config_file],
        condition=IfCondition(nav),
    )

    nav2_lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        output="screen",
        parameters=[{
            "autostart": True,
            "node_names": ["controller_server", "planner_server", "behavior_server", "bt_navigator"],
        }],
        condition=IfCondition(nav),
    )

    ld = LaunchDescription()

    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_driver_cmd)
    ld.add_action(declare_pgo_cmd)
    ld.add_action(declare_nav_cmd)
    ld.add_action(SetParameter(name="use_sim_time", value=use_sim_time))
    ld.add_action(livox_driver_node)
    ld.add_action(rko_lio_node)
    ld.add_action(lio_pgo_node)
    ld.add_action(map_odom_tf_node)
    ld.add_action(voxel_mapper_node)
    ld.add_action(nav2_controller_server_node)
    ld.add_action(nav2_planner_server_node)
    ld.add_action(nav2_behavior_server_node)
    ld.add_action(nav2_bt_navigator_node)
    ld.add_action(nav2_lifecycle_manager)

    return ld
