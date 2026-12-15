"""Live map onboard (live_map ADR 0001; stage M of workspace record 0001).

One multithreaded container with intra-process communication holds the RealSense driver,
cuVSLAM (stereo visual odometry on the IR pair) and nvblox (TSDF/ESDF from depth). A static
transform gives the camera mount, and a separate status bridge writes a small JSON state file.
flight_recorder loads its rosbag2 recorder into the same container while it records.

Nothing here publishes MAVLink or talks to the flight controller.

    ros2 launch x650_live_map live_map.launch.py [config:=/path/live_map.yaml]
        [vslam:=true] [nvblox:=true] [status:=true]
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

NS = "/camera/camera"   # same namespace and node name as flight_recorder's own launch file


def load_config(path):
    with open(path) as f:
        return yaml.safe_load(f)


def camera_params(cam):
    p = {"depth_module.depth_profile": cam["depth_profile"],
         "rgb_camera.color_profile": cam["color_profile"],
         "enable_depth": bool(cam["enable_depth"]), "enable_color": bool(cam["enable_color"]),
         "enable_infra1": bool(cam["enable_infra1"]), "enable_infra2": bool(cam["enable_infra2"]),
         "depth_module.emitter_enabled": int(cam["emitter_enabled"]),
         "align_depth.enable": False, "publish_tf": True}
    if cam.get("serial"):
        p["serial_no"] = str(cam["serial"])
    return p


def vslam_params(v):
    p = dict(v)
    p.update({"base_frame": "base_link", "map_frame": "map", "odom_frame": "odom",
              "publish_map_to_odom_tf": True, "publish_odom_to_base_tf": True,
              "camera_optical_frames": ["camera_infra1_optical_frame", "camera_infra2_optical_frame"]})
    return p


def nvblox_params(n):
    p = dict(n)
    p.update({"num_cameras": 1, "use_color": False, "use_depth": True, "use_lidar": False})
    return p


def _nodes(context):
    cfg = load_config(LaunchConfiguration("config").perform(context))
    on = {k: LaunchConfiguration(k).perform(context).lower() == "true" for k in ("vslam", "nvblox", "status")}
    intra = [{"use_intra_process_comms": True}]
    nodes = [ComposableNode(package="realsense2_camera", plugin="realsense2_camera::RealSenseNodeFactory",
                            name="camera", namespace="camera", parameters=[camera_params(cfg["camera"])],
                            extra_arguments=intra)]
    if on["vslam"]:
        nodes.append(ComposableNode(
            package="isaac_ros_visual_slam", plugin="nvidia::isaac_ros::visual_slam::VisualSlamNode",
            name="visual_slam_node", parameters=[vslam_params(cfg["vslam"])],
            remappings=[("visual_slam/image_0", f"{NS}/infra1/image_rect_raw"),
                        ("visual_slam/camera_info_0", f"{NS}/infra1/camera_info"),
                        ("visual_slam/image_1", f"{NS}/infra2/image_rect_raw"),
                        ("visual_slam/camera_info_1", f"{NS}/infra2/camera_info")]))
    if on["nvblox"]:
        nodes.append(ComposableNode(
            package="nvblox_ros", plugin="nvblox::NvbloxNode", name="nvblox_node",
            parameters=[nvblox_params(cfg["nvblox"])],
            remappings=[("camera_0/depth/image", f"{NS}/depth/image_rect_raw"),
                        ("camera_0/depth/camera_info", f"{NS}/depth/camera_info")]))
    m = cfg["mount"]
    actions = [
        ComposableNodeContainer(name=cfg["container"], namespace="", package="rclcpp_components",
                                executable="component_container_mt", output="screen",
                                composable_node_descriptions=nodes),
        Node(package="tf2_ros", executable="static_transform_publisher", name="camera_mount",
             arguments=["--x", str(m["xyz"][0]), "--y", str(m["xyz"][1]), "--z", str(m["xyz"][2]),
                        "--roll", str(m["rpy"][0]), "--pitch", str(m["rpy"][1]), "--yaw", str(m["rpy"][2]),
                        "--frame-id", "base_link", "--child-frame-id", "camera_link"]),
    ]
    if on["status"]:
        actions.append(Node(package="x650_live_map", executable="status_bridge", name="live_map_status",
                            output="screen",
                            parameters=[{"config": LaunchConfiguration("config").perform(context)}]))
    return actions


def generate_launch_description():
    default = os.path.join(get_package_share_directory("x650_live_map"), "config", "live_map.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default),
        DeclareLaunchArgument("vslam", default_value="true"),
        DeclareLaunchArgument("nvblox", default_value="true"),
        DeclareLaunchArgument("status", default_value="true"),
        OpaqueFunction(function=_nodes),
    ])
