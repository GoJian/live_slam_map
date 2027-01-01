"""Live map onboard (live_map ADR 0001, 0002; stage M of workspace record 0001).

One multithreaded container with intra-process communication holds the RealSense drivers,
cuVSLAM (stereo visual odometry on one RealSense's IR pair) and nvblox (TSDF/ESDF from every
mapped depth camera and lidar: config `sensors:`, planned by x650_live_map/sensors.py). Static
transforms give the sensor mounts. A Livox lidar (`driver: livox`) gets livox_ros_driver2 as its
own process (built by scripts/build_livox.sh; it talks only to the lidar). Two small Python nodes run beside it: the status bridge
(state.json) and the map keeper (the full map on disk, hazards, landing spots, the console's view).
flight_recorder loads its rosbag2 recorder into the same container while it records.

Nothing here publishes MAVLink or talks to the flight controller.

    ros2 launch x650_live_map live_map.launch.py [config:=/path/live_map.yaml]
        [vslam:=true] [nvblox:=true] [status:=true] [keeper:=true]
"""
import json
import os
import time

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction, RegisterEventHandler,
                            TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode

from x650_live_map import sensors as SN

RS_STAGGER_S = 6.0        # seconds between starting one RealSense driver and the next
NS = SN.rs_ns("camera")   # the recorder's camera: same namespace as flight_recorder's own launch file


def load_config(path):
    with open(path) as f:
        return yaml.safe_load(f)


def vslam_params(v, stereo="camera"):
    p = dict(v)
    p.update({"base_frame": "base_link", "map_frame": "map", "odom_frame": "odom",
              "publish_map_to_odom_tf": True, "publish_odom_to_base_tf": True,
              "camera_optical_frames": [f"{stereo}_infra1_optical_frame", f"{stereo}_infra2_optical_frame"]})
    return p


def nvblox_params(n, inputs, final_map=""):
    p = dict(n)
    p.update(inputs)
    if final_map:
        p["after_shutdown_map_save_path"] = final_map
    return p


def run_id(now=None):
    return time.strftime("%Y-%m-%d_%H-%M-%S", time.localtime(now))


def _nodes(context):
    cfg_path = LaunchConfiguration("config").perform(context)
    cfg = load_config(cfg_path)
    plan = SN.plan(cfg)
    on = {k: LaunchConfiguration(k).perform(context).lower() == "true"
          for k in ("vslam", "nvblox", "status", "keeper")}
    rid = run_id()
    prod = cfg.get("product") or {}
    run_dir = os.path.join(os.path.expanduser(prod.get("root", "~/Flight_Data/maps")), rid)
    intra = [{"use_intra_process_comms": True}]
    cams = [ComposableNode(package="realsense2_camera", plugin="realsense2_camera::RealSenseNodeFactory",
                           name=s["name"], namespace=s["name"], parameters=[SN.realsense_params(s)],
                           extra_arguments=intra) for s in plan["realsense"]]
    # One RealSense starts with the container; each further one is loaded RS_STAGGER_S later. Two
    # drivers opening their cameras at the same moment make librealsense fail one of them
    # ("uvc_get_ctrl(UVC_GET_MAX) failed", "failed to claim usb interface: BUSY"; 2026-12-22).
    nodes, later = cams[:1], cams[1:]
    odo = plan["odometry"]
    if on["vslam"] and odo["source"] == "cuvslam":
        nodes.append(ComposableNode(
            package="isaac_ros_visual_slam", plugin="nvidia::isaac_ros::visual_slam::VisualSlamNode",
            name="visual_slam_node", parameters=[vslam_params(cfg["vslam"], odo["stereo"])],
            remappings=plan["cuvslam_remaps"]))
    if on["nvblox"]:
        # nvblox's 2D occupancy .png/.yaml at stop goes to the run directory (tmpfs), not the map
        # product: the product's folder exists only once the drone has moved (product.Activity)
        final = os.path.join((cfg.get("keeper") or {}).get("run_dir", "/run/live-map"), "final_2d") if on["keeper"] else ""
        nodes.append(ComposableNode(
            package="nvblox_ros", plugin="nvblox::NvbloxNode", name="nvblox_node",
            parameters=[nvblox_params(cfg["nvblox"], plan["nvblox"]["params"], final)],
            remappings=plan["nvblox"]["remaps"]))
    container = ComposableNodeContainer(name=cfg["container"], namespace="", package="rclcpp_components",
                                        executable="component_container_mt", output="screen",
                                        composable_node_descriptions=nodes)
    actions = [
        LogInfo(msg=f"live map: sensors {[s['name'] + ':' + s['type'] for s in plan['sensors']]}, "
                    f"odometry {odo['source']}, product {run_dir if on['keeper'] else 'off'}"),
        container,
        *[TimerAction(period=RS_STAGGER_S * (i + 1), actions=[
            LoadComposableNodes(target_container=container, composable_node_descriptions=[n])])
          for i, n in enumerate(later)],
        # the container dying ends the whole launch, so live-map.service (Restart=always) restarts it
        RegisterEventHandler(OnProcessExit(target_action=container, on_exit=[
            LogInfo(msg="live map: the container exited; stopping"), EmitEvent(event=Shutdown(reason="container exited"))]))]
    tmp = (cfg.get("keeper") or {}).get("run_dir", "/run/live-map")
    for s in plan["livox"]:
        try:
            get_package_share_directory("livox_ros_driver2")
        except Exception:   # noqa: BLE001 - PackageNotFoundError: not built or not sourced
            actions.append(LogInfo(msg=f"live map: sensor {s['name']}: livox_ros_driver2 not found "
                                       "(scripts/build_livox.sh); the lidar is not started"))
            continue
        os.makedirs(tmp, exist_ok=True)
        path = os.path.join(tmp, f"livox_{s['name']}.json")
        with open(path, "w") as f:
            json.dump(SN.livox_config(s), f, indent=1)
        actions.append(Node(package="livox_ros_driver2", executable="livox_ros_driver2_node",
                            name=f"livox_{s['name']}", output="screen", parameters=[SN.livox_params(s, path)]))
    for imu in plan["livox_imu"] if plan["livox"] else []:   # the lidar's IMU in m/s^2, in its own frame
        actions.append(Node(package="x650_lidar_imu", executable="lidar_imu", name=imu["name"], output="screen",
                            parameters=[{"in": imu["in"], "out": imu["out"], "frame": imu["frame"],
                                         "accel_scale": imu["accel_scale"]}]))
        actions.append(Node(
            package="tf2_ros", executable="static_transform_publisher", name=f"mount_{imu['name']}",
            arguments=["--x", str(imu["xyz"][0]), "--y", str(imu["xyz"][1]), "--z", str(imu["xyz"][2]),
                       "--roll", str(imu["rpy"][0]), "--pitch", str(imu["rpy"][1]), "--yaw", str(imu["rpy"][2]),
                       "--frame-id", imu["parent"], "--child-frame-id", imu["frame"]]))
    for m in plan["mounts"]:
        actions.append(Node(
            package="tf2_ros", executable="static_transform_publisher", name=m["name"],
            arguments=["--x", str(m["xyz"][0]), "--y", str(m["xyz"][1]), "--z", str(m["xyz"][2]),
                       "--roll", str(m["rpy"][0]), "--pitch", str(m["rpy"][1]), "--yaw", str(m["rpy"][2]),
                       "--frame-id", "base_link", "--child-frame-id", m["child"]]))
    if on["status"]:
        actions.append(Node(package="x650_live_map", executable="status_bridge", name="live_map_status",
                            output="screen", parameters=[{"config": cfg_path}]))
    if on["keeper"]:
        actions.append(Node(package="x650_live_map", executable="map_keeper", name="live_map_keeper",
                            output="screen", parameters=[{"config": cfg_path, "run_dir": run_dir}]))
    return actions


def generate_launch_description():
    default = os.path.join(get_package_share_directory("x650_live_map"), "config", "live_map.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default),
        DeclareLaunchArgument("vslam", default_value="true"),
        DeclareLaunchArgument("nvblox", default_value="true"),
        DeclareLaunchArgument("status", default_value="true"),
        DeclareLaunchArgument("keeper", default_value="true"),
        OpaqueFunction(function=_nodes),
    ])
