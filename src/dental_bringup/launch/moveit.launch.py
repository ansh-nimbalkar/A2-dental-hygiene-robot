# Copyright (c) 2021 PickNik, Inc.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the {copyright_holder} nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

#
# Author: Denis Stogl

"""MoveIt and dental motion using the workflow's already expanded robot model."""

from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro
import yaml


def _setup(context):
    with open(LaunchConfiguration("rack_config").perform(context)) as stream:
        rack_config=yaml.safe_load(stream)
    mode = LaunchConfiguration("robot_mode").perform(context)
    fake = mode == "fake"
    # Use the same Xacro reader as ur_control, including its XML banner and
    # whitespace, so all consumers receive an identical robot_description.
    model = xacro.process_file(
        LaunchConfiguration("robot_description_file").perform(context),
    ).toprettyxml(indent="  ")
    plugin = ET.fromstring(model).findtext("ros2_control/hardware/plugin")
    expected = "mock_components/GenericSystem" if fake else "ur_robot_driver/URPositionHardwareInterface"
    if plugin != expected:
        raise RuntimeError(f"{mode} mode requires hardware plugin {expected}")
    share = Path(get_package_share_directory("ur_moveit_config"))

    def config(name):
        with (share / "config" / name).open() as stream:
            return yaml.safe_load(stream)

    description = {"robot_description": ParameterValue(model, value_type=str)}
    semantic_model = xacro.process_file(
        str(share / "srdf/ur.srdf.xacro"), mappings={"name": "ur", "prefix": ""},
    )
    camera_frame=ET.fromstring(model).find("joint[@name='dental_wrist_camera_joint']/child").get("link")
    # Only fixed mating contacts. Camera/plate checks against wrist_2 and the
    # rest of the arm/workcell remain active throughout planning and execution.
    for first,second in [("dental_ee_cad_origin","dental_ee_bristles"),
                         ("wrist_3_link","dental_camera_mount"),
                         ("dental_camera_mount",camera_frame),
                         ("dental_camera_mount","dental_receiver_housing"),
                         ("dental_receiver_housing","dental_ee_cad_origin")]:
        adjacent = semantic_model.createElement("disable_collisions")
        for key,value in {"link1":first,"link2":second,"reason":"Adjacent"}.items():adjacent.setAttribute(key,value)
        semantic_model.documentElement.appendChild(adjacent)
    semantic = {"robot_description_semantic": semantic_model.toxml()}
    kinematics = str(share / "config/kinematics.yaml")
    planning = {"robot_description_planning": config("joint_limits.yaml")}
    ompl = config("ompl_planning.yaml")
    # The longer tool needs finer collision sampling than the upstream arm-only view.
    ompl["ur_manipulator"]["longest_valid_segment_fraction"] = 0.002
    pipeline = {"move_group": {
        "planning_plugin": "ompl_interface/OMPLPlanner",
        "request_adapters": " ".join([
            "default_planner_request_adapters/AddTimeOptimalParameterization",
            "default_planner_request_adapters/FixWorkspaceBounds",
            "default_planner_request_adapters/FixStartStateBounds",
            "default_planner_request_adapters/FixStartStateCollision",
            "default_planner_request_adapters/FixStartStatePathConstraints",
        ]),
        "start_state_max_bounds_error": 0.1,
        **ompl,
        "path_tolerance": 0.005,
    }}
    controller = "joint_trajectory_controller" if fake else "scaled_joint_trajectory_controller"
    controller_config = config("controllers.yaml")[controller]
    controller_config["default"] = True
    allow_execution = ParameterValue(LaunchConfiguration("allow_execution"), value_type=bool)
    shared = [description, semantic, kinematics, planning, {"use_sim_time": False}]
    # Extend the installed upstream view without maintaining a duplicate RViz file.
    with (share / "rviz/view_robot.rviz").open() as stream:
        view = yaml.safe_load(stream)
    manager = view["Visualization Manager"]
    manager["Global Options"].update({"Fixed Frame": "base_link", "Background Color": "28; 33; 43"})
    manager["Views"]["Current"].update({
        "Distance": 1.45, "Pitch": 0.65, "Yaw": 1.1,
        "Focal Point": {"X": 0.43, "Y": 0.0, "Z": 0.15},
    })
    for display in manager["Displays"]:
        if display.get("Class") == "rviz_default_plugins/Grid":
            display.update({"Cell Size": 0.1, "Plane Cell Count": 16, "Alpha": 0.22,
                            "Line Style": {"Value": "Lines", "Line Width": 0.001}})
        if display.get("Class") == "moveit_rviz_plugin/MotionPlanning":
            display["Scene Geometry"]["Scene Alpha"] = 1.0
    # Discard the upstream desktop's saved dock state; size for a normal laptop.
    view["Window Geometry"] = {"Width": 1500, "Height": 900, "X": 20, "Y": 30,
                               "Hide Left Dock": False, "Hide Right Dock": False}
    manager["Displays"].append({
        "Class": "rviz_default_plugins/MarkerArray", "Name": "Dental blemishes",
        "Enabled": True, "Value": True,
        "Topic": {"Value": "/dental/perception/blemishes", "Depth": 1,
                         "Reliability Policy": "Reliable", "Durability Policy": "Transient Local"},
    })
    manager["Displays"].append({
        "Class": "rviz_default_plugins/MarkerArray", "Name": "Brush contact path",
        "Enabled": True, "Value": True,
        "Topic": {"Value": "/dental/motion/brushing_path", "Depth": 1,
                  "Reliability Policy": "Reliable", "Durability Policy": "Transient Local"},
    })
    overlays = [("Jaw localisation", "/dental/perception/localisation_overlay"),
                ("Tooth inspection - blemishes", "/dental/perception/overlay")]
    if LaunchConfiguration("enable_tool_return").perform(context) == "true" and not fake:
        overlays.append(("Tool rack - colour and geometry", "/dental/perception/rack_overlay"))
    for name, topic in overlays:
        manager["Displays"].append({
            "Class": "rviz_default_plugins/Image", "Name": name,
            "Enabled": True, "Value": True, "Transport Hint": "raw",
            "Normalize Range": True, "Min Value": 0.0, "Max Value": 1.0,
            "Topic": {"Value": topic, "Depth": 1, "History Policy": "Keep Last",
                      "Reliability Policy": "Reliable", "Durability Policy": "Volatile"},
        })
    frames = ["base_link", "tool0", "dental_model", "dental_brush_tip", "camera_color_optical_frame", "tool_rack", "dental_tool_tip"]
    frames += ["dental_camera_mount","dental_receiver_housing",camera_frame]
    frames += [f"tooth_{i:02d}" for i in range(1, 11)]
    manager["Displays"].append({
        "Class": "rviz_default_plugins/TF", "Name": "Dental coordinate frames",
        "Enabled": True, "Value": True, "Show Axes": True,
        "Show Arrows": False, "Show Names": False, "Marker Scale": 0.04,
        "Frames": {"All Enabled": False, **{frame: {"Value": True} for frame in frames}},
    })
    manager["Displays"].append({
        "Class": "rviz_default_plugins/PointCloud2", "Name": "Live wrist depth",
        "Enabled": True, "Value": True, "Style": "Points", "Size (Pixels)": 2,
        "Alpha": 1.0, "Decay Time": 0.0, "Color Transformer": "RGB8",
        "Position Transformer": "XYZ",
        "Topic": {"Value": "/dental/perception/depth_cloud", "Depth": 1,
                  "Reliability Policy": "Best Effort", "Durability Policy": "Volatile"},
    })
    temporary_view = tempfile.TemporaryDirectory(prefix="dental_rviz_")
    view_path = Path(temporary_view.name) / "workflow.rviz"
    view_path.write_text(yaml.safe_dump(view, sort_keys=False))

    def cleanup(_context):
        temporary_view.cleanup()
        return []

    # Native RViz must not load Qt/GTK plugins inherited from OpenCV or Snap IDEs.
    gui_environment = dict(context.environment)
    for key in ("QT_QPA_PLATFORM_PLUGIN_PATH", "QT_QPA_FONTDIR", "QT_PLUGIN_PATH",
                "GTK_PATH", "GTK_EXE_PREFIX", "GTK_IM_MODULE_FILE", "GIO_MODULE_DIR",
                "GDK_PIXBUF_MODULE_FILE", "GDK_PIXBUF_MODULEDIR"):
        value = gui_environment.get(key, "")
        if "/cv2/" in value or "/snap/" in value:
            gui_environment.pop(key)

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        Node(
            package="moveit_ros_move_group", executable="move_group", output="screen",
            parameters=shared + [pipeline, {
                "publish_robot_description_semantic": True,
                "allow_trajectory_execution": allow_execution,
                "moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager",
                "moveit_simple_controller_manager": {
                    "controller_names": [controller], controller: controller_config,
                },
                "moveit_manage_controllers": False,
                "trajectory_execution.allowed_execution_duration_scaling": 1.2,
                "trajectory_execution.allowed_goal_duration_margin": 0.5,
                "trajectory_execution.allowed_start_tolerance": 0.01,
                "trajectory_execution.execution_duration_monitoring": fake,
                "publish_planning_scene": True, "publish_geometry_updates": True,
                "publish_state_updates": True, "publish_transforms_updates": True,
            }],
        ),
        Node(
            package="rviz2", executable="rviz2", name="rviz2_moveit", output="log",
            condition=IfCondition(LaunchConfiguration("launch_rviz")),
            arguments=["-d", str(view_path)],
            env=gui_environment,
            parameters=shared + [pipeline],
        ),
        Node(
            package="dental_motion", executable="motion_node", name="motion", output="screen",
            parameters=shared + [LaunchConfiguration("brushing_config"), {
                "allow_real_contact_execution": ParameterValue(LaunchConfiguration("allow_real_contact_execution"), value_type=bool),
                "velocity_scaling": float(LaunchConfiguration("velocity_scaling").perform(context) or (.30 if fake else .15)),
                "acceleration_scaling": float(LaunchConfiguration("acceleration_scaling").perform(context) or (.20 if fake else .10)),
                "robot_mode": mode, "planning_group": "ur_manipulator", "target_link": "tool0",
                "enable_tool_return": ParameterValue(LaunchConfiguration("enable_tool_return"), value_type=bool),
                "rack_motion_speed_mps": float(rack_config["insertion_speed_mps"]),
                "rack_release_clearance_m": float(rack_config.get("release_clearance_m",.003)),
                "rack_upper_extension_m": float(rack_config.get("upper_extension_m",0.)),
                "rack_approach_distance_m": float(rack_config["approach_distance_m"]),
                "allow_fake_execution": allow_execution if fake else False,
                "allow_real_execution": False if fake else allow_execution,
                "max_real_joint_excursion_rad": ParameterValue(LaunchConfiguration("max_real_joint_excursion_rad"), value_type=float),
                "max_joint_excursion_rad": ParameterValue(LaunchConfiguration("max_joint_excursion_rad"), value_type=float),
            }],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("enable_tool_return", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("rack_config", default_value=str(Path(get_package_share_directory("dental_description"))/"config/rack.yaml")),
        DeclareLaunchArgument("velocity_scaling", default_value="", description="Transit joint velocity fraction; default fake=0.30, real=0.15"),
        DeclareLaunchArgument("acceleration_scaling", default_value="", description="Transit joint acceleration fraction; default fake=0.20, real=0.10"),
        DeclareLaunchArgument("brushing_config", default_value=str(Path(get_package_share_directory("dental_motion")) / "config/brushing.yaml")),
        DeclareLaunchArgument("allow_real_contact_execution", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("robot_description_file", description="Expanded UR5e and dental assembly URDF"),
        DeclareLaunchArgument("robot_mode", choices=["fake", "real"]),
        DeclareLaunchArgument("allow_execution", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("max_real_joint_excursion_rad", default_value="0.0",
                              description="Optional raw joint excursion cap, in [0, pi] radians; 0 disables it"),
        DeclareLaunchArgument("max_joint_excursion_rad", default_value="3.141592653589793",
                              description="Start-centred joint window per request, in (0, 2*pi) radians"),
        DeclareLaunchArgument("launch_rviz", default_value="true", choices=["true", "false"]),
        OpaqueFunction(function=_setup),
    ])
