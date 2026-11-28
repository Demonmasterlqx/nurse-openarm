# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


ARM_VERSIONS = {
    alias: version
    for version in (1, 2)
    for prefix in ("", "openarm_")
    for alias in (
        f"{prefix}v{version}.0",
        f"{prefix}v{version}0",
        f"{prefix}v{version}_0",
    )
}
BRINGUP_CONFIG = get_package_share_path("openarm_mit_bringup") / "config"
DESCRIPTION = get_package_share_path("openarm_description")


def launch_description(nodes, rviz_default, calibration=False):
    def setup(context):
        version = ARM_VERSIONS[LaunchConfiguration("arm_type").perform(context)]
        mappings = {
            name: LaunchConfiguration(name).perform(context)
            for name in (
                "use_fake_hardware",
                "left_can_interface",
                "right_can_interface",
                "can_fd",
                "feedback_timeout_ms",
                "feedback_timeout_action",
            )
        }
        if mappings["left_can_interface"] == mappings["right_can_interface"]:
            raise ValueError("left_can_interface and right_can_interface must differ")
        mappings.update(
            robot_preset=f"v{version}/default_bimanual", ros2_control="true"
        )
        options = {"home": LaunchConfiguration("home").perform(context) == "true"}
        if calibration:
            selected = LaunchConfiguration("grippers").perform(context)
            options["grippers"] = [s for s in ("left", "right") if selected in (s, "both")]
        actions = nodes(
            version,
            DESCRIPTION / "urdf/openarm.urdf.xacro",
            mappings,
            LaunchConfiguration("control_mode").perform(context),
            **options,
        )
        if calibration:
            return actions
        actions.append(
            IncludeLaunchDescription(
                str(get_package_share_path("openarm_vr_ik") / "launch/vr_ik.launch.py"),
                launch_arguments={"arm": f"v{version}"}.items(),
                condition=IfCondition(LaunchConfiguration("vr_ik")),
            )
        )
        return actions

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "arm_type", default_value="v1.0", choices=list(ARM_VERSIONS)
            ),
            DeclareLaunchArgument(
                "control_mode",
                default_value="impedance",
                choices=["impedance", "gravity"],
            ),
            DeclareLaunchArgument("home", default_value="true", choices=["true", "false"]),
            DeclareLaunchArgument("use_fake_hardware", default_value="true"),
            DeclareLaunchArgument("right_can_interface", default_value="can_right"),
            DeclareLaunchArgument("left_can_interface", default_value="can_left"),
            DeclareLaunchArgument("can_fd", default_value="true"),
            DeclareLaunchArgument("feedback_timeout_ms", default_value="20"),
            DeclareLaunchArgument(
                "feedback_timeout_action",
                default_value="stop",
                choices=["warn", "stop"],
            ),
            (DeclareLaunchArgument("grippers", default_value="none", choices=["none", "left", "right", "both"])
             if calibration else DeclareLaunchArgument("vr_ik", default_value="true", choices=["true", "false"])),
            DeclareLaunchArgument("rviz", default_value=rviz_default),
            OpaqueFunction(function=setup),
        ]
    )


def control_nodes(version, robot_description, control_mode, home, grippers=(), after_home=()):
    names = [
        "joint_state_broadcaster",
        "left_mit_controller",
        "right_mit_controller",
        "left_joint_trajectory_controller",
        "right_joint_trajectory_controller",
        "left_gripper_controller",
        "right_gripper_controller",
    ]
    if version == 1:
        names.extend(["-p", str(BRINGUP_CONFIG / "openarm_v1_tips.yaml")])
    initial_mode = "impedance" if home else control_mode
    overrides = {f"{side}_mit_controller.node_options_args":
                 ["--ros-args", "-p", f"initial_control_mode:={initial_mode}"] for side in ("left", "right")}
    for side in grippers:
        overrides[f"{side}_gripper_controller.node_options_args"] = [
            "--ros-args", "--params-file", str(BRINGUP_CONFIG / "openarm_gripper_calibration.yaml")
        ]
    spawner = Node(package="controller_manager", executable="spawner", output="screen", arguments=names)
    on_ready = list(after_home)
    handlers = []
    if home:
        homing = Node(package="openarm_mit_bringup", executable="openarm_home", output="screen",
                      arguments=["--control-mode", control_mode])

        def on_success(stage, following):
            def proceed(event, context):
                if context.is_shutdown:
                    return []
                if event.returncode != 0:
                    raise RuntimeError(f"Startup {stage} failed (exit {event.returncode})")
                return following
            return proceed

        handlers = [RegisterEventHandler(OnProcessExit(target_action=spawner,
                        on_exit=on_success("controller activation", [homing]))),
                    RegisterEventHandler(OnProcessExit(target_action=homing,
                        on_exit=on_success("homing", on_ready)))]
    return [
        *handlers,
        Node(
            package="openarm_command_gateway",
            executable="command_gateway",
            output="screen",
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[robot_description],
        ),
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            output="screen",
            parameters=[
                robot_description,
                str(BRINGUP_CONFIG / "openarm_bimanual_mit_controllers.yaml"),
                overrides,
            ],
        ),
        spawner,
        *([] if home else on_ready),
    ]


def rviz_node(config, parameters):
    return Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", str(config)],
        parameters=parameters,
        condition=IfCondition(LaunchConfiguration("rviz")),
    )
