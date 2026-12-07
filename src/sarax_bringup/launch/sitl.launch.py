"""SITL coexistence bringup.

Assumes the user is already running PX4-SITL + Gazebo via:

    cd ~/wspaces/PX4-Autopilot
    make px4_sitl gz_sarax_plus

That command loads the SDF with the gz_ros2_control-system plugin, but the
plugin needs the URDF before it can configure -- so this launch starts
robot_state_publisher and the controller spawners on the ROS 2 side.

Nothing here talks to PX4; the two stacks meet only through Gazebo physics.

Usage:
    ros2 launch sarax_bringup sitl.launch.py
    ros2 launch sarax_bringup sitl.launch.py controller:=joint_impedance_controller
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from sarax_bringup import profile as sarax_profile


def generate_launch_description():
    prof = sarax_profile.load()  # SARAX_TARGET (default sitl)
    get = lambda key: sarax_profile.get(prof, key)  # noqa: E731
    use_sim_time = bool(get("use_sim_time"))
    camera_tf_pose = [str(v) for v in get("camera_tf")]
    controller_arg = DeclareLaunchArgument(
        "controller",
        default_value="forward_effort_controller",
        description="Which controller to spawn besides joint_state_broadcaster.",
    )
    controller = LaunchConfiguration("controller")
    camera_arg = DeclareLaunchArgument(
        "camera",
        default_value="true",
        description="Publish the Gazebo camera TF (needs the camera in the spawned model; scripts/ros.sh passes it from SARAX_CAMERA).",
    )

    xacro_file = PathJoinSubstitution(
        [FindPackageShare("sarax_description"), "urdf", "sarax_plus.urdf.xacro"]
    )
    robot_description_content = Command(
        [FindExecutable(name="xacro"), " ", xacro_file, " hardware:=gazebo"]
    )
    # Wrapped as a string: launch_ros otherwise tries to parse the URDF as YAML.
    robot_description = {
        "robot_description": ParameterValue(robot_description_content, value_type=str)
    }

    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[robot_description, {"use_sim_time": use_sim_time}],
    )

    jsb_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster",
                   "--controller-manager", "/controller_manager",
                   "--controller-manager-timeout", "60"],
        output="screen",
    )
    ctrl_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[controller,
                   "--controller-manager", "/controller_manager",
                   "--controller-manager-timeout", "60"],
        output="screen",
    )
    after_jsb = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=jsb_spawner,
            on_exit=[ctrl_spawner],
        )
    )

    camera_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=[
            *camera_tf_pose,
            get("frames.gz_base_link"),
            get("frames.gz_camera"),
        ],
        output="screen",
        condition=IfCondition(LaunchConfiguration("camera")),
    )

    base_link_bridge = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=[
            "0", "0", "0",
            "0", "0", "0", "1",
            get("frames.gz_base_link"),
            get("frames.base_link"),
        ],
        output="screen",
    )

    return LaunchDescription([
        controller_arg,
        camera_arg,
        rsp,
        jsb_spawner,
        after_jsb,
        camera_tf,
        base_link_bridge,
    ])
