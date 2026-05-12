import os
import subprocess
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def _default_config_dir() -> Path:
    # Use the config/ folder bundled with this package
    try:
        share = get_package_share_directory("mdp_greenhouse_gazebo")
        return Path(share) / "config"
    except Exception:
        return Path.cwd()


GENERATED_WORLD = "/tmp/greenhouse_generated.world"
APRILTAG_MODELS_DIR = "/tmp/apriltag_models"
APRILTAG_MEDIA_DIR = "/tmp/apriltag_media"


def generate_world_and_launch(context, *args, **kwargs):
    config_path = LaunchConfiguration("config_path").perform(context)
    tags_path = LaunchConfiguration("tags_path").perform(context)
    gui = LaunchConfiguration("gui").perform(context)

    # Add generated AprilTag models to Gazebo's search path before launching
    current = os.environ.get("GAZEBO_MODEL_PATH", "")
    os.environ["GAZEBO_MODEL_PATH"] = f"{APRILTAG_MODELS_DIR}:{current}"

    # Add shared AprilTag media dir so OGRE resolves file:// texture URIs
    current_media = os.environ.get("GAZEBO_MEDIA_PATH", "")
    os.environ["GAZEBO_MEDIA_PATH"] = f"{APRILTAG_MEDIA_DIR}:{current_media}"

    # Generate the world file and AprilTag models synchronously before Gazebo starts
    from mdp_greenhouse_gazebo.world_generator import generate_world
    generate_world(Path(config_path), Path(tags_path), Path(GENERATED_WORLD),
                   models_dir=Path(APRILTAG_MODELS_DIR),
                   media_dir=Path(APRILTAG_MEDIA_DIR))

    mirte_gazebo_share = get_package_share_directory("mirte_gazebo")

    gazebo_launch = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            str(Path(mirte_gazebo_share) / "launch" / "gazebo_mirte_world_generated.launch.xml")
        ),
        launch_arguments={
            "generated_world": GENERATED_WORLD,
            "gui": gui,
        }.items(),
    )

    # Replace upstream spawn_mirte_master.launch.xml: same robot_state_publisher
    # + spawn_entity, but WITHOUT -unpause. The upstream flag pauses physics,
    # spawns the URDF, then unpauses — the unpause races gazebo_ros2_control
    # joint registration and ODE deref's null. Since gazebo starts unpaused by
    # default, dropping -unpause lets the URDF spawn into a running world and
    # gazebo_ros2_control finishes init in-line, no race.
    mirte_desc_share = get_package_share_directory("mirte_master_description")
    robot_xacro_path = str(Path(mirte_desc_share) / "urdf" / "mirte_master.xacro")
    robot_description = Command([
        "xacro ", robot_xacro_path,
        " sim:=True arm_enable:=True sonar_enable:=True",
        " lidar_enable:=True depth_camera_enable:=True",
    ])

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{
            "robot_description": ParameterValue(robot_description, value_type=str),
            "use_sim_time": True,
        }],
    )

    spawn_entity = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name="spawn_urdf",
        output="screen",
        arguments=[
            "-topic", "/robot_description",
            "-entity", "mirte",
            "-b",
            "-x", "2.5", "-y", "5.0", "-z", "0.021444",
            "-R", "0", "-P", "0", "-Y", "0",
        ],
    )

    controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "mirte_master_arm_controller",
            "mirte_master_gripper_controller",
        ],
        parameters=[{"use_sim_time": True}],
    )

    wheel_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["pid_wheels_controller", "mirte_base_controller"],
        parameters=[{"use_sim_time": True}],
    )

    zero_cmd_vel = ExecuteProcess(
        cmd=["ros2", "topic", "pub", "/zero_cmd_vel",
             "geometry_msgs/msg/Twist", "{}", "-r", "100"],
    )

    twist_mux = Node(
        package="twist_mux",
        executable="twist_mux",
        remappings=[("/cmd_vel_out", "/cmd_vel")],
        parameters=[
            str(Path(mirte_gazebo_share) / "config" / "twist_mux.yaml"),
            {"use_sim_time": True},
        ],
    )

    return [
        gazebo_launch,
        robot_state_publisher,
        spawn_entity,
        controller_spawner,
        wheel_spawner,
    ]


def generate_launch_description():
    default_dir = str(_default_config_dir())

    return LaunchDescription([
        DeclareLaunchArgument(
            "config_path",
            default_value=str(Path(default_dir) / "greenhouse_config.yaml"),
            description="Path to greenhouse_config.yaml",
        ),
        DeclareLaunchArgument(
            "tags_path",
            default_value=str(Path(default_dir) / "tag_locations.json"),
            description="Path to tag_locations.json",
        ),
        DeclareLaunchArgument(
            "gui",
            default_value="true",
            description="Launch Gazebo GUI",
        ),
        OpaqueFunction(function=generate_world_and_launch),
    ])
