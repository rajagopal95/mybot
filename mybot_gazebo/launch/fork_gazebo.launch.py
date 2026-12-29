import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    use_camera = LaunchConfiguration("use_camera")

    pkg_description = get_package_share_directory("mybot_description")
    pkg_gazebo = get_package_share_directory("mybot_gazebo")
    pkg_gazebo_ros = get_package_share_directory("gazebo_ros")

    # spawn_entity.py rewrites package:// to model://. Gazebo resolves
    # model://mybot_description/... only if the directory CONTAINING
    # mybot_description is on GAZEBO_MODEL_PATH, and /usr/share/gazebo-11/models
    # holds ground_plane + sun used by hospital.world. Setting it here (instead of
    # in a terminal) guarantees gzserver and gzclient both inherit it.
    model_path = ":".join([
        "/usr/share/gazebo-11/models",
        os.path.dirname(pkg_description),
        # aws_robomaker_warehouse_* models used by the warehouse worlds
        os.path.join(pkg_gazebo, "models"),
    ])

    # world_name: any file in mybot_gazebo/worlds (hospital.world, small_warehouse.world, ...)
    # Some warehouse model files reference meshes as "models/<name>/meshes/..." (no model://).
    # Gazebo finds those only if the folder CONTAINING "models" is on GAZEBO_RESOURCE_PATH.
    resource_path = ":".join([
        p for p in [
            os.environ.get("GAZEBO_RESOURCE_PATH", "/usr/share/gazebo-11"),
            pkg_gazebo,
        ] if p
    ])

    world_file = PathJoinSubstitution([
        pkg_gazebo,
        "worlds",
        LaunchConfiguration("world_name"),
    ])

    # xacro_name: any file in mybot_description/urdf
    xacro_file = PathJoinSubstitution([
        pkg_description,
        "urdf",
        LaunchConfiguration("xacro_name"),
    ])

    # The controllers yaml is loaded by the gazebo_ros2_control plugin declared
    # in fork_robot.urdf.xacro ($(find mybot_gazebo)/config/fork_controllers.yaml),
    # so it is not referenced here.

    declare_world = DeclareLaunchArgument(
        "world_name",
        default_value="no_roof_small_warehouse.world",
        description="World file in mybot_gazebo/worlds.",
    )
    declare_xacro = DeclareLaunchArgument(
        "xacro_name",
        default_value="fork_redesigned.urdf.xacro",
        description=(
            "Robot xacro in mybot_description/urdf. fork_robot.urdf.xacro wraps the "
            "Fusion export and adds base_footprint and ros2_control."
        ),
    )
    declare_x = DeclareLaunchArgument("x_pose", default_value="0.0")
    declare_y = DeclareLaunchArgument("y_pose", default_value="0.0")
    declare_yaw = DeclareLaunchArgument("yaw_pose", default_value="0.0")

    declare_use_camera = DeclareLaunchArgument(
        "use_camera",
        default_value="true",
        description=(
            "Enable the RGB camera on the fork-bottom crossbar. Set false "
            "for lower-overhead headless navigation."
        ),
    )

    # Expand the xacro selected by xacro_name.
    # Compact the XML to avoid the long ROS parameter override problem.
    robot_description_content = Command([
        "bash -c \"set -o pipefail; xacro ",
        xacro_file,
        " use_camera:=",
        use_camera,
        " | python3 -c 'import sys,xml.etree.ElementTree as ET; "
        "sys.stdout.write(ET.tostring("
        "ET.fromstring(sys.stdin.read()),"
        "encoding=\\\"unicode\\\"))' "
        "| tr -s '\\n' ' '\"",
    ])

    robot_description = ParameterValue(
        robot_description_content,
        value_type=str,
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                pkg_gazebo_ros,
                "launch",
                "gazebo.launch.py",
            )
        ),
        launch_arguments={
            "world": world_file,
            "verbose": "true",
        }.items(),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "robot_description": robot_description,
                "use_sim_time": True,
            }
        ],
    )

    # Delay spawn until warehouse Collada collision spaces finish loading.
    # Spawning ray sensors (lidar/ultrasonics) too early segfaults ODE
    # (RaySensor::UpdateRays / dSpaceCollide2) → gzserver dies → no /clock,
    # no odom/map TF → RViz "No tf" / empty Fixed Frame.
    spawn_robot = TimerAction(
        period=6.0,
        actions=[
            Node(
                package="gazebo_ros",
                executable="spawn_entity.py",
                name="spawn_fork_robot",
                output="screen",
                arguments=[
                    "-entity",
                    "fork_robot",
                    "-topic",
                    "robot_description",
                    "-x",
                    LaunchConfiguration("x_pose"),
                    "-y",
                    LaunchConfiguration("y_pose"),
                    "-z",
                    "0.05",
                    "-Y",
                    LaunchConfiguration("yaw_pose"),
                ],
            )
        ],
    )

    # gazebo_ros2_control creates /controller_manager from the Xacro plugin.
    # Start the controllers after Gazebo + ros2_control are ready. If the
    # spawners report "controller_manager not available", raise these periods.
    spawn_joint_state_broadcaster = TimerAction(
        period=14.0,
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                name="fork_joint_state_broadcaster_spawner",
                arguments=[
                    "joint_state_broadcaster",
                    "--controller-manager",
                    "/controller_manager",
                ],
                output="screen",
            )
        ],
    )

    spawn_diff_drive = TimerAction(
        period=16.0,
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                name="fork_diff_drive_spawner",
                arguments=[
                    "diff_drive_controller",
                    "--controller-manager",
                    "/controller_manager",
                ],
                output="screen",
            )
        ],
    )

    spawn_fork_controller = TimerAction(
        period=18.0,
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                name="fork_position_controller_spawner",
                arguments=[
                    "fork_position_controller",
                    "--controller-manager",
                    "/controller_manager",
                ],
                output="screen",
            )
        ],
    )

    # Rewrite Gazebo FLT_MAX clears to max_range so Nav2 RangeSensorLayer accepts them.
    ultrasonic_range_fixer = Node(
        package="mybot_gazebo",
        executable="ultrasonic_range_fixer",
        name="ultrasonic_range_fixer",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    # Nav2 velocity_smoother publishes /cmd_vel. Guard republishes to
    # /cmd_vel_safe; remapping below makes the diff-drive use that topic.
    ultrasonic_guard = Node(
        package="mybot_gazebo",
        executable="ultrasonic_guard",
        name="ultrasonic_guard",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "input_topic": "/cmd_vel",
            "output_topic": "/cmd_vel_safe",
            "front_stop": 0.14,
            "front_slow": 0.40,
            "rear_stop": 0.14,
            "rear_slow": 0.40,
            "side_stop": 0.08,
            "stale_after": 0.5,
            "stop_on_stale": False,
            "min_scale": 0.08,
            "pivot_assist": False,
            "pivot_w_min": 0.05,
            "pivot_v_eps": 0.02,
            "pivot_creep": 0.0,
        }],
    )

    scan_filter = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("mybot_slam"),
                "launch", "scan_filter.launch.py")
        ),
        launch_arguments={
            "use_sim_time": "true",
            "filter_config": os.path.join(pkg_gazebo, "config", "fork_scan_filter.yaml"),
        }.items(),
    )
    return LaunchDescription([
        SetEnvironmentVariable("GAZEBO_MODEL_PATH", model_path),
        SetEnvironmentVariable("GAZEBO_RESOURCE_PATH", resource_path),
        SetEnvironmentVariable("GAZEBO_MODEL_DATABASE_URI", ""),
        LogInfo(msg="GAZEBO_MODEL_PATH=" + model_path),
        declare_world,
        declare_xacro,
        declare_x,
        declare_y,
        declare_yaw,
        declare_use_camera,
        gazebo,
        robot_state_publisher,
        TimerAction(
            period=2.0,
            actions=[spawn_robot],
        ),
        spawn_joint_state_broadcaster,
        spawn_diff_drive,
        spawn_fork_controller,
        scan_filter,
        ultrasonic_range_fixer,
        ultrasonic_guard,
    ])
