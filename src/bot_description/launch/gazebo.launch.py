import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, GroupAction
from launch.substitutions import Command, LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.conditions import UnlessCondition, IfCondition

def generate_launch_description():
    use_simple_controller_arg = DeclareLaunchArgument(
        "use_simple_controller",
        default_value="True",
    )

    use_simple_controller = LaunchConfiguration("use_simple_controller")

    robot_description_dir = get_package_share_directory("bot_description")

    model_arg = DeclareLaunchArgument(name="model", default_value=os.path.join(robot_description_dir, "urdf", "robot.urdf.xacro"), description="Absolute path to robot urdf file")

    gazebo_resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=[str(Path(robot_description_dir).parent.resolve())]
    )

    robot_description = ParameterValue(Command(["xacro ", LaunchConfiguration("model")]), value_type=str)

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", os.path.join(robot_description_dir, "rviz", "display.rviz")]
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(
                get_package_share_directory("ros_gz_sim"),
                "launch"
            ),
            "/gz_sim.launch.py"
        ]),
        launch_arguments=[
            ("gz_args", [" -v 4", " -r", " empty.sdf"])
        ]
    )

    gz_spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=["-topic", "robot_description", "-name", "bot"]
    )

    gz_ros2_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
        ],
        remappings=[
            ('/imu', '/bot_controller/imu_out')
        ]
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager"
        ]
    )

    wheel_controller_spawner = GroupAction(
        condition=UnlessCondition(use_simple_controller),
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[
                    "bot_controller", 
                    "--controller-manager", 
                    "/controller_manager"
                ]
            ),
            Node(
                package="bot_state_controllers",
                executable="noisy_controller"
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[
                    {
                        "robot_description": robot_description,
                        "use_sim_time": True
                    }
                ]
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                arguments=["--x", "0", "--y", "0","--z", "0.2",
                        "--qx", "1", "--qy", "0", "--qz", "0", "--qw", "0",
                        "--frame-id", "base_footprint_ekf",
                        "--child-frame-id", "imu_link_ekf"],
            ),
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_filter_node",
                output="screen",
                parameters=[os.path.join(get_package_share_directory("bot_description"), "config", "ekf.yaml")],
            ),
            Node(
                package="bot_localization",
                executable="imu_republisher"
            )
        ]
    )

    simple_controller = GroupAction(
        condition=IfCondition(use_simple_controller),
        actions=[
            Node(
                package="bot_state_controllers",
                executable="robot_state_publisher",
                parameters=[
                    {"robot_description": robot_description}
                ]
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[
                    "simple_velocity_controller",
                    "--controller-manager",
                    "/controller_manager"
                ]
            ),
            Node(
                package="bot_state_controllers",
                executable="simple_speed_controller"
            ),
            Node(
                package="bot_state_controllers",
                executable="noisy_controller"
            ),
            Node(
                package="bot_localization",
                executable="kalman_filter"
            )
        ]
    )

    return LaunchDescription([
        use_simple_controller_arg,
        model_arg,
        gazebo_resource_path,
        rviz_node,
        gazebo,
        gz_spawn_entity,
        gz_ros2_bridge,
        joint_state_broadcaster_spawner,
        wheel_controller_spawner,
        simple_controller
    ])