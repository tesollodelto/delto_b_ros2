from launch import LaunchDescription
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    declared_arguments = []

    # IP / Port
    declared_arguments += [
        DeclareLaunchArgument(
            "delto_ip",   default_value="169.254.186.72", description="IP address for gripper"),
        DeclareLaunchArgument("delto_port", default_value="502",
                              description="Port for gripper"),
        DeclareLaunchArgument("p_gain",     default_value="1",
                              description="P gain for gripper"),
        DeclareLaunchArgument("d_gain",     default_value="2",
                              description="D gain for gripper"),
    ]
    delto_ip = LaunchConfiguration("delto_ip")
    delto_port = LaunchConfiguration("delto_port")
    p_gain = LaunchConfiguration("p_gain")
    d_gain = LaunchConfiguration("d_gain")

    # xacro 실행 (필요한 모든 arg 전달)
    xacro_cmd = Command([
        FindExecutable(name="xacro"), " ",
        PathJoinSubstitution([
            FindPackageShare("delto_3f_driver"),
            "urdf", "delto_3f_driver.xacro",
        ]),
        " ",
        "delto_ip:=",   delto_ip,   " ",
        "delto_port:=", delto_port, " ",
        "p_gain:=",     p_gain,     " ",
        "d_gain:=",     d_gain,
    ])

    robot_description = {
        "robot_description": ParameterValue(xacro_cmd, value_type=str)}

    robot_controllers = PathJoinSubstitution([
        FindPackageShare("delto_3f_driver"),
        "cfg", "delto_3f_driver.yaml",
    ])

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, robot_controllers],
        output="screen",
    )

    robot_state_pub_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[robot_description],
        output="screen",
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
        output="screen",
    )

    delto_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["delto_3f_controller"],
        output="screen",
    )

    return LaunchDescription([
        *declared_arguments,
        control_node,
        robot_state_pub_node,
        joint_state_broadcaster_spawner,
        delto_controller_spawner,
    ])
