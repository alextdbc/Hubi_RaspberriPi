from launch import LaunchDescription
from launch.actions import ExecuteProcess, SetEnvironmentVariable
from launch_ros.actions import Node
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
import os

def generate_launch_description():

    desc_pkg = FindPackageShare("hubi_robot_description")
    bringup_pkg = FindPackageShare("hubi_robot_bringup")

    # Pfad zur Xacro-Datei
    robot_description_path = PathJoinSubstitution([desc_pkg, "urdf", "hubi_robot.urdf.xacro"])

    # Xacro verarbeiten
    robot_desc = Command([
        "xacro ",
        robot_description_path
    ])

    params = {"robot_description": robot_desc, "use_sim_time": True}

    # 1. Robot State Publisher
    robot_state_pub = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[params],
        output="screen"
    )

    # 2. Gazebo Sim (mit -r für automatischen Start)
    gazebo = ExecuteProcess(
        cmd=["gz", "sim", "-r", "empty.sdf"],
        output="screen"
    )

    # 3. Roboter in Gazebo spawnen
    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-topic", "robot_description", "-name", "hubi"],
        output="screen"
    )

    # 4. Joint State Broadcaster Spawner
    load_jsb = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
        output="screen",
    )

    # 5. Diff Drive Controller Spawner
    load_dd = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["diff_drive_controller"],
        output="screen",
    )

    # 6. Bridge für die Uhrzeit (löst das "No clock received" Problem)
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen'
    )

    # --- Umgebungsvariablen ---

    # Erklärt Gazebo, wo die Plugins (wie gz_ros2_control) liegen
    gz_plugin_path = SetEnvironmentVariable(
        name='GZ_SIM_SYSTEM_PLUGIN_PATH',
        value='/opt/ros/jazzy/lib'
    )

    # Erklärt Gazebo, wo die Meshes liegen (für model:// URIs)
    gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=PathJoinSubstitution([
            FindPackageShare('hubi_robot_description'),
            '..'
        ])
    )

    return LaunchDescription([
        gz_plugin_path,
        gz_resource_path,
        gazebo,
        robot_state_pub,
        spawn,
        bridge,
        load_jsb,
        load_dd,
    ])