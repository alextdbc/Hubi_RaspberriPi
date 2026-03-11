import os
from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    # --- 1. Pfade zu deinen Paketen ---
    pkg_description = FindPackageShare("hubi_robot_description")
    pkg_bringup = FindPackageShare("hubi_robot_bringup")
    
    # --- 2. URDF/Xacro laden (WICHTIG: is_sim:=false) ---
    # Dadurch lädt ROS dein neues C++ Hardware-Interface anstelle des Gazebo-Plugins
    robot_description_content = Command([
        PathJoinSubstitution([FindExecutable(name="xacro")]),
        " ",
        PathJoinSubstitution([pkg_description, "urdf", "hubi_robot.urdf.xacro"]),
        " is_sim:=false", 
    ])
    robot_description = {"robot_description": robot_description_content}

    # --- 3. Pfad zur Controller-Konfiguration (YAML) ---
    robot_controllers = PathJoinSubstitution([pkg_bringup, "config", "hubi_controllers.yaml"])

    # --- 4. Nodes definieren ---
    
    # Der Robot State Publisher (veröffentlicht das TF / die Gelenke)
    robot_state_pub_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[robot_description],
    )

    # Der Controller Manager (Unser Brücken-Node zur Hardware)
    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, robot_controllers],
        output="both",
    )

    # Spawner für den Joint State Broadcaster (Liest die Ticks)
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    # Spawner für den Diff Drive Controller (Berechnet die Kinematik)
    diff_drive_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["diff_drive_controller", "--controller-manager", "/controller_manager"],
    )

    # --- 5. Start-Reihenfolge erzwingen (Events) ---
    # Wir wollen die Controller erst spawnen, wenn der Manager komplett gestartet ist
    delay_joint_state_broadcaster = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=control_node,
            on_start=[joint_state_broadcaster_spawner],
        )
    )

    delay_diff_drive = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=control_node,
            on_start=[diff_drive_spawner],
        )
    )

    # --- 6. Alles zusammenfügen ---
    return LaunchDescription([
        robot_state_pub_node,
        control_node,
        delay_joint_state_broadcaster,
        delay_diff_drive,
    ])