from launch import LaunchDescription
from launch.actions import RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessStart
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Paths
    pkg_path = get_package_share_directory('ros2_control_demo_example_7')
    urdf_file = os.path.join(pkg_path, 'urdf', 'armold_urdf.urdf')
    controller_config = os.path.join(pkg_path, 'bringup', 'config', 'r6bot_controller.yaml')

    # Read URDF
    with open(urdf_file, 'r') as infp:
        robot_description_content = infp.read()

    # 1. Robot State Publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_content}]
    )

    # 2. Controller Manager (ros2_control node with hardware interface)
    controller_manager = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[{'robot_description': robot_description_content}, controller_config],
        output='screen',
    )

    # Delay controller manager start (optional, ensures publisher is up)
    delayed_controller_manager = TimerAction(
        period=3.0,
        actions=[controller_manager]
    )

    # 3. Controller Spawners
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen',
    )

    arm_group_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_group_controller'],
        output='screen',
    )

    hand_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['hand_controller'],
        output='screen',
    )

    # Ensure controllers load after controller_manager starts
    delayed_joint_state_broadcaster_spawner = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=controller_manager,
            on_start=[joint_state_broadcaster_spawner]
        )
    )

    delayed_arm_and_hand_spawner = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=controller_manager,
            on_start=[arm_group_controller_spawner, hand_controller_spawner]
        )
    )

    return LaunchDescription([
        robot_state_publisher_node,
        delayed_controller_manager,
        delayed_joint_state_broadcaster_spawner,
        delayed_arm_and_hand_spawner,
    ])

