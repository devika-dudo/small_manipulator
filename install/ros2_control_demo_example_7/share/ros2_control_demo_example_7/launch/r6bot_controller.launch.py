from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch_ros.actions import Node
from launch.substitutions import Command
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Paths
    pkg_path = get_package_share_directory('ros2_control_demo_example_7')
    urdf_file = os.path.join(pkg_path, 'urdf', 'armold_urdf.urdf')
    controller_config = os.path.join(pkg_path, 'config', 'my_controllers.yaml')
    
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
    
    robot_description = robot_description_content
    
    # 2. Controller Manager
    controller_manager = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[{'robot_description': robot_description}, controller_config],
        output='screen',
    )
    
    # Add delay before starting controller manager
    delayed_controller_manager = TimerAction(period=3.0, actions=[controller_manager])
    
    # 3. Controller Spawners with proper sequencing
    
    # First: Joint State Broadcaster (always needed first)
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen',
    )
    
    # Second: Arm Controller (after joint state broadcaster)
    arm_group_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_group_controller', '--controller-manager', '/controller_manager'],
        output='screen',
    )
    
    # Third: Hand Controller (needs inactive→active transition)
    hand_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['hand_controller', '--controller-manager', '/controller_manager', '--inactive'],
        output='screen',
    )
    
    # Activate hand controller after it's loaded as inactive
    hand_controller_activator = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['hand_controller', '--controller-manager', '/controller_manager', '--activate'],
        output='screen',
    )
    
    # 4. Event Handlers for Proper Sequencing
    
    # Start joint_state_broadcaster after controller_manager is ready
    delayed_joint_state_broadcaster = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=controller_manager,
            on_start=[TimerAction(period=2.0, actions=[joint_state_broadcaster_spawner])]
        )
    )
    
    # Start arm controller after joint_state_broadcaster succeeds  
    delayed_arm_controller = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[TimerAction(period=1.0, actions=[arm_group_controller_spawner])]
        )
    )
    
    # Start hand controller (inactive) after arm controller succeeds
    delayed_hand_controller_inactive = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=arm_group_controller_spawner,
            on_exit=[TimerAction(period=1.0, actions=[hand_controller_spawner])]
        )
    )
    
    # Activate hand controller after it's loaded as inactive
    delayed_hand_controller_active = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=hand_controller_spawner,
            on_exit=[TimerAction(period=1.0, actions=[hand_controller_activator])]
        )
    )

    return LaunchDescription([
        # Robot Description Publisher
        robot_state_publisher_node,
        
        # Controller Manager (with delay)
        delayed_controller_manager,
        
        # Sequential Controller Loading
        delayed_joint_state_broadcaster,
        delayed_arm_controller, 
        delayed_hand_controller_inactive,
        delayed_hand_controller_active,
    ])
