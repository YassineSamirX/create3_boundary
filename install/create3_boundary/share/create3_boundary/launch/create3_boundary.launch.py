from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_keyboard = DeclareLaunchArgument(
        'use_keyboard',
        default_value='false',
        description='Start the keyboard listener in the same launch file.',
    )

    odom_topic = DeclareLaunchArgument(
        'odom_topic',
        default_value='/odom',
        description='Odometry topic used by the Create3 boundary follower.',
    )

    scan_topic = DeclareLaunchArgument(
        'scan_topic',
        default_value='/scan',
        description='LaserScan topic used for boundary following.',
    )

    cmd_vel_topic = DeclareLaunchArgument(
        'cmd_vel_topic',
        default_value='/cmd_vel',
        description='Velocity command topic.',
    )

    exploration_duration = DeclareLaunchArgument(
        'exploration_duration',
        default_value='60.0',
        description='How long the robot explores before returning to the start pose.',
    )

    boundary_follower = Node(
        package='create3_boundary',
        executable='boundary_follower',
        name='create3_boundary_follower',
        output='screen',
        parameters=[{
            'odom_topic': LaunchConfiguration('odom_topic'),
            'scan_topic': LaunchConfiguration('scan_topic'),
            'cmd_vel_topic': LaunchConfiguration('cmd_vel_topic'),
            'exploration_duration': LaunchConfiguration('exploration_duration'),
        }],
    )

    keyboard_listener = Node(
        package='create3_boundary',
        executable='keyboard_listener',
        name='create3_keyboard_listener',
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_keyboard')),
    )

    return LaunchDescription([
        use_keyboard,
        odom_topic,
        scan_topic,
        cmd_vel_topic,
        exploration_duration,
        boundary_follower,
        keyboard_listener,
    ])
