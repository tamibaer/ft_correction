from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    parent_frame_arg = DeclareLaunchArgument('parent_frame', default_value='ur5e_tool0')
    child_frame_arg = DeclareLaunchArgument('child_frame', default_value='gripper_tcp')
    tcp_offset_z_arg = DeclareLaunchArgument('tcp_offset_z', default_value='0.174')

    ft_correction_node = Node(
        package='ft_correction',
        executable='ft_correction_node',
        name='ft_correction',
        output='screen',
        parameters=[{
            'input_topic': '/force_torque_sensor_broadcaster/wrench_filtered',
            'output_topic': '/ft_correction/wrench_corrected',
        }],
    )

    tcp_frame_publisher = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tcp_frame_publisher',
        output='screen',
        arguments=[
            '--x', '0', '--y', '0', '--z', LaunchConfiguration('tcp_offset_z'),
            '--roll', '0', '--pitch', '0', '--yaw', '0',
            '--frame-id', LaunchConfiguration('parent_frame'),
            '--child-frame-id', LaunchConfiguration('child_frame'),
        ],
    )

    return LaunchDescription([
        parent_frame_arg,
        child_frame_arg,
        tcp_offset_z_arg,
        ft_correction_node,
        tcp_frame_publisher,
    ])
