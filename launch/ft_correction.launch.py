from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


# The F/T sensor is mounted at ``ur5e_tool0``.  ``gripper_tcp`` is the point
# at which downstream users receive the corrected wrench.
SENSOR_FRAME = 'ur5e_tool0'
TCP_FRAME = 'gripper_tcp'
TCP_OFFSET_Z_METERS = '0.174'


def generate_launch_description():
    parameters_file = PathJoinSubstitution([
        FindPackageShare('ft_correction'), 'config', 'ft_correction.yaml',
    ])

    return LaunchDescription([
        Node(
            package='ft_correction',
            executable='ft_correction_node',
            name='ft_correction',
            output='screen',
            parameters=[parameters_file],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='gripper_tcp_publisher',
            output='screen',
            arguments=[
                '--x', '0', '--y', '0', '--z', TCP_OFFSET_Z_METERS,
                '--roll', '0', '--pitch', '0', '--yaw', '0',
                '--frame-id', SENSOR_FRAME,
                '--child-frame-id', TCP_FRAME,
            ],
        ),
    ])
