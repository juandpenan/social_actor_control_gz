from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    world_name_arg = DeclareLaunchArgument(
        'world_name',
        default_value='restaurant_patio',
        description='Name of the Gazebo world.'
    )

    actor_control_bridge = Node(
        package='social_actor_control_gz',
        executable='actor_control_bridge_node',
        name='actor_control_bridge',
        output='screen',
        parameters=[{
            'world_name': LaunchConfiguration('world_name')
        }]
    )

    return LaunchDescription([
        world_name_arg,
        actor_control_bridge,
    ])
