from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    bridge_args = [
        '/world/restaurant_patio/actors/restaurant_walking_guest/start'
        '@ros_gz_interfaces/srv/ControlWorld'
        '@gz.msgs.WorldControl@gz.msgs.Boolean',
        '/world/restaurant_patio/actors/restaurant_walking_guest/stop'
        '@ros_gz_interfaces/srv/ControlWorld'
        '@gz.msgs.WorldControl@gz.msgs.Boolean',
        '/world/restaurant_patio/actors/restaurant_walking_guest/reset'
        '@ros_gz_interfaces/srv/ControlWorld'
        '@gz.msgs.WorldControl@gz.msgs.Boolean',
    ]

    return LaunchDescription([
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='restaurant_actor_control_bridge',
            output='screen',
            arguments=bridge_args),
    ])
