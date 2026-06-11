import os

from ament_index_python.packages import get_package_prefix
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.actions import SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('social_actor_control_gz')
    pkg_prefix = get_package_prefix('social_actor_control_gz')
    world = os.path.join(pkg_share, 'worlds', 'actor_control_demo.sdf')
    plugin_path = os.path.join(pkg_prefix, 'lib')

    gz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r ', world]}.items())

    bridge_args = [
        '/world/actor_control_demo/actors/demo_guest/start'
        '@ros_gz_interfaces/srv/ControlWorld'
        '@gz.msgs.WorldControl@gz.msgs.Boolean',
        '/world/actor_control_demo/actors/demo_guest/stop'
        '@ros_gz_interfaces/srv/ControlWorld'
        '@gz.msgs.WorldControl@gz.msgs.Boolean',
        '/world/actor_control_demo/actors/demo_guest/reset'
        '@ros_gz_interfaces/srv/ControlWorld'
        '@gz.msgs.WorldControl@gz.msgs.Boolean',
    ]

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='actor_control_bridge',
        output='screen',
        arguments=bridge_args)

    return LaunchDescription([
        SetEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH', plugin_path),
        gz_launch,
        bridge,
    ])
