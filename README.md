# social_actor_control_gz

Gazebo Sim actor-control package for social-robot experiments. Actors remain
static by default and can be started, stopped, or reset by name.

## Packages

- `social_actor_control_gz`: Gazebo system plugin plus ROS 2 bridge node.
- `social_actor_control_interfaces`: `ActorCommand` service definition.

## Build

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select \
  social_actor_control_interfaces social_actor_control_gz
source install/setup.bash
```

## World Usage

Load the plugin once at world scope:

```xml
<plugin
  filename="libsocial_actor_control_system.so"
  name="social_actor_control_gz::ActorControlSystem">
  <autostart>false</autostart>
</plugin>
```

Actors should use normal SDF `<script>` trajectories with:

```xml
<auto_start>false</auto_start>
```

## ROS 2 Service

Launch the bridge node:

```bash
ros2 run social_actor_control_gz actor_control_bridge_node \
  --ros-args -p world_name:=restaurant_patio
```

Call it:

```bash
ros2 service call /actor_control social_actor_control_interfaces/srv/ActorCommand \
  "{actor_name: guest_walker, command: 1}"   # START
ros2 service call /actor_control social_actor_control_interfaces/srv/ActorCommand \
  "{actor_name: guest_walker, command: 2}"   # STOP
ros2 service call /actor_control social_actor_control_interfaces/srv/ActorCommand \
  "{actor_name: guest_walker, command: 3}"   # RESET
```

## Gazebo Debug

Actor poses are published on:

```text
/world/<world_name>/actor_control/pose
```

Check motion with:

```bash
gz topic -e -t /world/restaurant_patio/actor_control/pose
```

## Tests

```bash
colcon test --packages-select social_actor_control_gz
colcon test-result --verbose
```

The C++ tests cover command parsing and trajectory interpolation. The smoke
test checks that a Gazebo actor pose changes after `START`.
