# Social Actor Control for Gazebo

This package provides a Gz Sim system plugin for experiments where simulated
people stay still until a robot-side behavior explicitly starts them. It is
intended for social-navigation and task-execution benchmarks where humans are
part of the scene but should be controlled deterministically.

## What It Does

- Caches SDF actors once during plugin configuration.
- Keeps actors static by default.
- Starts, stops, and resets named actors through Gazebo Transport services.
- Uses SDF actor trajectories and `gz::sim::Actor::SetTrajectoryPose`.
- Keeps the Gazebo plugin ROS-free.
- Provides stock `ros_gz_bridge` compatibility through per-actor services that
  use `ros_gz_interfaces/srv/ControlWorld`.

The clean long-term interface is
`social_actor_control_interfaces/srv/ActorCommand`, but the installed
`ros_gz_bridge` does not support custom service conversions as a plugin. For
now, the working ROS 2 bridge path uses service names to encode actor and
command.

## SDF Usage

Load the plugin once at world scope:

```xml
<plugin
  filename="libsocial_actor_control_system.so"
  name="social_actor_control_gz::ActorControlSystem">
  <autostart>false</autostart>
</plugin>
```

Actors should define a normal SDF `<script>` trajectory with
`<auto_start>false</auto_start>`:

```xml
<actor name="demo_guest">
  <skin>
    <filename>https://fuel.gazebosim.org/1.0/Mingfei/models/actor/tip/files/meshes/walk.dae</filename>
    <scale>1.0</scale>
  </skin>
  <animation name="walk">
    <filename>https://fuel.gazebosim.org/1.0/Mingfei/models/actor/tip/files/meshes/walk.dae</filename>
    <interpolate_x>true</interpolate_x>
  </animation>
  <script>
    <loop>true</loop>
    <delay_start>0.0</delay_start>
    <auto_start>false</auto_start>
    <trajectory id="0" type="walk">
      <waypoint>
        <time>0.0</time>
        <pose>0 0 1.0 0 0 0</pose>
      </waypoint>
      <waypoint>
        <time>3.0</time>
        <pose>2 0 1.0 0 0 0</pose>
      </waypoint>
    </trajectory>
  </script>
</actor>
```

## ROS 2 Control Through Stock `ros_gz_bridge`

For an actor named `demo_guest` in world `actor_control_demo`, bridge the
stock-compatible services:

```bash
ros2 run ros_gz_bridge parameter_bridge \
  /world/actor_control_demo/actors/demo_guest/start@ros_gz_interfaces/srv/ControlWorld@gz.msgs.WorldControl@gz.msgs.Boolean \
  /world/actor_control_demo/actors/demo_guest/stop@ros_gz_interfaces/srv/ControlWorld@gz.msgs.WorldControl@gz.msgs.Boolean \
  /world/actor_control_demo/actors/demo_guest/reset@ros_gz_interfaces/srv/ControlWorld@gz.msgs.WorldControl@gz.msgs.Boolean
```

Then call:

```bash
ros2 service call /world/actor_control_demo/actors/demo_guest/start \
  ros_gz_interfaces/srv/ControlWorld "{world_control: {pause: false}}"

ros2 service call /world/actor_control_demo/actors/demo_guest/stop \
  ros_gz_interfaces/srv/ControlWorld "{world_control: {pause: false}}"

ros2 service call /world/actor_control_demo/actors/demo_guest/reset \
  ros_gz_interfaces/srv/ControlWorld "{world_control: {pause: false}}"
```

The request body is ignored by the plugin; only the service name matters. The
response `success` is true when the command was accepted.

## Gazebo Pose Debug Topic

The plugin publishes actor poses read back from Gazebo's entity component
manager on:

```text
/world/<world_name>/actor_control/pose
```

For the restaurant actor:

```bash
gz topic -e -t /world/restaurant_patio/actor_control/pose
```

If this pose changes after `start` but the GUI actor still looks static, the
controller is running and the remaining issue is visual actor rendering or the
actor asset.

The same check can be automated from the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 src/social_actor_control_gz/test/test_actor_motion_smoke.py \
  --world src/thirdparty/br2_gazebo_worlds/worlds/restaurant_patio.world \
  --plugin-path build/social_actor_control_gz \
  --world-name restaurant_patio \
  --actor restaurant_walking_guest
```

## Gazebo JSON Service

The plugin also exposes a generic Gazebo Transport service:

```text
/world/<world_name>/actor_control
```

Request and response type are both `gz.msgs.StringMsg`. Request payload:

```json
{"actor_name":"demo_guest","command":"start"}
```

Commands may be `start`, `stop`, or `reset`.

## Demo

```bash
colcon build --symlink-install --packages-select \
  social_actor_control_interfaces social_actor_control_gz
source install/setup.bash
ros2 launch social_actor_control_gz actor_control_demo.launch.py
```

Then call the ROS services shown above.

## Performance Guidelines

- Actor entities and trajectories are cached at configuration time.
- Entity scans are not performed every tick.
- Service callbacks enqueue commands and return quickly.
- Commands are applied from `PreUpdate`.
- Only active actors update their trajectory each tick.
- JSON parsing happens only in the generic service callback, never in the hot
  update loop.

## Tests

Run:

```bash
colcon test --packages-select social_actor_control_gz
colcon test-result --verbose
```

Current tests cover trajectory interpolation and command parsing. Headless
Gazebo and ROS bridge integration tests should be added once the restaurant
world actor positions are stable.

## Animation Quality Roadmap

V1 intentionally uses whatever animation the actor SDF provides. For more
natural people, the next step is to replace the old `walk.dae` asset with
license-safe actor meshes and idle/walk animations, then add:

- idle animation when actors are stopped,
- smooth idle/walk transitions,
- small walking speed variations,
- random animation phase offsets,
- standing and seated variants for restaurant scenarios.

## Troubleshooting

- If Gazebo cannot load the plugin, rebuild and source the workspace:
  `source install/setup.bash`. The package installs an environment hook for
  `GZ_SIM_SYSTEM_PLUGIN_PATH`.
- If the ROS service is missing, check that `parameter_bridge` was launched
  with the exact actor name and world name.
- If the service returns `success: false`, the actor name is unknown or the
  actor has no SDF trajectory.
- If the actor moves before a service call, make sure its SDF script has
  `<auto_start>false</auto_start>`.
