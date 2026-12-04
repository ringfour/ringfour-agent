---
title: Select SLAM and navigation plugins
description: Configure the Agent to use SLAM Toolbox, RTAB-Map, Nav2, or a separately installed integration.
---

The Agent selects algorithm plugins at startup from the robot profile. The robot's ROS 2 stack provides the nodes, topics, services, and actions that the selected plugins use. Install any required ROS interfaces in the Agent's environment and run the backend nodes on a ROS graph the Agent can reach.

## Select a backend

This example shows a profile for a base that uses SLAM Toolbox and Nav2. Replace its frame IDs, topics, and endpoints with the ones your robot uses.

```yaml profile
name: example-base
model: Example mobile base
protocol: 1
frames: {map: map, odom: odom, base: base_link}
slam:
  backend: slam_toolbox
  map_topic: /map
  config:
    namespace: /slam_toolbox
mobility:
  locomotion: omni
  cmd_vel: /cmd_vel
  odom_topic: /odom
  navigation:
    backend: nav2
    config:
      navigate_to_pose: /navigate_to_pose
```

| Backend | Configuration and dependencies |
| --- | --- |
| `slam_toolbox` | Default backend when `slam` is present. The plugin uses SLAM Toolbox ROS service definitions. `config.namespace` defaults to `/slam_toolbox` and `config.timeout` defaults to 20 seconds. |
| `rtabmap` | Uses the standard ROS 2 `std_srvs/srv/Empty` and `rcl_interfaces/srv/GetParameters` interfaces. `config.namespace` defaults to `/rtabmap` and `config.timeout` defaults to 5 seconds. |
| `nav2` | Default backend when `mobility.navigation` is present. The plugin uses Nav2 ROS action and service definitions. `config.navigate_to_pose` defaults to `/navigate_to_pose`. `config.clear_costmaps` defaults to the standard global and local clear-entirely services. |

`slam.map_topic` names the `nav_msgs/msg/OccupancyGrid` topic read by the Agent. It defaults to `/map`. `slam.map_dir` defaults to `~/.ringfour/maps` and holds the Agent's saved-map records and associated files. Omit `slam` if the profile has no SLAM capability.

The legacy field `mobility.nav2_navigate_to_pose` selects Nav2 and sets its action endpoint. When both forms are present, they must select Nav2 and agree on the endpoint. Omit both selectors to run without a navigation plugin.

The standard Agent image installs the SLAM Toolbox and Nav2 interface packages. When building the image for a custom deployment, set `WITH_SLAM_TOOLBOX=false` or `WITH_NAV2=false` to omit the corresponding packages.

## SLAM operations

SLAM Toolbox supports named map save, load and deletion, localization, relocalization, and graph preservation. It can read existing SLAM Toolbox maps that predate plugin manifests.

RTAB-Map can keep an already-running mapping session active, pause it, and resume it. It reports the backend's observed mode without a saved-map identity. Named map operations, localization requests, `preserve_graph: true`, and localization waits return `CapabilityNotSupported`. Restarting mapping from a localization session is also unsupported. The ROS backup service uses a fixed filename, and the load service does not confirm the requested database was opened.

## Install a third-party plugin

The Agent discovers installed Python entry points in `ringfour_agent.slam` and `ringfour_agent.navigation`. Use a unique identifier as the entry point name and as the class's `identifier`. The current interfaces use version `1`. Implement the relevant base class from `ringfour_agent.plugins.interfaces.slam` or `ringfour_agent.plugins.interfaces.navigation`.

This minimal SLAM example publishes a plugin with no supported SLAM operations. It illustrates the lifecycle without requiring a ROS backend.

```python
# example_slam.py
from ringfour_agent.plugins.interfaces.slam import SlamPlugin


class ExampleSlam(SlamPlugin):
    identifier = "example_slam"
    interface_version = 1

    @classmethod
    def validate_config(cls, config):
        if config:
            raise ValueError("example_slam accepts no configuration")
        return config

    def initialize(self, runtime, config):
        pass

    def ready(self):
        return False

    def close(self):
        pass
```

Register the class in the plugin distribution's `pyproject.toml`.

```toml
[project.entry-points."ringfour_agent.slam"]
example_slam = "example_slam:ExampleSlam"
```

Install the distribution in the same Python environment as the Agent, set `slam.backend: example_slam`, and restart the Agent. Plugins are trusted Python code installed by the robot integrator. The Agent imports selected implementations, validates their configuration, and initializes them with the ROS runtime. Release created resources in `close()`, including after partial initialization.

## Verify the integration

Profile validation checks the schema. Agent startup checks plugin discovery, interface version, and plugin-specific configuration. Test backend readiness, supported operations, and failure handling against the running ROS graph.

Plugins report backend outcomes. The Agent retains motion admission, cancellation policy, and independent stopping and arrival checks based on measured odometry and TF. These software checks depend on valid, fresh measurements. Commission the robot's physical safety systems separately.

When using Nav2, check that its goal checker's position and yaw tolerances fit within the Agent's arrival tolerances. The Agent defaults to 0.1 m and 0.1 rad and checks the full pose. If Nav2 reports success outside the Agent's limits, the Agent reports `CompletionUnverified`.
