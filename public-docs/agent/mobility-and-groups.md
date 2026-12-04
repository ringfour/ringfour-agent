---
title: Map mobility and joint groups
description: Describe the base and joint groups with the ROS interfaces and feedback policies they require.
---

## Map the base

`mobility.locomotion` is one of `differential`, `omni`, or `legged`. Map `odom_topic` to measured odometry. Where the robot supports the operation, `cmd_vel` names its command topic. Set `cmd_vel_stamped` according to the receiving controller's message type. It defaults to `true`.

Select a navigation plugin through `mobility.navigation`. Existing profiles can continue to use `mobility.nav2_navigate_to_pose` to select Nav2 and specify its action endpoint. [Configure an algorithm plugin](./algorithm-plugins.md).

`max_linear` and `max_angular` are optional configured limits in metres per second and radians per second. Arrival tolerances have units of metres and radians. Choose values based on the robot's integration and measured behavior.

## Map an actuated group

Groups describe arms, pointing heads, and linear axes. Each group needs `kind` and `controllers.trajectory`. This schema example describes a fictional pan head. It declares its ROS mapping without a motion commissioning policy.

```yaml profile
name: bench-head
model: Bench pointing fixture
version: "1"
protocol: 1
frames:
  map: map
  odom: odom
  base: base_link
groups:
  head:
    kind: pointing
    pointing_frame: head_optical_frame
    controllers:
      trajectory: head_trajectory_controller
    joints: [head_pan_joint, head_tilt_joint]
```

Controller values are ROS controller names. A leading slash is accepted and stripped. If `joints` is left out, the Agent derives the group from controller claims. When you list the joints explicitly, use the actual joint names in kinematic order. Use `pointing_frame` only for `pointing` groups, where it is required.

For arm kinematics, use a `tip` frame in the live description and review the supported Cartesian degrees of freedom. If supplied, `dof_mask` is six zero-or-one flags in `x, y, z, rx, ry, rz` order. A tool requires both `controllers.tool` and a matching `tool` section.

## Review feedback and stopping separately

The Agent uses fresh feedback and configured tolerances to establish arrival and measured rest. `safety.stop_verification` describes the shared measured-rest policy, and a group can override it. Angular and linear velocity thresholds have different units. Review the applicable threshold, dwell, and timeout on the actual integration. A valid profile file alone does not demonstrate that a robot can start, arrive, or stop as expected.
