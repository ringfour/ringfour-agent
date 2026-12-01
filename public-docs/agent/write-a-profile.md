---
title: Write a robot profile
description: Start with identity and TF frames, then add only the ROS interfaces your robot provides.
---

Start with the names your ROS 2 stack already publishes. Choose a stable profile `name`, a descriptive `model`, and a quoted `version` you can change when modifying the interface. Use the protocol number described by the release you're integrating.

## Start with the minimum

The example names the TF frames of a fictional bench robot. Replace them with the actual frame IDs before using it with your ROS stack.

```yaml profile
name: bench-robot
model: Bench robot
version: "1"
protocol: 1
frames:
  map: map
  odom: odom
  base: base_link
```

The `map`, `odom`, and `base` entries resolve the SDK aliases `@map`, `@odom`, and `@base`. Declaring them doesn't create TF transforms. Check whether each transform the App needs is present and fresh.

## Add the interfaces you want Apps to use

Start with sensing. Give each named camera or group a stable key that applications can discover. Leave optional sections out until you have a real mapping. Presence of a supported section contributes to the profile's advertised capabilities.

Use `joint_states` only if you need to change the default joint feedback topic, `/joint_states`. A group that uses a namespaced robot description can set `description_topic`. The Agent reads the live description from ROS. A URDF file path in the profile is rejected.

Keep device-specific names in YAML so an App can use the same capability interface across compatible profiles.
