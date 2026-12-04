---
title: Ringfour robot profiles
description: Map a robot's ROS 2 interfaces to the capabilities applications can discover and use.
---

A robot profile is a YAML file that names the frames, topic names, cameras, controllers, and other interfaces an existing ROS 2 stack provides. The Ringfour Agent reads that file and advertises the mapped capabilities to SDK applications.

A camera bolted to a robot, for example, becomes an SDK camera when the profile names its stream and the ROS graph actually publishes usable frames. A profile declares an interface. Readiness depends on the running robot.

## Start here

1. [Write a minimal profile](./write-a-profile.md).
2. [Map cameras and telemetry](./sensing.md).
3. [Describe a mobile base or joint group](./mobility-and-groups.md).
4. [Select SLAM and navigation plugins](./algorithm-plugins.md).
5. [Validate the profile before using it](./validate-a-profile.md).

Use the [profile reference](./profile-reference.md) for the fields and machine-readable schema from the released Agent wheel.
