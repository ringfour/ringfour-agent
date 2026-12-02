---
title: Map cameras and telemetry
description: Bind read-only ROS topics to named cameras, lidar, IMU, and scalar sensor readings.
---

## Map the streams a camera provides

This example adds a named camera and a 2D lidar to a fictional inspection robot. Substitute actual ROS topics and frame IDs.

```yaml profile
name: inspection-cart
model: Inspection cart
version: "1"
protocol: 1
frames:
  map: map
  odom: odom
  base: base_link
cameras:
  inspection:
    rgb: /inspection/color/image_raw
    depth: /inspection/depth/image_raw
    info: /inspection/color/camera_info
    frame: inspection_optical_frame
    optical: true
lidar:
  scan: /scan
```

The key `inspection` is the name an App uses to select the camera. The Agent subscribes to `sensor_msgs/msg/Image` for `rgb` and `depth`, and `sensor_msgs/msg/CameraInfo` for `info`. The `lidar.scan` topic must publish `sensor_msgs/msg/LaserScan`. Check the live topic types as part of [profile validation](./validate-a-profile.md).

Include `depth` only when your stack supplies it. A color-only camera can still expose color frames. Depth geometry also needs appropriate intrinsics, timestamps, and TF. Set `optical: true` only when the configured frame uses ROS optical axes. If `frame` is omitted, the Agent uses the camera-info header's frame ID for this mapping.

Keep timestamps meaningful. `sync_tolerance` sets the allowed color and depth timestamp difference in seconds. Omit it to use the Agent default of 0.05 seconds. `max_stream_fps` caps the requested stream rate and defaults to 15 frames per second. `frame_ttl` controls how long a capture handle remains usable for a geometry query and defaults to 30 seconds. The `cloud` field is accepted by the schema. This release's camera cloud path derives points from depth.

## Choose a mapping for other telemetry

| Section | What to map |
|---|---|
| `imu` | `topic` for IMU data and optional `mag_topic` for a magnetometer. |
| `range_sensors` | Named entries with a `topic` and an optional `role` of `cliff`, `bumper`, or `proximity`. |
| `status` | Optional `battery` and `diagnostics` topics. |
| `environment` | Optional `temperature`, `pressure`, and `illuminance` topics. |
| `sensors` | Named groups of scalar signals. Each signal specifies its `topic`, and can declare a ROS `type`, a dotted `field`, and reported `units`. |

For a vendor signal, `units` describes what ROS publishes. It does not convert the reading. Source freshness needs a timestamp from the sensor or adapter. A recent receipt alone does not establish that the source value is fresh.
