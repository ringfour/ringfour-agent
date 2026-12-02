---
title: Validate a robot profile
description: Check the release schema, ROS mappings, and live observations in that order.
---

## Check the YAML against the released schema

With the matching Agent package installed, load the file in Python. This invokes the same profile parser the Agent uses at startup and prints the declared capabilities and instances. The check does not connect to ROS or command a robot.

```python
from ringfour_agent.profile import load_profile

profile = load_profile("profile.yaml")
print(profile.info.name, profile.info.version)
print(profile.info.capabilities)
print(profile.instances)
```

The parser checks required fields, the protocol version, and model validators. Unknown top-level fields are rejected. Some nested sections accept extension fields, so a successful parse is not proof that every nested key is used. Compare the fields with the [profile reference](./profile-reference.md).

## Check the Base101 simulator profile

The [Base101 simulator profile](https://github.com/robocore-labs/base101/blob/1f1a4004ac7dfb2257b8ce7a6e40fa4a9a795ece/profiles/base101.yaml) is the configuration mounted by Ringfour Virtual at commit `5aa636a`. Run the check above with that file. The Agent reports the named camera `base` from the `cameras` mapping. A connected SDK client can look up `robot.cameras["base"]`.

This check verifies the declared capability and camera name. Run the SDK's [camera observation example](https://ringfour.eu/docs/sdk/observations/) against the simulator to check that the stream supplies frames. Base101 uses a separate hardware profile for its physical ROS topic mappings.

## Check the running ROS graph and SDK observations

1. Compare topic names and message types against the deployment. Inspect the TF frames and live robot description used by the profile.
2. Check the Agent reports the expected capabilities and named instances. Read one real measurement from each interface the App requires.
3. Check source timestamps, units, and frame IDs. Keep missing or stale feedback visible in your integration check.
4. For a profile that grants motion, use your deployment's reviewed commissioning procedure to verify controller ownership, feedback, arrival, and stopping separately.

Record the profile version, robot configuration, ROS setup, and validation environment when reporting compatibility. A passing simulator test applies to the tested simulator configuration. Track physical hardware validation separately.
