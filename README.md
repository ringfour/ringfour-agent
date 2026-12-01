# Ringfour agent

The ROS 2 bridge for the [Ringfour SDK](../ringfour-sdk). It preserves the A–C lifecycle, lease, reconciliation and recovery contracts. Robot specifics come from a reviewed profile.

Release builds obtain the exact SDK `1.0.0` wheel from its GitHub Release and
verify its SHA-256 before installation. The ROS image preserves the ROS supplied
NumPy ABI and installs that wheel without replacing NumPy. After publishing the
SDK release, supply its wheel checksum for a local Agent image build:

```sh
docker build --build-arg SDK_WHEEL_SHA256=<SDK wheel SHA-256> \
  -f docker/Dockerfile -t ringfour-agent:preview .
```

The Agent release workflow builds separate AMD64 and ARM64 images after its
package tests pass. Operators use their reviewed image digests for deployment.

## Integrator update

Studio's Agent version notice is informational. The robot owner or integrator
selects and deploys an Agent image; the Daemon does not replace it. For an
update, use the robot's existing maintenance gate and confirm the robot is
idle. Pin the reviewed Agent image by digest, retain the profile, ROS network
settings, state volume and audit records, and verify the Agent handshake and
capabilities before returning the robot to service. Roll back only when the
saved state is compatible with the earlier Agent.

For Python packaging: `uv build`. `ringfour-agent` and `ringfour-onboard` are the installed commands; running them requires the ROS 2 environment. The nested `src/ringfour_agent` package remains colcon-installable; the image installs its ROS console scripts `agent` and `onboard`.

Mount a reviewed profile at `/etc/ringfour/profile.yaml` and durable state at `/var/lib/ringfour`. Configure ROS discovery for your deployment explicitly. Never discard an old agent's journal/quarantine state during migration. See [migration notes](../ringfour-testing/MIGRATION.md).

If a legacy checkpoint recorded a missing startup description as a model
change, an authenticated local operator may request `safety.recover` for
`restart-model`. This new recovery case succeeds only when the old checkpoint
had a known model hash, the startup observation was missing (not different),
and the currently observed model exactly matches that hash. The Agent must be
idle and inhibited. It removes only that model quarantine; the inhibit and any
unclean-restart quarantine remain, and no physical stop is asserted. A genuine
model change or unavailable model still requires investigation.

Repository-local motion journal and handoff tests run during the Agent release. The broader robot acceptance environment remains in [ringfour-testing](../ringfour-testing). This build does not launch or modify a robot or the SaaS stack.


## Public robot profile documentation

The authored pages are in [public-docs/agent](public-docs/agent/index.md).
The tagged release workflow validates them against the built wheel and ships
`ringfour-agent-docs.tar.gz` alongside the package and `SHA256SUMS`.
The bundle includes generated reference material and a manifest identifying the
component version, release tag, and source commit.
