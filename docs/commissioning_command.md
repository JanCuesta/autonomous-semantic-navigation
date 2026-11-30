# Pi commissioning command

Run from the laptop checkout of this branch, connected to the robot network.

```bash
python3 scripts/commission_turtlebot4.py --recover-discovery
```

The command uploads the checked-out `asn_safety` package to a new Pi workspace
under `/tmp/asn-commission.*`, builds it with colcon, sources the overlay,
explicitly enables the discovery super client, and (after operator
authorization) restarts only `discovery.service`. A persistent local ROS
observer checks expected stock endpoints and receives wheel, scan and odometry
samples. It stops on missing evidence. Without `--recover-discovery` it
does not restart discovery. The printed workspace path is the reviewed
overlay to use in the existing acceptance runbook.

After completing the stationary shadow acceptance in
[lab_onboard_safety_acceptance.md](lab_onboard_safety_acceptance.md),
stopping the separate shadow launch, and positively establishing no outstanding
goals, run:

```bash
python3 scripts/commission_turtlebot4.py --shadow-profile
```

This builds a new overlay and repeats the stock preflight, then requires
operator confirmation before stopping the stock bringup and launching the
replacement profile **in shadow mode only**. It checks that:

- the public stamped motor input has the expected bridge subscriber and no publisher;
- the bridge is not subscribed to the unstamped motor input;
- joystick output is parked;
- there is one gate and heartbeat node;
- the gate is faulted/unarmed, owns the shadow output, and observed shadow
  messages are zero;
- wheel, scan and odometry samples are received.

The replacement launch remains in the foreground SSH session; its output is
saved to `shadow_bringup.log` in the printed workspace. Ctrl+C requests
shutdown of its process group. The wrapper never automatically restores the
stock service. Verify the replacement is fully stopped before restoring the
stock service as described in the acceptance runbook; never run both together.

These checks are preflight observations, not proof of exclusive access on the
private Create 3 graph, physical E-stop or watchdog performance, timestamp
freshness, or mission/action idleness. The wrapper never publishes a velocity,
arms a gate, releases an E-stop, or routes the gate to the motors. Use the
existing runbook for physical acceptance and the separately reviewed motor
route; do not treat a successful preflight as authorization to move.

The gate source currently defaults its custom emergency-stop Boolean to false
before receiving any message. Do not interpret that value as physical E-stop
feedback. Confirm real independent stopping, wheel telemetry, and the actual
stop-state integration before motor commissioning.
