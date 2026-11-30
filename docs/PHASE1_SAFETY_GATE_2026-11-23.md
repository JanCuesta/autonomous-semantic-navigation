# Phase 1 — onboard command gate and safe recovery

## Audit baseline

GitHub `main` was verified as `034c7865e1baf2e2f033421c4aaaad0dc59f1a66`.
That commit is an ancestor of the local `HEAD`, but the working tree has
independent staged, unstaged, deleted, and untracked work. Nothing was reset,
checked out, or overwritten. The local diff from the baseline includes the
hardware launch files, semantic nodes, RViz configuration, shell wrappers and
many uncommitted artifacts; this report describes the inspected local state,
not an assumption that it matches GitHub.

The hardware Nav2 profile uses `geometry_msgs/msg/TwistStamped` throughout:
controller, behaviour server, velocity smoother and collision monitor all set
`enable_stamped_cmd_vel: true`. Its current chain is:

```text
Nav2 /cmd_vel_nav -> velocity_smoother /cmd_vel_smoothed
  -> collision_monitor /nav2_validation_cmd_vel
```

`navigation_hardware.launch.py` rewrites collision monitor output to the
isolated `/nav2_validation_cmd_vel` by default. It does not currently reach
the Create 3. The hardware YAML retains the collision monitor (scan input,
one-second source timeout, and stop publication timeout), Nav2 costmaps, and
velocity smoother timeout. None were removed or weakened.

The semantic and C++ mission supervisors submit Nav2 actions but do not publish
velocity. The mapless experiment can publish `TwistStamped` (or `Twist`) only
to isolated `/mapless/cmd_vel` and is disabled by default. Historical
simulation configuration targets `/diff_drive_controller/cmd_vel`; it is not
the TurtleBot 4 command interface. The deployed emergency-stop script calls
the Create 3 E-stop service directly and verifies wheel disablement. Existing
target-loss behaviour requests Nav2 cancellation and remains unchanged.

The audit also found archived/direct-motion validation scripts under
`tests/Step6-7`, `tests/Step8`, `tests/validation/Step8`, and
`tests/validation/Step9`. They publish to `/diff_drive_controller/cmd_vel`
or, in one legacy TurtleBot-labelled script, plain `Twist` to `/cmd_vel`.
They are simulation/validation utilities, not deployment entry points, and
must not be run on the robot. They are outside the gate until they are either
retired or explicitly remapped to an isolated test graph.

## Command ownership

The production chain, after supervised acceptance, is:

```text
laptop Nav2 /cmd_vel_nav -> Pi smoother -> Pi collision_monitor
  -> /safety/cmd_vel_in -> Pi asn_safety gate
  -> /cmd_vel (Create 3 final ROS command interface)
```

`asn_safety/safety_gate` is the sole normal publisher to the final interface.
All other normal publishers, including teleop, are remapped to
`/safety/cmd_vel_in` or a dedicated mux whose *only* output is that topic.
The ROS graph alone cannot enforce publisher authorization: deployment must
also avoid launching another node configured for `/cmd_vel` and verify
`ros2 topic info /cmd_vel -v` reports only `safety_gate`. The Create 3 E-stop
service and physical stop remain intentionally independent, privileged paths.

The gate is initially `FAULT`, publishes a zero `TwistStamped` on every tick,
and latches a fault if command, lifecycle heartbeat, scan, or odometry becomes
stale, or if `/safety/emergency_stop` is true. It sends no saved command after
a failure. Recovery is two manual actions: `clear_fault` only accepts current
healthy inputs and enters `STANDBY`; `arm` then requires a fresh zero command.
It does not resume any mission or Nav2 goal. Cancel active goals and confirm
the base is stationary before arming.

`nav2_heartbeat_node` publishes the required heartbeat only while
`controller_server`, `velocity_smoother`, and `collision_monitor` all report
the lifecycle `ACTIVE` state. `/safety/health` reports the gate state, reason,
and each freshness result. The input/output, sensor topics, lifecycle nodes,
timeouts and rate are parameters.

## Teleoperation, E-stop, and expiry

Teleop is an untrusted command source: in the final graph it must be muxed or
remapped upstream of the gate and never publish directly to `/cmd_vel`.
Priority arbitration is not implemented in this change; do not run teleop and
Nav2 concurrently until a reviewed Pi-local mux is installed. The hardware
E-stop remains immediate and out-of-band. It must be used for imminent danger;
its release does not clear or arm the gate.

Create 3 command expiry is a lower independent layer. The gate publishes zero
when unhealthy but its timeouts are not a certified replacement for the Create
3 watchdog, braking-distance validation, collision monitor, or E-stop. The
actual Create 3 expiry duration and final topic type must be measured on the
robot before motor connection. A DDS/Wi-Fi loss between laptop and Pi makes
the Pi command stream stale, causing the gate to fault closed.

## Current isolated implementation and deployment sequence

`asn_safety` contains:

- `safety_gate_node`: fail-closed `TwistStamped` gate and recovery services.
- `nav2_heartbeat_node`: lifecycle-based upstream heartbeat.
- `shadow_gate.launch.py` and `shadow_gate.yaml`: output is deliberately
  `/safety/shadow_cmd_vel`, never a motor topic.
- a pure C++ core unit test and an isolated ROS graph test. The graph test
  uses only `/test/*` topics and no hardware interface.

Test result on 2026-11-23: `colcon build --packages-select asn_safety`
passed. `colcon test --packages-select asn_safety` passed all four reported
test cases: three `GateCore` unit cases and one launch/integration case
(`test_fault_arm_forward_and_stale_stop`). The latter verified initial fault,
explicit clear-and-arm, forwarding a fresh non-zero `TwistStamped`, and a
zero output after all inputs became stale. It ran in a local-only ROS domain,
not against Wi-Fi or robot hardware.

For Phase 1 shadow validation, copy/build the workspace on the Pi, source
`/etc/turtlebot4/setup.bash` then its installed workspace, and run:

```bash
ros2 launch asn_safety shadow_gate.launch.py
```

Run Nav2, collision monitor, safety gate, lifecycle heartbeat and sensor
drivers on the Pi. Run RViz, semantic perception, mission UI, logging and
operator tools on the laptop using `ros2_ws/hardware_env_wifi.bash`. The laptop
must not host the final gate or a normal `/cmd_vel` publisher.

No hardware-remap launch is included in this phase. Before a later supervised
motor trial, create a reviewed Pi launch whose exact remaps are:

```text
collision_monitor cmd_vel_out_topic: /safety/cmd_vel_in
safety_gate command_topic:          /safety/cmd_vel_in
safety_gate output_topic:           /cmd_vel       # only after acceptance
teleop/mux output:                  /safety/cmd_vel_in
```

Keep Nav2's `cmd_vel_nav -> cmd_vel_smoothed` and collision monitor enabled.
Before changing the final output topic, validate publisher ownership, command
expiry, zero-command latency, stale Wi-Fi behaviour, stale LiDAR/odom
behaviour, E-stop engagement/release, and manual cancel/arm procedure with
clearance and an operator at the physical stop.

## Changed files and remaining risks

This phase added `ros2_ws/src/asn_safety/{CMakeLists.txt,package.xml}`,
`include/asn_safety/gate_core.hpp`, both C++ nodes, shadow launch/configuration
and the two tests. It changed `turtlebot4_navigation.sh`,
`turtlebot4_semantic.sh`, and `turtlebot4_hardware_check.sh` to source
`hardware_env_wifi.bash`.

Remaining risks: no physical motor interface was inspected live; no Create 3
watchdog or braking test was performed; ROS topic access control is operational
discipline rather than security enforcement; teleop arbitration is not yet
implemented; lifecycle service names/availability must be verified on the Pi;
the action goal still must be cancelled by the operator before gate recovery.
Automatic mission resumption is not enabled.
