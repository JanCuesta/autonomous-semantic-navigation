# Onboard command ownership and acceptance

The proposed autonomous mode parks joystick commands at `/safety/teleop_parked`.
That topic has no route to the base. Switching to a manual driving setup
requires a separate, disarmed changeover. There is no joystick override or
automatic fallback during an autonomous run.

The intended motor path is stamped Nav2 commands through the velocity smoother,
collision monitor, Pi safety gate and Create 3 republisher. The proposed
`gated_lite_bringup.launch.py` replaces the stock Lite launch. It uses the stock
hardware nodes and parameters, with a scoped joystick remap and a bridge
configuration that removes unstamped velocity and public base motion actions.
It retains wheel telemetry and the E-stop service. Never run the two bringups
concurrently. Check the private Create 3 graph and the stock TurtleBot button
handlers separately. ROS graph ownership checks do not enforce access control
against another participant with direct access to the private graph.

## Stationary evidence session

Run this on the Pi using a separately built `asn_safety` overlay. The existing
Nav2 collision monitor must still output `/nav2_validation_cmd_vel`. Use the
default shadow launch. It publishes only to `/safety/shadow_cmd_vel`.

```bash
source /etc/turtlebot4/setup.bash
source /path/to/reviewed/asn_safety/install/setup.bash
ros2 launch asn_safety shadow_gate.launch.py
```

Use a fresh evidence directory and keep the current bag recording:

```bash
ros2 bag record -o "onboard_acceptance_$(date +%Y%m%d_%H%M%S)" --topics \
  /safety/health /safety/heartbeat /safety/shadow_cmd_vel \
  /scan /odom /wheel_status /cmd_vel_nav /cmd_vel_smoothed \
  /nav2_validation_cmd_vel /cmd_vel /cmd_vel_unstamped
```

With no goals, record the lifecycle and endpoint checks together. The shadow
gate starts faulted. Evaluate heartbeat, scan and odometry independently of
command freshness while idle.

```bash
for node in controller_server velocity_smoother collision_monitor; do
  timeout 12 ros2 service call "/$node/get_state" lifecycle_msgs/srv/GetState '{}'
done
for topic in /cmd_vel /cmd_vel_unstamped /safety/teleop_parked \
  /nav2_validation_cmd_vel /safety/shadow_cmd_vel; do
  timeout 12 ros2 topic info "$topic" --verbose
done
timeout 12 ros2 topic echo /safety/health diagnostic_msgs/msg/DiagnosticArray \
  --qos-durability transient_local --once
timeout 12 ros2 topic echo /wheel_status irobot_create_msgs/msg/WheelStatus \
  --qos-reliability best_effort --once
```

Record a confirmed idle mission and no outstanding approach or NBV goal before
replacing the mission-manager process. A missing status sample is not an idle
confirmation. In the existing semantic console, stop the semantic launch once
idle ownership is established, then reload it with:

```bash
source ros2_ws/hardware_env_wifi.bash
ros2 launch asn_bringup semantical_navigation_hardware.launch.py \
  enable_full_stack:=true use_rviz:=false
```

Verify the new manager exposes `approach_goal_response_timeout_s` and is idle.
Use a mock action server on a localhost-only ROS domain to exercise acceptance
loss and late cancellation. Never manufacture those failures with a goal on
the live motor graph.

## Acceptance before a supervised approach

Use one operator-led session with the base secured and the independent
stop operator present. Measure each stop from the last valid input or stop
assertion to the observed zero command and wheel stop. Keep the gate shadowed
during communication-loss tests of the software chain.

| Check | Passing evidence |
| --- | --- |
| Exclusive ownership after reviewed bringup replacement | The gate alone publishes the stamped motor input, the bridge receives it, the unstamped input and bridged base motion actions are absent, and joystick input reaches only the parked topic. Check the Pi and private Create 3 graph as well as the laptop. |
| Collision monitor | Lifecycle active, correct input and output, fresh scan and TF, and measured stop on an obstacle and scan loss with the base secured. |
| Pi gate | Shadow output goes to zero and faults on expired stamps, missing upstream command or heartbeat, and unexpected command ownership. Wi-Fi loss faults the shadow output, and reconnecting does not rearm it. |
| Independent stop | Operator demonstrates the physical stop and records fresh wheel telemetry confirming disabled wheels. Verify the independent Create 3 E-stop service path with fresh wheel telemetry too. |
| Create 3 watchdog | In a separately authorized, secured-wheel test, measure wheel stop after the gate or bridge stops publishing entirely. A gate that keeps publishing zero does not exercise this watchdog. |
| Mission ownership | Real prior goal is terminal, new manager is loaded, and cancellation or reply loss cannot trigger automatic retry. |

The stock collision monitor is command-driven and may be silent at idle. The
gate requires healthy inputs and a fresh monitored zero to arm. Establish a
repeatable zero-command handoff through the monitor before motor trials. Do
not synthesize zeros at the gate input or lengthen the timeout to make arming
appear to work.

## One operator-led commissioning session

The following is the complete session to run only with the robot secured,
the physical stop operator present, and after recording has begun.  It is
deliberately a single procedure because a missing sample or discovery timeout
invalidates all later gate evidence.  A **zero** may be published at
`/cmd_vel_nav` only while the gate output is shadowed: it must traverse the
existing velocity smoother and collision monitor and be observed as a fresh,
stamped zero at `/nav2_validation_cmd_vel`.  Never publish to the gate input.
No non-zero test command is part of this handoff.

First repair and prove local discovery.  This is required because the Pi has
previously shown live nodes while a newly started local observer could not
discover either `/wheel_status` or `/cmd_vel`.

```bash
# Pi, secured base. This restarts only the Fast DDS discovery server, not the
# hardware bringup. If clients do not reconnect, stop here; do not restart
# turtlebot4.service until the operator reviews the result.
sudo systemctl restart discovery.service
source /etc/turtlebot4/setup.bash
export ROS_SUPER_CLIENT=TRUE
ros2 daemon stop
ros2 daemon start
timeout 20 ros2 topic info /wheel_status --verbose
timeout 12 ros2 topic echo /wheel_status irobot_create_msgs/msg/WheelStatus \
  --qos-reliability best_effort --once
timeout 20 ros2 topic info /cmd_vel --verbose
```

All three commands must return the expected endpoint/sample.  The stock Pi
setup computes `ROS_SUPER_CLIENT` from TTY state, so set it explicitly for
every diagnostic shell.  This alone was not sufficient before the discovery
server restart; it prevents the CLI observer itself from being configured as
a normal discovery client.

Then run the shadow gate, prove the zero handoff, and test its fail-closed
behaviour while still disconnected from the motor topic:

```bash
source /etc/turtlebot4/setup.bash
source /path/to/reviewed/asn_safety/install/setup.bash
export ROS_SUPER_CLIENT=TRUE
ros2 launch asn_safety shadow_gate.launch.py

# Separate terminal, while shadowed and with the base secured. One zero only.
ros2 topic pub --once /cmd_vel_nav geometry_msgs/msg/TwistStamped \
  '{header: auto, twist: {linear: {x: 0.0}, angular: {z: 0.0}}}'
```

Use the health diagnostic to confirm `command_fresh=true`, then call the
atomic (but still fully checked) arm service and capture the resulting health
and shadow topic:

```bash
ros2 service call /safety_gate/arm_if_safe std_srvs/srv/Trigger '{}'
```

It succeeds only if the gate saw the real monitored zero plus fresh heartbeat,
scan, and odometry in the same callback; it does not manufacture a command or
waive ownership checks. Let the command timeout expire: the gate must return to FAULT
and output zero.  Repeat after stopping the heartbeat process and after
disconnecting the laptop Wi-Fi.  Neither reconnection may rearm the gate.
The physical stop, E-stop service, and Create 3 watchdog test remain separate
operator observations with fresh wheel-status evidence as specified above.

Only after every shadow criterion passes, replace the stock bringup in a
planned maintenance window.  Stop the stock service before starting this
launch; two bridge/joystick stacks are prohibited.  The default remains a
shadow output.  The `/cmd_vel` argument is the explicit motor-route commit
and must be used only after the preceding evidence is recorded.

```bash
# Rollback baseline: sudo systemctl start turtlebot4.service
sudo systemctl stop turtlebot4.service
source /etc/turtlebot4/setup.bash
source /path/to/reviewed/asn_safety/install/setup.bash
export ROS_SUPER_CLIENT=TRUE
ros2 launch asn_safety gated_lite_bringup.launch.py \
  command_topic:=/nav2_validation_cmd_vel \
  gate_output_topic:=/safety/shadow_cmd_vel

# Only after explicit operator approval and all acceptance evidence:
# ros2 launch asn_safety gated_lite_bringup.launch.py \
#   command_topic:=/nav2_validation_cmd_vel gate_output_topic:=/cmd_vel
```

To roll back, stop only the manually launched gated process, then restore the
vendor baseline with `sudo systemctl start turtlebot4.service`.  Do not run
both at once.

Any unverified result or discovery timeout keeps the session in shadow mode.
Once these checks pass, obtain explicit authorization for a bounded,
low-speed approach with the operator holding the independent stop. If any
check fails or a goal's disposition is unknown, disarm the gate, keep the
independent stop available and preserve the recording.

```bash
timeout 8 ros2 service call /safety_gate/disarm std_srvs/srv/Trigger '{}'
```

No motor-bound launch or E-stop release is part of the shadow session.
For rollback, stop only the manually started shadow launch from its own
terminal. The stock service and its launch jobs remain the rollback baseline.
