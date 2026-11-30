# Small-room backpack trial

## Evidence and changes

The completed handling timeline in ~/handling-20261119T010558Z/timeline.txt counts 12 low-depth windows on the laptop and nine on the Pi. All 596 laptop and 592 Pi scan windows cleared the rate threshold. Of 851 laptop network samples, three were partial and 67 had high latency. Each host retained one boot ID. Both logger files end in STOP. These are received rates, not paired-frame measurements. Wi-Fi delay, camera delivery, decoder drops, best-effort QoS and executor load remain possible contributors. No evidence isolates one as the cause. A running discovery server and successful ping did not guarantee a timely service reply.

The earlier duplicate containers exposed identical lifecycle services. The second manager attempted to configure an already-active controller. Separately, starting navigation before AMCL had the measured pose caused a 60-second global-costmap activation timeout. The hardware launch now guards same-user project launches on the laptop, checks for an older project container, defaults the final output to an isolated topic, and permits separate navigation startup. This guard cannot discover other laptops or arbitrary non-project launches.

The decoder feeds a 60-frame buffer with original depth stamps. The localizer uses sensor-data QoS, up to eight pending detections, capture-age checks and capture-time TF. Logs show valid pairs 1–2 ms apart and misses of one or more roughly 200 ms frame intervals. Waiting one second even for a 1 ms pair added avoidable age. The revised matcher consumes a fresh pair within 2 ms immediately and keeps the existing reordering window and motion-dependent tolerances for other pairs. It cannot reconstruct missing depth frames.

The recorded mission accepted an approach and canceled it on loss of live target correspondence (Nav2 terminal status 5). Current source requires associated, fresh post-start observations, preserves their timestamps at lock, checks correspondence during approach, samples path clearance on the static map and performs final pose/standoff verification. A category and location cannot uniquely identify a backpack. The mission may issue search and inspection goals. The historical preview (0.81, 0.06) is not a reusable waypoint or a physical clearance test.

## Stationary lab sequence

Use one laptop as launch owner. In each shell:

```bash
cd ~/projects/autonomous-semantic-navigation
source ros2_ws/hardware_env.bash
```

1. Connect to Turtlebot05. Run the following. Inspect other launch owners and existing processes before starting anything. Reuse running sensors. For a clean launch of the new code, stop prior project launches from their owning terminals after confirming goals are terminal. Preserve Pi drivers and connectivity loggers. Start a fresh recording per docs/TURTLEBOT4_HANDLING_MONITOR.md if the previous recording has ended.

```bash
ip route get 192.168.77.1
scripts/lab_diagnostics.py processes
scripts/lab_diagnostics.py connection
python3 scripts/check_hardware_time.py --camera --timeout 45
```

2. With the prior project stack stopped, build only the affected packages. Use separate terminals for each long-running launch.

```bash
(cd ros2_ws && colcon build --symlink-install --packages-select asn_bringup asn_semantical_navigation)
source ros2_ws/hardware_env.bash
# A: only if the hardware decoder is absent
ros2 launch asn_bringup hardware_sensors.launch.py
```

```bash
# B: localization starts, navigation waits
ros2 launch "$PWD/ros2_ws/src/asn_bringup/launch/hardware/navigation_hardware.launch.py" \
  map:="$PWD/ros2_ws/maps/small_room.yaml" navigation_autostart:=false \
  cmd_vel_topic:=/nav2_validation_cmd_vel use_rviz:=true
```

3. Set the actual robot pose and heading in RViz. Confirm live scan alignment with walls, recent TF and a single set of managed nodes. Then request startup once. A timeout requires inspection of the owning terminal before another request.

```bash
timeout 12 ros2 run tf2_ros tf2_echo map base_link
ros2 service call /lifecycle_manager_navigation/manage_nodes nav2_msgs/srv/ManageLifecycleNodes '{command: 0}'
for n in map_server amcl controller_server smoother_server planner_server route_server behavior_server velocity_smoother collision_monitor bt_navigator waypoint_follower docking_server; do
  echo "$n"; timeout 20 ros2 lifecycle get "/$n" || break
done
```

4. Launch semantics once (C), then select the backpack from another shell.

```bash
ros2 launch asn_bringup semantical_navigation_hardware.launch.py enable_full_stack:=true use_rviz:=false detector_model:="$PWD/models/backpack_v1.pt"
```

```bash
ros2 topic pub --once /semantic/search/command std_msgs/msg/String "{data: 'find a backpack'}"
scripts/lab_diagnostics.py timing --seconds 60
scripts/lab_diagnostics.py monitor --seconds 60
scripts/lab_diagnostics.py evidence
```

Require repeated current observations and a fresh goal, including camera-time TF, without intermittent invalidation. If failures persist compare timestamp coverage at compressed depth input, decoded output and detector output for the same captures. Compare publisher/subscriber QoS and header ages, then repeat without extra visualization subscribers to distinguish transport loss from processing delay. Keep confirmation and freshness checks enabled.

## Command ownership and supervised trial

Inspect endpoints after every launch or mode change:

```bash
for t in /cmd_vel_nav /cmd_vel_smoothed /nav2_validation_cmd_vel /cmd_vel; do ros2 topic info "$t" -v; done
ros2 param get /collision_monitor source_timeout
ros2 param get /collision_monitor FootprintApproach.action_type
ros2 lifecycle get /collision_monitor
ros2 service call /semantic/nbv/idle_check std_srvs/srv/Trigger '{}'
```

In validation, controller/behaviors/docking feed /cmd_vel_nav, smoother feeds /cmd_vel_smoothed, monitor alone publishes the isolated output, which must have zero subscribers. Manual driving currently has a separate joystick publisher directly on /cmd_vel. No automatic arbiter is installed by these changes. For mutually exclusive ownership, use the robot's supported teleop-owner procedure to suspend **only** joystick velocity publication during autonomous mode. Keep joystick input and TurtleBot button/E-stop handling available. If exclusive ownership and an independent stop cannot be demonstrated, remain in validation. A future shared-control mux must select inputs upstream of collision monitoring and discard old commands on handoff.

With no active/pending goals, the base stationary, and stop engaged and confirmed, close C then B. Restart B with the same arguments except cmd_vel_topic:=/cmd_vel. Repeat actual pose, startup, lifecycle and endpoint checks. The collision monitor must now be the sole motor publisher and Create 3 the subscriber. Repeat C and select the backpack again. Never bridge validation output to the motors. Return to manual only after canceling goals, confirming stopped wheels, stopping the autonomous owner and restoring exclusive joystick ownership.

Operator checklist before supervised movement:

- Confirm real footprint, full route including recovery/rotation clearance, live scan and current costmaps. Inspect a planner-only path per section 6.2 of TURTLEBOT4_FINAL_LAB_RUNBOOK.md.
- Verify speed limits, scan source timeout, collision intervention and stopping distance under the lab's controlled acceptance procedure. An active lifecycle state alone does not test braking.
- Demonstrate independent physical stop and software E-stop with wheel feedback. Only the operator may release a stop per lab procedure, with goals terminal. No release is part of this runbook.
- Confirm mission and NBV idle, fresh stable target and approach, reliable service replies and recording. Do not proceed on unknowns. Start the monitor in its own sourced shell.

```bash
scripts/lab_diagnostics.py monitor --seconds 300
```

Only following operator acceptance, in another sourced shell:

```bash
ros2 service call /semantic/mission/start std_srvs/srv/Trigger '{}'
```

Planned cancellation:

```bash
ros2 service call /semantic/mission/cancel std_srvs/srv/Trigger '{}'
```

In an emergency, use the independent physical stop immediately. The supplemental software stop requires network connectivity:

```bash
./turtlebot4_emergency_stop.sh
```

Check actual wheels and terminal action status. Leave the stop engaged. Capture evidence, Ctrl+C C, B, then A if owned by this trial; verify processes and publisher ownership. End recording separately under the recording procedure. Preserve original logs.
