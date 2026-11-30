# Next lab session: stationary Nav2 startup and recovery

Prepared 2026-11-23 for the laptop, TurtleBot 4 Lite, ROS 2 Jazzy and the Wi-Fi setup. This procedure is for **stationary, motor-isolated validation only**. It does not authorize a mission, navigation goal, velocity command, motor activation, or any change to the command route. Have the operator and independent physical stop available. Keep the robot stationary throughout. A missing or timed-out check is UNKNOWN and is a NO-GO; DDS discovery has been unreliable.

## What happened and what is known

The navigation lifecycle manager began configuring its nodes while AMCL reported that it could not publish a pose or transform until an initial pose was set. At activation, the global costmap waited 60 seconds for `map` to `base_link`; it timed out, `planner_server` failed activation, and the navigation lifecycle manager aborted bringup. AMCL received an initial pose later. The transform subsequently became available, but that did not restart the aborted lifecycle sequence. The historical goal was explicitly rejected by `bt_navigator` because its action server was inactive. Source: `~/.ros/log/component_container_isolated_20579_1795473693250.log`, especially lines 129, 267–269, 422–425, 505–507 and 525. Historical TF was approximately (-0.014, 0.574), yaw 0.1 degrees; **never reuse it as an initial pose** without physically verifying the robot's current location.

The saved 16:06 readiness check returned `inactive` for `planner_server` and `bt_navigator`; collision-monitor response was not obtained. The latest operator check reported collision monitor inactive and AMCL unavailable. A later read-only `/lifecycle_manager_navigation/is_active` returned `success: false`; AMCL and planner state queries timed out. Thus current individual states and collision-monitor readiness must be rechecked, not inferred from discovery.

The closed recording `results/backpack_test_20261123_160539/rosbag` contains 106,762 messages from 16:05:40 to 16:26:41 MST, including 29 approach goals, 37 validity messages, 34 approach statuses, map and TF. It has zero recorded `/cmd_vel`, `/cmd_vel_nav`, `/cmd_vel_smoothed`, and `/nav2_validation_cmd_vel` messages. Zero recorded messages do not prove motor isolation or that no endpoint exists. Mission state was not recorded.

## Architecture and command routing

`navigation.launch.py hardware:=true` includes `hardware/navigation_hardware.launch.py`. It starts one composed container and both localization and navigation. The localization manager configures/activates `map_server`, then `amcl`. The installed Jazzy Nav2 navigation manager's ordered list is `controller_server`, `smoother_server`, `planner_server`, `route_server`, `behavior_server`, `velocity_smoother`, `collision_monitor`, `bt_navigator`, `waypoint_follower`, `docking_server`. It configures the list before activating it in that order. An activation failure aborts the sequence; a later TF does not automatically complete it. `navigation_autostart:=false` leaves navigation for explicit managed startup while `autostart:=true` starts localization. Both default to true without the override.

AMCL and map server use `ros2_ws/src/asn_navigation/config/hardware/amcl_localization_hardware.yaml`; the Nav2 nodes use `ros2_ws/src/asn_navigation/config/hardware/nav2_navigation.yaml`. The local costmap uses `odom` and the global costmap uses `map`, both with `base_link`. Nav2 controller/behavior output is remapped to `/cmd_vel_nav`, the velocity smoother outputs `/cmd_vel_smoothed`, and the collision monitor consumes that and, by the hardware launcher rewrite, outputs `/nav2_validation_cmd_vel` (the raw YAML alone says `cmd_vel`). The profile uses `TwistStamped`. Docking is also remapped to `cmd_vel_nav`.

On 2026-11-23 a graph query saw `collision_monitor` as the validation-topic publisher and **zero visible subscribers**; this supports isolation only for that snapshot, not future sessions or hidden DDS participants. The same query saw `teleop_twist_joy_node` directly publishing `/cmd_vel`, with `create3_repub` subscribing. Therefore the **overall motor interface is not exclusively gated**. Do not operate teleop during this procedure. The `asn_safety` shadow configuration outputs `/safety/shadow_cmd_vel`, not the motor interface; the reviewed Pi-local production gate/mux has not been deployed or accepted. No claim of independent stopping, watchdog performance, or complete command ownership follows from this graph snapshot.

## Before the next session

All commands below are supported by the inspected local source or installed interfaces. Their execution against the next session is a **proposed procedure**, not a validated recovery. Commands that change lifecycle state or start processes should be run only in the next supervised, stationary session, after the checks immediately before them. Do not run the full `turtlebot4_semantic.sh full` wrapper for this procedure: it starts Nav2 with default simultaneous autostart and does not wait for the initial pose.

In a laptop terminal, the first three commands are:

```bash
cd ~/projects/autonomous-semantic-navigation
source ros2_ws/hardware_env_wifi.bash
ps aux | rg 'ros2 launch|component_container_isolated|approach_goal_node|ros2 bag record|safety_gate|nav2_heartbeat' | rg -v 'rg '
```

Review existing processes and terminals; avoid duplicate localization, Nav2, semantic nodes, and bags. If any are already running, use the existing-system recovery section rather than launching a duplicate. Confirm the correct saved map with the operator, robot Wi-Fi/discovery server, robot health, hardware clock synchronization and physical stop. The wrapper runs `scripts/check_hardware_time.py` and refuses a missing map. `small_room.yaml` is the map used in the recorded run, **not necessarily the correct map next time**.

Inspect the graph without issuing commands to the base:

```bash
timeout 10 ros2 topic info /nav2_validation_cmd_vel --verbose
timeout 10 ros2 topic info /cmd_vel --verbose
timeout 10 ros2 topic info /cmd_vel_nav --verbose
timeout 10 ros2 topic info /cmd_vel_smoothed --verbose
timeout 10 ros2 topic info /cmd_vel_unstamped --verbose
```

Identify **all** publishers/subscribers and remappings on laptop and Pi, including teleop, relays, muxes and any gate. A lack of discovered endpoints alone is insufficient given DDS unreliability; corroborate with process/launch configuration on both machines. Stop and investigate if validation output can reach any motor command path, if an unexpected velocity source is present, if action activity is uncertain, or if the physical stop is unavailable. Do not alter routing as part of this procedure.

## Preferred fresh startup: localization before navigation activation

The separate-process sequence now has a permanent launcher. Use it in a clean
session after checking that no navigation manager is already running in the
hardware domain. Start localization with the physically verified map:

```bash
./turtlebot4_navigation.sh localization "$PWD/ros2_ws/maps/small_room.yaml" \
  autostart:=true use_composition:=False create_container:=false
```

In RViz set the verified initial pose. Confirm active AMCL and fresh, stable
`map → base_link` TF using the checks below. With the validation output isolated
and no active command sources or goals, start navigation in a separate terminal:

```bash
./turtlebot4_navigation.sh navigation-only
```

This starts non-composed navigation with autostart enabled and the default
`/nav2_validation_cmd_vel` output. It skips localization and RViz. Confirm that
the manager reports all nodes active and verify the collision-monitor routing
and state before starting the semantic preview launch. The remaining fresh
startup instructions document the combined launcher and manual activation path.
Use only one navigation path per session.

Use this path only when no duplicate project launch is running. It starts both sets of processes, but leaves the navigation lifecycle inactive until an explicit later command. Use the operator-verified map; the example below selects the recorded map. Keep this terminal open and watch its logs.

```bash
./turtlebot4_navigation.sh navigation "$PWD/ros2_ws/maps/small_room.yaml" autostart:=true navigation_autostart:=false use_rviz:=true
```

In another terminal, repeat the first two setup commands. Confirm localization lifecycle and map, allowing for discovery delays:

```bash
timeout 15 ros2 service call /map_server/get_state lifecycle_msgs/srv/GetState '{}'
timeout 15 ros2 service call /amcl/get_state lifecycle_msgs/srv/GetState '{}'
timeout 15 ros2 topic echo /map nav_msgs/msg/OccupancyGrid --qos-reliability reliable --qos-durability transient_local --once
```

Both lifecycle responses should say `active`; the map must be correct and rendered correctly in RViz. A map echo can be large. If RViz has a blank map, shader error, wrong frame, or localization is unavailable, stop and resolve it; do not guess the pose. With the robot physically stationary, the operator checks the robot's actual map position and heading and uses RViz **2D Pose Estimate** there. Confirm scan alignment and localization plausibility, then check the transform repeatedly rather than relying on a historical coordinate:

```bash
timeout 10 ros2 run tf2_ros tf2_echo map base_link
timeout 15 ros2 topic echo /amcl_pose geometry_msgs/msg/PoseWithCovarianceStamped --once
```

Require plausible, current, stable map-to-base TF, reasonable pose/uncertainty, current scan and odometry, and no clock/TF errors. A one-time TF alone does not establish ongoing freshness. If `amcl_pose` is silent, investigate QoS, publication behavior, and logs; do not assume it means AMCL is absent.

Before managed activation, verify isolation and the absence of active/pending goals, manual commands, teleop input or stale command sources. The action status topic may be silent; silence is not proof of idleness. Confirm from the operators and launch logs. The following service name and request type are from the installed lifecycle manager and `nav2_msgs/srv/ManageLifecycleNodes` (`STARTUP=0`); **this is a proposed first-session test**, not a command that was executed during the investigation:

```bash
timeout 90 ros2 service call /lifecycle_manager_navigation/manage_nodes nav2_msgs/srv/ManageLifecycleNodes '{command: 0}'
```

`success: true` is required but not sufficient. Timeout or `success: false` means stop; do not repeatedly retry or individually force nodes active. Inspect lifecycle states and logs. This command can activate controller, smoother, collision monitor, navigator and docking; isolation and no active commands are prerequisites, not assumptions.

```bash
timeout 15 ros2 service call /lifecycle_manager_navigation/is_active std_srvs/srv/Trigger '{}'
for n in map_server amcl controller_server smoother_server planner_server route_server behavior_server velocity_smoother collision_monitor bt_navigator waypoint_follower docking_server; do
  printf '\n%s\n' "$n"
  timeout 15 ros2 service call "/$n/get_state" lifecycle_msgs/srv/GetState '{}'
done
timeout 15 ros2 param get /collision_monitor cmd_vel_in_topic
timeout 15 ros2 param get /collision_monitor cmd_vel_out_topic
timeout 15 ros2 param get /collision_monitor source_timeout
```

Require the manager response `success: true`, each required node `active`, correct input `cmd_vel_smoothed`, output `/nav2_validation_cmd_vel` (resolved topic, allowing relative spelling), a working collision monitor and fresh scan/odom. Verify actual endpoint topics and types too. An unavailable parameter or lifecycle response is UNKNOWN. Do not infer collision-monitor effectiveness just from the active label.

## If a stack is already running or startup failed

Do not run a second hardware launch: root-namespace services conflict and the hardware launcher has a duplicate-container lock. Inspect existing launch terminal and process IDs, manager status, individual lifecycle states, TF and endpoint ownership. Distinguish the navigation manager from the localization manager; do not reset localization. In the observed failure, controller and smoother had already activated before planner failed, so simply calling STARTUP on the partially transitioned set may fail. Do not assume that an earlier `success: false` established any particular current state.

**Recovery proposal, not yet validated on this mixed-state stack:** after the operator confirms all commands/goals are absent, the robot remains stationary, validation output is isolated, localization and TF are healthy, and logs/states are captured, a controlled navigation-manager `RESET` (`command: 3`) followed by state checks and `STARTUP` (`command: 0`) may be considered. RESET can deactivate and clean up managed navigation nodes, affecting controller, collision monitor, navigator and docking; it must not be used during motion or an outstanding goal. The installed service defines these request values, but successful recovery from this failure is unverified. Do not issue RESET merely because discovery timed out. If the manager or nodes do not respond, RESET reports failure, unexpected states persist, or the operator cannot establish no active goal, stop and use a controlled full shutdown and fresh staged launch after review. Do not independently force transitions or repeat commands blindly.

For a reviewed reset attempt only:

```bash
timeout 90 ros2 service call /lifecycle_manager_navigation/manage_nodes nav2_msgs/srv/ManageLifecycleNodes '{command: 3}'
# Require success and inspect all managed node states and logs before STARTUP.
timeout 90 ros2 service call /lifecycle_manager_navigation/manage_nodes nav2_msgs/srv/ManageLifecycleNodes '{command: 0}'
```

Then perform the full state, TF, routing and safety checks above. If state or action ownership cannot be established, a controlled full restart is more predictable than changing a partially known live lifecycle; do not interrupt the operator's existing processes without coordination.

## Load and validate the approach preview fix

The 2026-11-23 source change and offline tests are uncommitted. The existing ament Python install is an editable egg-link to `ros2_ws/build/asn_semantical_navigation`, whose package file resolves by symlink to the source. A newly started process using this same workspace should load the changed source; the process already running before the change continues to use its previously imported code. No rebuild was needed to expose this specific Python change in the observed install. Verify the next session's sourced workspace before relying on it:

```bash
python3 -c 'import asn_semantical_navigation.approach_goal_node as m; print(m.__file__)'
readlink -f ros2_ws/build/asn_semantical_navigation/asn_semantical_navigation/approach_goal_node.py
rg -n "preview_states|use_locked_target|Preview planning suppressed" ros2_ws/src/asn_semantical_navigation/asn_semantical_navigation/approach_goal_node.py
```

If this is not the active editable install, stop and review workspace/install provenance before building; do not overwrite uncommitted work. Once the prior semantic launch has been stopped in a controlled manner and no duplicate exists, the following existing launch starts the full semantic pipeline including NBV and mission manager; it does **not** by itself start a mission, but exposes mission/action interfaces. Keep them unused:

```bash
ros2 launch asn_bringup semantical_navigation_hardware.launch.py enable_full_stack:=true use_rviz:=false
```

If perception/sensor decoders already run, avoid duplicates and review the launch arguments first. In a separate terminal select only the detector class, not a mission:

```bash
ros2 topic pub --once /semantic/search/command std_msgs/msg/String "{data: 'find a backpack'}"
timeout 15 ros2 topic echo /semantic/perception/target_observation_json std_msgs/msg/String --once
timeout 15 ros2 topic echo /semantic/approach/goal_valid std_msgs/msg/Bool --once
timeout 15 ros2 topic echo /semantic/approach/status std_msgs/msg/String --once
timeout 15 ros2 topic echo /semantic/approach/goal geometry_msgs/msg/PoseStamped --once
```

Confirm a fresh, associated `valid: true` target in `map`, a valid preview and plausible stand-off against the map; inspect RViz candidates if available. A detected object alone is not a safety check. No call to mission start, approach send_goal, or Nav2 action is part of this procedure. The FAILED/CANCELLED recovery was tested offline; demonstrating those transitions on the robot by starting a mission is outside this procedure. One-shot subscriptions can miss volatile output, and timeouts are UNKNOWN. Repeat read-only observations and check logs/QoS rather than infer absence from graph listing.

## GO / NO-GO and shutdown

**GO for stationary preview only:** correct map and physically verified pose; stable TF and fresh sensors; no active/pending motion commands or mission; validation output isolated by corroborated routing; operator and independent stop available; expected lifecycle states and collision-monitor checks complete; fresh target and preview; no unexplained timeouts. If any item fails, NO-GO and stop.

**Physical movement remains NO-GO** under this runbook. Before a separate authorized trial, review and validate the complete motor-bound chain on the actual Pi and Create 3: command ownership including teleop and other publishers, accepted Pi-local safety gate and arbitration, collision-monitor configuration and real obstacle/scan response, fresh odometry/scan/heartbeat and timeouts, independent physical stop and E-stop, Create 3 watchdog/command expiry, braking distance, loss-of-Wi-Fi behavior, and a supervised recovery and cancellation procedure. Shadow output and a lifecycle `active` response do not establish these properties. See `docs/PHASE1_SAFETY_GATE_2026-11-23.md` for the unimplemented production design and outstanding tests.

For rollback, stop only the launch processes started for the session from their own terminals with Ctrl-C after confirming the robot is stationary and no active goal or command exists; do not kill unknown processes or delete bags. Keep the independent stop available. Capture logs, state responses, exact launch arguments, and any new bag under a new name. If the robot does not remain stationary, use the independent stop and follow the lab's established emergency procedure. A controlled full restart means stop the reviewed semantic and Nav2 launches, verify their processes have exited, then return to the staged startup; do not start duplicate containers.
