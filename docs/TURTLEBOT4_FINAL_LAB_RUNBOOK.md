# TurtleBot 4 final hardware validation: offline runbook

**Robot:** turtlebot05, TurtleBot 4 Lite. **Laptop:** Ubuntu 24.04, ROS 2 Jazzy. **Map:** `ros2_ws/maps/lab_remap.yaml`. Prepared 2026-11-08 from the local working tree. The lab may have changed: inspect the room and remap if necessary. This is supervised experimental software, not an unattended safety system.

**Stop now if:** anyone is at risk, the robot behaves unexpectedly, a sensor/TF is stale, localization is doubtful, a goal has unknown ownership, or the stop cannot be demonstrated. Never put hands near moving wheels. Have a person at the robot with a reliable physical means of stopping or containing it that works without Wi-Fi, and another person at the laptop. The software E-stop needs communication and is not a substitute for that provision. Obtain lab approval and specific operator consent before each powered trial. Do not release a stop until all goals are terminal, the cause is resolved and the lab's documented release procedure has been checked. This repository does not establish a verified safe release procedure.

**Stop command, LAPTOP (engages Create 3 system E-stop and checks wheel status):**

```bash
cd ~/projects/autonomous-semantic-navigation
./turtlebot4_emergency_stop.sh
```

It may request SSH authentication and depend on Wi-Fi, the Pi, DDS and a private Create 3 service. If it times out or fails, **stop is unconfirmed**; intervene using the independent physical provision. This command does not cancel goals. While safe, also cancel the semantic mission or RViz navigation goal as applicable. Check the physical robot and `/odom`/wheel feedback until stopped; a service response is not proof of actual stopping. Calling a one-shot zero velocity does not reliably override another publisher.

## How to read and record

Every shell block is tagged **LAPTOP** or **ROBOT**. Copy only the commands, without the label. `source` loads ROS programs and the project workspace into the **current shell**: repeat in each new laptop terminal. A ROS **node** is a program, a **topic** streams messages, a **service** makes a request, and an **action** tracks a long-running task such as navigation. `timeout 8 …` bounds a command; timeout or no data means UNKNOWN, never a pass. Some `ros2 topic echo --once` commands need discovery time and may still receive nothing. Use Ctrl+C to stop a continuous display. Shell prompts `master-jan@...` and `ubuntu@turtlebot05` identify laptop and SSH robot respectively. Type `exit` to leave SSH.

Use `docs/TURTLEBOT4_TROUBLESHOOTING.md` when a step fails, and record timestamp, test ID, command, result, actual physical observation and evidence directory. A previous pass is not proof after reboot or modifications.

### Evidence and validation matrix

| Item | Prior hardware evidence | Still required this session |
|---|---|---|
| Network, SSH, DDS | worked in a previous session; discovery also hung | route, service and actual stream checks |
| Time, scan, odom, TF | checked; ~7.6 Hz scan, ~19.5 Hz odom; 30 cm manual travel ~28.4 cm odom | freshness, frequency, alignment under load |
| Motor/stop | supervised ~4.9 cm forward; software stop and command expiry observed | independent physical stop provision, repeat current stop/ownership checks |
| Map/Nav2 | `lab_remap`; one supervised goal reached, some misalignment | localization, repeat goals and accuracy on current software |
| RGB/depth/YOLO | live camera, one 1.12 m check; mouse/backpack recognized | detection repeatability and independent depth measurements |
| Target localization | map-frame poses observed; occasional 0.20 s RGB/depth gaps | accurate stable poses, timestamps, marker, disappearance behavior |
| Approach/semantic | code exists; no completed hardware semantic mission recorded | preview, path, supervised mission, cancellation and failure tests |
| Simulation results | separate simulation notes exist | not evidence of physical hardware success |

The semantic package was rebuilt during preparation because its installed code differed from source; 21 focused unit tests passed. Existing user changes and their effects on hardware have not been validated end to end. The hardware launch selects confidence **0.40** (detector source default 0.55), three confirmation frames and roughly 2 Hz processing. The RGB/depth guard remains 0.10 s. The configured Nav2 goal checker allows 0.25 m and 0.25 rad; the proposed stricter acceptance thresholds below are measured independently and may fail despite a Nav2 success. A proposed `target_path_clearance_m` launch override has no matching declared parameter/use in the inspected approach code: do not assume it protects the path. Preview checks use the static map; Nav2 costmaps and operator inspection are also required. Its footprint check samples the center and 16 circumference points rather than every cell in the disk, and its straight-line check samples the path centerline without a swept footprint. Treat this preview as a candidate, never proof of clearance.

### Diagnostic tool setup and limits

The full source is `scripts/lab_diagnostics.py`; it uses system Python plus ROS packages already installed on this laptop. No package installation or robot connection is needed for help/process listing. **LAPTOP, once if executable permission is missing:**
```bash
cd ~/projects/autonomous-semantic-navigation
chmod +x scripts/lab_diagnostics.py
scripts/lab_diagnostics.py --help
```
Before ROS-dependent modes, source `ros2_ws/hardware_env.bash` in that terminal. Usage:

| Mode | What it observes | Approximate maximum runtime |
|---|---|---|
| `scripts/lab_diagnostics.py connection` | route, ping, environment, noninteractive SSH, graph | 30 seconds |
| `scripts/lab_diagnostics.py preflight` | freshness, two TF links, command interface, battery | 60 seconds |
| `scripts/lab_diagnostics.py processes` | same-user local matching PID/PPID/PGID/command | a few seconds |
| `scripts/lab_diagnostics.py monitor --seconds 30` | latest semantic observations, receipt ages | 30 seconds |
| `scripts/lab_diagnostics.py timing --seconds 30` | received RGB/depth capture stamps and arrival ages | 30 seconds |
| `scripts/lab_diagnostics.py evidence` | graph, parameters, semantic samples, failures, process data and log tail | 100 seconds |

`monitor` and `timing` accept 1–300 seconds. Other modes have bounded internal commands. Preflight exits nonzero if any automatic command/TF check fails; even exit zero is not navigation clearance. Connection command success proves only that individual command completed: inspect the actual interface, environment and node names. A receipt age shows when the monitor last received a value; a retained `target_valid: true` is not fresh live authorization. A status topic may publish only on changes, so age alone doesn't prove a node is dead. Cross-check timestamped samples, node health and physical state. Ctrl+C ends diagnostics and does not stop the robot. Cleanup on a diagnostic timeout signals only the private process group created for that diagnostic; `processes` never signals matching project launches.

Evidence is written under `results/lab_evidence/YYYYMMDD_HHMMSS_microseconds/`. It includes a concurrent 10-second semantic observation and the final 64 KiB of `~/asn-lab-launch.log`, not the whole mission history. Keep the full launch log separately. Missing data and missing log files are recorded as failures/UNKNOWN. Evidence collection can add load: run after a stop or during stationary checks. Review private paths/network data before sharing.

Offline regression check, **LAPTOP**:
```bash
python3 -m unittest discover -s tests -p test_lab_diagnostics.py -v
```
This tests diagnostic handling of empty graphs, missing TF, process timeouts and evidence files; it is not hardware validation.

## Phase 0 — Preparation

### 0.1 Physical readiness
**Purpose/where:** At the robot, establish independent control. **Do:** Bring charged laptop/robot, charger, tape measure, floor tape, contrasting backpack, map of room, this offline guide and a second person. Clear the intended route and rear area, remove trip hazards, mark the test area, confirm supervision and agree who calls STOP. Identify the actual physical stop/containment mechanism and its safe use with lab staff; this report only demonstrates a software E-stop, not an identified physical button. Never lift or roll a powered robot with resistance. Put the robot on a level floor only under the lab's handling procedure; undock it safely if motion will be tested. On a table or dock run stationary perception only, physically secured against falling.
**Expected/evidence:** Record battery, floor/dock status, physical stop type and operator names. **Failure/recovery:** Unknown independent stop, low charge, unstable placement or obscured path: resolve physically; no powered movement. **Go/no-go:** all boxes below must be yes before any motion.

- [ ] Clear area including expected turns/reverse/recovery, supervised and measured.
- [ ] Operator at robot with confirmed independent physical intervention; laptop operator ready.
- [ ] Software E-stop command available, and test/release method approved by lab staff.
- [ ] Adequate battery, floor placement, wheels clear and room matches map.
- [ ] No active teleop, Nav2 goal, semantic mission or unknown velocity publisher.

### 0.2 Boot and current processes
**Purpose/where:** Wait for Pi, Create 3 and sensors to boot; from LAPTOP run:
```bash
cd ~/projects/autonomous-semantic-navigation
scripts/lab_diagnostics.py processes
```
**Expected:** no previous local project launch before a new run, or identified existing supervisor to stop. Empty list does not prove hardware is ready. **Failure/recovery:** use troubleshooting process cleanup; never kill remote robot drivers. Record matches. **Go:** continue network diagnosis while stationary.

## Phase 1 — Network and ROS

### 1.1 Connect laptop Wi-Fi
**Purpose:** `Turtlebot05` must have a route to `192.168.77.1`; guest Wi-Fi may supply internet but can take the wrong route. **Where:** laptop desktop Wi-Fi menu: connect the robot adapter to `Turtlebot05`; connect a separate adapter to `asu guest` if desired. Check actual route:
```bash
ip -br address
nmcli -t -f DEVICE,TYPE,STATE,CONNECTION device status
ip route get 192.168.77.1
ping -c 3 -W 2 192.168.77.1
```
**Expected example:** route `192.168.77.1 dev wlx... src 192.168.77.x`; ping replies. It proves IP connectivity only. **Failure:** wrong interface/no route/100% loss: reconnect correct adapter; if competing connections select wrong route, disconnect guest temporarily through NetworkManager, then repeat `ip route get`. Do not invent fixed interface names or change persistent routes. Record interface and packet loss. **Go:** ping succeeds.

### 1.2 SSH and robot-side inspection
**Purpose:** SSH opens a remote shell on Pi, separate from laptop. **LAPTOP:**
```bash
ssh -o ConnectTimeout=8 ubuntu@192.168.77.1
```
Accept the host fingerprint only after verifying it with the lab; enter the robot password privately. **ROBOT:**
```bash
hostname
date -u
systemctl is-active turtlebot4.service
pgrep -af '[f]astdds.*discovery|[d]iscovery.*server'
exit
```
**Expected:** correct robot hostname, plausible UTC date, `active`, a discovery-server process. Record output; `pgrep` pattern may miss differently named binaries, so empty means investigate `ps -ef | grep -i '[d]iscovery'` and service logs, not proof of absence. **Recovery:** SSH fails: verify route, robot boot and credentials; active service and server process still do not prove discovery. See troubleshooting. **Go:** SSH works, service/server understood.

### 1.3 Laptop ROS environment and discovery
**Purpose:** DDS discovery makes nodes aware of each other; ping/SSH can work while DDS is broken. **LAPTOP:**
```bash
cd ~/projects/autonomous-semantic-navigation
source ros2_ws/hardware_env.bash
scripts/lab_diagnostics.py connection
```
**Expected:** domain `0`, Fast DDS, `192.168.77.1:11811`, super client `TRUE`; ROS node list returns robot nodes. Batch-mode SSH may say UNKNOWN if password authentication is required even when interactive SSH works. Verify actual messages in phase 3. **Failure:** bounded timeout, no nodes or service down: use network/DDS branch, collect evidence; do not repeatedly change DDS settings. **Go:** visible robot graph AND phase 3 streams, not node list alone. Record output.

## Phase 2 — Clock synchronization

### 2.1 Stop stacks and synchronize
**Purpose:** Pi and Create 3 have separate clocks and may boot without reliable time; the exact reset cause is not established. Large offsets make messages and TF appear stale. **Where:** LAPTOP, after cancelling goals, confirming stop, and closing navigation/teleop:
```bash
cd ~/projects/autonomous-semantic-navigation
./turtlebot4_sync_time.sh
```
**Explanation:** script stops `turtlebot4.service`, sets Pi clock using laptop UTC, requests Create 3 time/NTP through its interface, restarts bringup in `finally`, checks streams and may request LiDAR/camera start. These are robot changes; do not run during a mission. Confirm laptop time is correct first (`date -u`). **Expected:** small Pi-minus-laptop offset, Create 3 time request, and streams fresh for three seconds. Authentication or sudo may fail. **Failure:** do not navigate. Inspect `ssh ubuntu@192.168.77.1 'date -u; systemctl status turtlebot4.service --no-pager'`; if service failed to restart, seek lab help before changes. Check robot/base time and traffic using troubleshooting. **Go:** script succeeds and sensors remain fresh. Record offset and output.

### 2.2 Independent timing check
**LAPTOP:**
```bash
source ~/projects/autonomous-semantic-navigation/ros2_ws/hardware_env.bash
date -u
python3 ~/projects/autonomous-semantic-navigation/scripts/check_hardware_time.py --camera --timeout 45
```
**Expected:** `/scan`, `/odom`, RGB, compressed depth and CameraInfo fresh for 3 s. Limits are 0.5 s for scan/odom and 2 s camera. This measures header age and delivery, not RGB-depth pairing accuracy. **Failure:** source clocks/streams and troubleshoot. **Go:** all fresh. Record sample ages.

## Phase 3 — Sensors and controls before navigation

### 3.1 Hardware preflight
**Purpose:** establish actual data, not just graph discovery. **LAPTOP:**
```bash
cd ~/projects/autonomous-semantic-navigation
source ros2_ws/hardware_env.bash
scripts/lab_diagnostics.py preflight
```
**Expected:** freshness PASS and `odom -> base_link` plus `base_link -> rplidar_link` translations; battery sample, `/cmd_vel` publisher list. TF checker output is bounded; UNKNOWN is not a failure diagnosis. **Failure:** record details and use sensor, clock or TF branches. **Go:** scan/odom/camera freshness and required TF confirmed; sensor checks do not certify stopping or navigation. Battery percentage is 0–1; `power_supply_status` must be interpreted with the message definition, not guessed.

### 3.2 Rates, measurements, calibration
**LAPTOP:**
```bash
timeout 12 ros2 topic hz /scan
timeout 12 ros2 topic hz /odom
timeout 8 ros2 topic echo /scan --once --qos-reliability best_effort
timeout 8 ros2 topic echo /oakd/stereo/camera_info --once --qos-reliability best_effort
timeout 8 ros2 topic info /oakd/rgb/image_raw/compressed -v
timeout 8 ros2 topic info /oakd/stereo/image_raw/compressedDepth -v
```
**Expected:** rates near historical 7.6 and 19.5 Hz, finite range values changing when a visible object moves, calibration dimensions positive and `k[0]`, `k[4]` nonzero. Timeout exit after `hz` is normal; no samples is not. Camera topic info alone is not image data: phase 2 verifies messages, phase 7 checks visual updates. **Failure/recovery:** while docked bringup may stop camera/LiDAR; confirm physical state, services and ask lab operator before `timeout 30 ros2 service call /start_motor std_srvs/srv/Empty '{}'` or `timeout 30 ros2 service call /oakd/start_camera std_srvs/srv/Trigger '{}'`. These start sensors, not drive wheels. Recheck streams and physical safety. **Go:** real changing data, calibration and timely streams. Record rates, range and calibration.

### 3.3 Command ownership and stopping provision
**LAPTOP:**
```bash
timeout 8 ros2 topic info /cmd_vel -v
timeout 8 ros2 topic info /cmd_vel_unstamped -v
timeout 8 ros2 topic echo /wheel_status --once --qos-reliability best_effort
```
**Expected:** identify every publisher by node; known `create3_repub` subscribes to these interfaces. The unused joystick previously published `/cmd_vel`: stop it through its owner, not an indiscriminate kill. Unknown publishers or absent wheel feedback mean NO GO. Inspect field definitions with `ros2 interface show irobot_create_msgs/msg/WheelStatus`. Wheel enabled does not prove movement; wheel disabled does not cancel goals. Demonstrate the software stop only under lab procedure with no active goals; it remains engaged and requires a separately verified release method. Record publisher names, feedback and operator observation.

## Phase 4 — Clean startup

### 4.1 Inspect local process ownership
**Purpose:** prevent duplicates without touching the robot's bringup/discovery. **LAPTOP:**
```bash
cd ~/projects/autonomous-semantic-navigation
scripts/lab_diagnostics.py processes
ps -u "$USER" -o pid,ppid,pgid,args --forest | less
```
**Expected:** no prior project supervisor, its Nav2/semantic children or duplicate depth converters. A ROS daemon and remote Pi drivers are separate; leave them alone. **Recovery:** first Ctrl+C the original launch terminal and wait. If it remains, identify the actual parent and children in `ps`; signal only a confirmed local project PID with `kill -INT PID`, then wait and recheck; if necessary `kill -TERM PID` after review. Replace `PID` by the currently observed numeric PID, never old examples. No automatic `pkill`, process-group kill or `kill -9`. If ownership is uncertain or it refuses to exit, stop and seek help. Check `scripts/lab_diagnostics.py processes` again. **Go:** no conflicting project pipeline; record PID/command/action.

### 4.2 Launch once
**Purpose:** start one supervised stack, initially no mission. **LAPTOP terminal A:**
```bash
cd ~/projects/autonomous-semantic-navigation
set -o pipefail
./turtlebot4_semantic.sh full "$PWD/ros2_ws/maps/lab_remap.yaml" 2>&1 | tee ~/asn-lab-launch.log
```
**Expected:** preflight passes; supervisor starts hardware sensor converters, hardware Nav2 and semantic detector/localizer/coverage/approach/NBV/mission plus RViz. `Semantic stack started disarmed` is intent, not proof of readiness. Keep terminal open; startup errors or an exited terminal are NO GO. `pipefail` preserves a launch failure despite `tee`. This log path is overwritten on a new start: copy the previous log into its evidence folder before restarting. It already starts `hardware_sensors.launch.py`: do not launch a second pipeline. Startup on a slow laptop can take minutes. In **LAPTOP terminal B**:
```bash
cd ~/projects/autonomous-semantic-navigation
source ros2_ws/hardware_env.bash
scripts/lab_diagnostics.py processes
timeout 10 ros2 node list
scripts/lab_diagnostics.py monitor --seconds 15
```
**Expected:** one each sensor converter, semantic nodes and Nav2; mission `IDLE`, NBV disarmed/idle and no active navigation. Status may be `UNKNOWN` if no message arrived: inspect services and terminal A; it is not a pass. A target selection can change NBV's status text, so check `/semantic/nbv/idle_check` later. **Recovery:** inspect `tail -n 80 ~/asn-lab-launch.log`; use troubleshooting. Record process list and startup errors.

### 4.3 RViz
**Purpose:** distinguish display failure from ROS failure. Look for RViz on all workspaces and in `ps`. Test `/map` and `/scan` separately as below. If no RViz process exists and desktop session works, in terminal B:
```bash
source ~/projects/autonomous-semantic-navigation/ros2_ws/hardware_env.bash
LIBGL_ALWAYS_SOFTWARE=1 rviz2 -d "$(ros2 pkg prefix asn_bringup)/share/asn_bringup/config/hardware_semantic.rviz"
```
Only start one extra RViz if the original is absent; a process with no visible window may indicate graphical/display problems. Check `echo "$DISPLAY"` and terminal errors. RViz being open does not establish that data or localization are good. **Go:** map, scan and camera visible and update; otherwise troubleshoot without moving.

## Phase 5 — Map and localization

### 5.1 Load and set current pose
**Purpose:** AMCL matches LiDAR to known map; TF connects `map → odom → base_link` and sensor frames. **LAPTOP/RViz:**
```bash
timeout 10 ros2 topic info /map -v
timeout 10 ros2 topic echo /map --once --field info --qos-durability transient_local
```
**Expected:** map metadata and displayed lab; saved YAML is 0.05 m/pixel, origin `[-14.891,-13.246,0]`. Inspect walls, doors and changed furniture against reality. In RViz set Fixed Frame `map`; enable Map and LaserScan. `base_link` follows the robot body, `odom` tracks smooth wheel-based motion but drifts, and AMCL provides `map → odom` to correct that drift against the saved map. Sensor frames describe where the camera and laser sit on the body; frame markers at the same location can be legitimate, whereas two conflicting parents for the same child are a fault. Click **2D Pose Estimate**, click actual robot position and drag an arrow in its actual forward direction (look at the robot and map landmarks). `(0,0,0)` is appropriate only if physical position and heading truly equal that coordinate; an old saved pose is invalid after moving the robot. **Failure:** missing map, wrong room, moving walls or poor estimate: restore correct map/remap or reset pose; do not move autonomously. Record pose and map version.

### 5.2 TF, scan, uncertainty and costmaps
**LAPTOP:**
```bash
timeout 8 ros2 run tf2_ros tf2_echo map odom
timeout 8 ros2 run tf2_ros tf2_echo odom base_link
timeout 8 ros2 topic echo /amcl_pose --once
timeout 8 ros2 topic info /global_costmap/costmap -v
timeout 8 ros2 topic info /local_costmap/costmap -v
```
**Expected:** transforms print changing timestamps and valid translations/rotations; `/amcl_pose` is finite. In RViz check laser returns overlap wall/obstacle locations throughout the field, robot arrow matches position/heading, global costmap overlays map and local costmap reflects nearby physical obstacles with clearance. In the Displays panel enable `Global Costmap` and `Local Costmap`; add `Map` displays for the topics above if missing. Covariance and particle spread are warnings, not a substitute for visual alignment. **Failure:** no `map → odom` often means AMCL has no initial pose; stale TF, drift or only 'kinda' alignment is NO GO. Reset pose using known landmarks, check clock and remap if environment changed. Record screenshots/pose/covariance and observations. **Go:** aligned and stable while stationary and after any authorized movement.

## Phase 6 — Ordinary Nav2 and safety

### 6.1 Readiness and lifecycle
Nav2’s global planner chooses a route on the global costmap; its local controller follows the route using the local costmap and current obstacles. Costmaps mark occupied/inflated danger regions around obstacles. A drawn path and an active controller do not establish that drive wheels are enabled or that the route is physically clear.

**Purpose:** establish command path and safety settings before any movement. **LAPTOP:**
```bash
for n in amcl map_server controller_server planner_server behavior_server bt_navigator velocity_smoother collision_monitor; do timeout 6 ros2 lifecycle get /"$n"; done
timeout 8 ros2 action list -t
timeout 8 ros2 param get /local_costmap/local_costmap robot_radius
timeout 8 ros2 param get /controller_server FollowPath.vx_max
timeout 8 ros2 param get /controller_server FollowPath.ax_max
timeout 8 ros2 param get /collision_monitor source_timeout
timeout 8 ros2 topic info /cmd_vel -v
timeout 8 ros2 topic echo /navigate_to_pose/_action/status --once --qos-durability transient_local
```
**Expected:** required lifecycle components `active`, `/navigate_to_pose` and `/compute_path_to_pose` available; configured radius 0.22 m, forward max 0.05 m/s, `ax_max` 0.25 and collision `source_timeout` 1.0 s (verify exact runtime; a missing parameter is UNKNOWN). Confirm actual footprint and all command publishers, including joystick; inspect the velocity chain and collision monitor, not just parameter presence. Action status 1/2/3 means accepted/executing/canceling; 4/5/6 terminal; 0 unknown. An empty or absent status does not by itself prove no outstanding goal. In terminal B call read-only idle check:
```bash
timeout 8 ros2 service call /semantic/nbv/idle_check std_srvs/srv/Trigger '{}'
```
**Inspect the configured velocity chain, LAPTOP:**
```bash
for topic in /cmd_vel_nav /cmd_vel_smoothed /cmd_vel /cmd_vel_unstamped; do timeout 8 ros2 topic info "$topic" -v; done
timeout 8 ros2 param get /collision_monitor cmd_vel_in_topic
timeout 8 ros2 param get /collision_monitor cmd_vel_out_topic
timeout 8 ros2 param get /velocity_smoother enable_stamped_cmd_vel
```
The installed Nav2 launch remaps controller/behavior outputs to `/cmd_vel_nav`; smoother and collision monitor should connect through `/cmd_vel_smoothed` to `/cmd_vel`, then `create3_repub`. Verify actual publisher/subscriber names and matching message types at each link. Check `/cmd_vel_unstamped` too: another publisher there can also reach the base. Do not infer command ownership solely from one final topic or a parameter value.

**Expected:** idle_check success true and mission `IDLE`/terminal. If any publisher, goal or stop readiness is uncertain: NO GO. Record outputs. Verify E-stop by approved lab procedure and a controlled expiry test before navigation; do not release without approved procedure. Inspect physical wheel stop and feedback, not just service reply.

### 6.2 Plan without moving
**Purpose:** planner action computes path, unlike `NavigateToPose`. Choose a nearby known-free point by map coordinates; insert actual numeric values for `X` and `Y` below. **LAPTOP:**
```bash
timeout 20 ros2 action send_goal /compute_path_to_pose nav2_msgs/action/ComputePathToPose "{goal: {header: {frame_id: map}, pose: {position: {x: X, y: Y}, orientation: {w: 1.0}}}, use_start: false}"
```
Example syntax uses placeholders; replace them, do not type `X` literally. `use_start: false` uses current TF robot pose. **Expected:** `error_code: 0`, nonempty path, result succeeded; RViz Path `/plan` stays in mapped free space away from walls/obstacles. This sends no navigation goal but does call the planner. **Failure:** no server, no path, occupied goal, bad TF or path through obstacles: NO GO; see troubleshooting. Record chosen coordinates, result, visualization and physical clearance.

### 6.3 Supervised goal and repeatability — MOTION
**Gate:** 0.1–6.2 pass; physical stop ready, lab authorizes this specific test, mission idle, no competing goals; placement/localization verified. In RViz click **Nav2 Goal**, then click/drag to a short clear destination (suggest 0.3–0.5 m, or less if needed) with safe final heading. The robot can move and turn immediately. Operator watches continuously; cancel immediately on deviation and use independent stop if necessary. Observe actual physical motion and arrival, not only Nav2 status. Measure tape distance between commanded goal landmark and base center, and heading difference using floor marks/protractor; record goal frame/pose, actual, error and time. For ordinary goal cancellation use RViz Navigation2 panel **Cancel Goal**; then confirm status terminal AND robot/wheel/odom stationary. If cancellation is missing, delayed or unexpected, use stop provision immediately. Repeat only after explicit authorization for at least 3 short goals in different directions, rechecking alignment and clear space each time. Acceptance: all 3 reach intended free locations, within pre-agreed measured tolerances (propose ≤0.20 m and ≤15°), no collisions, stale sensors, uncommanded motion or unconfirmed stop. Any failure means investigate before repeating; 3 successes remain supervised-lab evidence, not unattended certification.

## Phase 7 — Stationary YOLO

### 7.1 Select and observe
**Purpose:** select one class; selection is not a mission. **LAPTOP:**
```bash
timeout 8 ros2 param get /yolo_detector_node confidence_threshold
timeout 8 ros2 param get /yolo_detector_node confirmation_frames
timeout 15 ros2 topic pub --once /semantic/search/command std_msgs/msg/String "{data: 'find a backpack'}"
timeout 10 ros2 topic echo /semantic/search/target_class --once --qos-durability transient_local
timeout 10 ros2 topic echo /semantic/search/detections_json --once
scripts/lab_diagnostics.py monitor --seconds 20
```
**Expected:** selected `backpack`; JSON includes timestamp, target, `detections`, confidence, `confirmation_count`, `confirmed`. RViz `YOLO detection` should show backpack boxes only once selected; before selection all classes may appear and the separate all-detections topic still contains other classes. If publisher says waiting for subscriber, verify `/search_command_node` and discovery rather than assume selection. Robot must remain physically stopped, mission IDLE and NBV idle. For individual samples rather than the monitor's periodic summary, run on LAPTOP:
```bash
timeout 12 ros2 topic echo /semantic/search/detections_json --field data | tee ~/asn-backpack-detections.txt
```
This prints each received detection JSON; record the confirmation and confidence of 10 consecutive messages, then repeat with the backpack removed. A bounded timeout after printing samples is expected; zero samples is UNKNOWN.

**Acceptance proposal:** 10 consecutive processed frames of a visible unobstructed backpack, record confirmed count and false labels; remove/cover it and confirm `confirmed` becomes false (no false persistent live target) within a few processed frames. Record time to clear and all failures; no claim that a label proves 3D position. **Recovery:** lighting/view, calibration/model or DDS branches; never lower thresholds merely to pass. **Go:** camera and recognition behave consistently enough for localization trials.

## Phase 8 — RGB-D localization

### 8.1 Capture time versus arrival time
**Purpose:** distinguish acquisition-stamp mismatch from arrival delay. **LAPTOP, stack running:**
```bash
scripts/lab_diagnostics.py timing --seconds 30
timeout 8 ros2 topic echo /semantic/perception/status --once
timeout 8 ros2 param get /object_localizer_node max_sync_difference_s
timeout 8 ros2 topic echo /oakd/stereo/camera_info --once --qos-reliability best_effort
```
**Expected:** both streams have samples and nearest received header stamps typically within 0.10 s; note counts above threshold, maximum and sample boundaries. In historical tests some pairs differed by ~0.20 s and were correctly rejected. The utility compares stamps of received RGB/depth, not the actual localizer's pairing buffer; delay from capture to arrival includes clock offsets, network and CPU. Similar header stamps but old arrival age suggests latency/clock issue; large header differences may be missing frames, capture timing or delivery and cannot alone identify cause. Check CPU `top`, rates, terminal log and `scripts/lab_diagnostics.py preflight`. Never increase guard/disable TF to force success. **Go:** repeated localizer output is fresh and rejects unsafe pairs; unresolved mismatch blocks physical semantic mission.

### 8.2 Optical frame, freshness and measurement
**Purpose:** localizer combines target pixels, depth and camera calibration, then transforms the measured point at capture time into `map`. **LAPTOP:**
```bash
timeout 8 ros2 topic echo /semantic/search/detections_json --once
timeout 8 ros2 topic echo /hardware_depth/image_raw --once --field header --qos-reliability best_effort
timeout 8 ros2 topic echo /semantic/perception/target_valid --once
timeout 8 ros2 topic echo /semantic/perception/target_pose --once
timeout 8 ros2 topic echo /semantic/perception/status --once
scripts/lab_diagnostics.py monitor --seconds 30
```
Read `frame_id` from depth header; substitute it as `OPTICAL_FRAME` below, then inspect both static sensor TF and map at current time:
```bash
timeout 8 ros2 run tf2_ros tf2_echo base_link OPTICAL_FRAME
timeout 8 ros2 run tf2_ros tf2_echo map OPTICAL_FRAME
```
A current TF does **not** prove the transform existed at the earlier image stamp; `WAITING: target-frame TF at camera timestamp` in status/log is a failure. Check clocks, duration/ordering of TF, actual frame names and messages; do not use latest TF as a substitute. In RViz enable `Object location` MarkerArray `/semantic/perception/target_markers`, fixed frame map. Measure camera-lens-to-target surface with tape; `scripts/depth_center.py` reports camera-center depth, not distance from the base edge, and backpack surface geometry can differ from center pixel. To record every received pose in a bounded sample rather than just the monitor's latest value, run on LAPTOP:
```bash
timeout 15 ros2 topic echo /semantic/perception/target_pose | tee ~/asn-target-pose-samples.txt
```
Record validity/status during this same stationary trial with the monitor in another sourced terminal. No samples means UNKNOWN; the existence of a recorded old sample is not current validity. Mark 3 known object positions on the floor; for each independently determine map coordinates from surveyed landmarks, record a series of fresh valid `target_pose` positions, mean and spread. Compare XY error against that reference, and camera depth against the independent measurement. Use a pre-agreed tolerance (propose ≤0.15 m XY and depth, spread ≤0.10 m over 10 fresh estimates); include reference-measurement uncertainty. If no surveyed map reference, mark accuracy UNKNOWN, not pass. Remove/cover target: `target_valid` should become false; a retained prior pose or marker is last-known information, **not live confirmation** and must not authorize motion. Check target validity, timestamps and mission lock separately. Historical marker fix is source code evidence only until visible on hardware. **Go:** repeated fresh valid readings agree with tape/map reference, clear on loss, no TF/sync rejection or marker ambiguity.

## Phase 9 — Approach preview, no motion

### 9.1 Inspect candidate
**Purpose:** approach node samples around the target at 0.60 m stand-off and uses 0.22 m candidate footprint check plus a static-map straight-line check; static map cannot see new obstacles. **LAPTOP:**
```bash
timeout 10 ros2 topic echo /semantic/approach/status --once
timeout 10 ros2 topic echo /semantic/approach/goal_valid --once
timeout 10 ros2 topic echo /semantic/approach/goal --once
timeout 8 ros2 param get /approach_goal_node stand_off_m
timeout 8 ros2 param get /approach_goal_node clearance_m
```
**Expected:** fresh valid live target, `PREVIEW`, `goal_valid: true`, map-frame goal, markers in RViz `Approach poses`, visibly on the free side of backpack with clearance. Record goal and target coordinates, measured distance and path surroundings. Locked goal is produced only with a mission lock; do not simulate a lock or call `/semantic/approach/send_goal`. Use the goal's x/y in planner-only step 6.2 and inspect path and costmaps in RViz. **Failure:** `NO_GOAL`, stale target, candidate in obstacle, blocked path or disagreement with physical room: NO GO; do not force it. The 0.30 m `target_path_clearance_m` override is not implemented by this inspected node; no promise of that path clearance. **Go:** fresh preview, safe physical stand-off and independently planned obstacle-free path. Candidate checks are sampled and static-map-only; do not treat them as a complete swept-footprint or dynamic-obstacle safety proof.

## Phase 10 — First semantic mission (MOTION)

**CURRENT HARDWARE BLOCKER — DO NOT RUN PHASE 10 YET:** inspected code permits `localized_target_snapshot()` to select the last valid target for up to 12 s after live validity is lost, then `lock_target()` replaces the measurement header timestamp with lock time. A recent snapshot can therefore authorize an approach without current live target confirmation, and the new timestamp can obscure the measurement age. This conflicts with the requested stale-target safety rule. No hardware semantic mission may be started until the design is corrected/reviewed, tests demonstrate loss of live validity cannot authorize unsafe motion, and lab staff approve the resulting behavior. Do not merely lower a parameter, use the refreshed timestamp as proof of freshness, or bypass this gate. Sections below are a future procedure after that blocker is resolved and all earlier gates pass. The robot can still perform phases 0–9 subject to their gates.

### 10.1 Explicit supervised start
**Purpose:** test integrated behavior only after every earlier gate passes and operator explicitly approves this trial. Select backpack as 7.1; verify IDLE and NBV idle, no other Nav2 goal, fresh localization, costmaps, stop and battery. Start monitor in a separate laptop terminal:
```bash
cd ~/projects/autonomous-semantic-navigation
source ros2_ws/hardware_env.bash
scripts/lab_diagnostics.py monitor --seconds 300
```
**MOTION command — may move/search immediately:**
```bash
ros2 service call /semantic/mission/start std_srvs/srv/Trigger '{}'
```
**Expected:** service success only acknowledges starting, not safety or completion. Mission can progress `PREPARING → SEARCHING → STOPPING_SEARCH → LOCALIZING → WAITING_APPROACH → APPROACHING → VERIFYING → SUCCEEDED`; optional inspection states may issue forward/turn goals. NBV status, target validity, map pose, action status and actual robot movement must agree. Search stops and target is locked before approach; a memory snapshot is not a live detection. After the blocker is resolved, verify actual fresh validity and observed behavior; a recent memory snapshot alone is insufficient. **Failure:** unexpected state/motion, no safe approach, stale data, target loss or obstacle: cancel and physically stop immediately; no mission success claim. Record full state transitions, logs, final measured location and operator observation.

### Mission-state interpretation

| Observed state | Meaning / operator action |
|---|---|
| `IDLE` | waiting for explicit start; verify no separate manual goal |
| `PREPARING` | checking target/dependencies and resetting NBV search |
| `SEARCHING` / `RESUMING_SEARCH` | NBV may send navigation goals; watch the robot |
| `SLOWING_FOR_INSPECTION` / `STOPPING_SEARCH` | slowing/canceling search; do not assume stopped |
| `LOCALIZING` | validating RGB-D pose; no pose must be invented on timeout |
| `ADVANCING_FOR_INSPECTION` | code can issue a 0.60 m forward Nav2 recovery goal |
| `CHECKING_TARGET` / `SCANNING_FOR_TARGET` | observe or turn through inspection viewpoints, including ±45° turns |
| `WAITING_APPROACH` | waiting for an approach preview based on the mission target lock |
| `APPROACHING` | mission manager owns the Nav2 approach goal |
| `VERIFYING` | checking result and final position/distance; inspect physical arrival |
| `CANCELLING` | stop/cancel requested, not yet confirmed |
| `SUCCEEDED` / `FAILED` / `CANCELLED` | logical terminal result; verify actions and physical stopping separately |

These are current implementation behaviors to validate after the phase 10 blocker is resolved; automatic forward/turn recovery needs clear space beyond the initial approach path.

### 10.2 Cancellation and stopping
**LAPTOP, cancellation request:**
```bash
timeout 8 ros2 service call /semantic/mission/cancel std_srvs/srv/Trigger '{}'
scripts/lab_diagnostics.py monitor --seconds 30
timeout 8 ros2 topic echo /odom --once
```
**Expected:** mission transitions through `CANCELLING` to `CANCELLED` or an explained terminal state; Nav2 statuses terminal, NBV idle and physical robot plus wheel/odom feedback stopped. Silence/timeout/`stop_unconfirmed` is failure. Cancellation is not an E-stop: use independent stop or the E-stop command at top as required. Do not issue a manual goal while semantic mission is active, canceling or uncertain. Record outcome.

## Phase 11 — Supervised failure and recovery

Do not deliberately disconnect safety sensors or networking during motion. Use stationary tests or an isolated simulation for hazardous interruptions. Do not force a failure by disabling safety guards.

| ID and setup | Expected safe observation / exact check | Recovery and gate |
|---|---|---|
| F01 target absent, stationary | `monitor --seconds 30`: no confirmed target, no valid live pose | restore target; unexpected confirmed result fails |
| F02 cover target after valid pose, stationary | `target_valid` becomes false; last pose is not live | record clearing time; any continued valid stale pose fails |
| F03 RGB-D missing/intermittent, stationary | status WAITING/REJECTED; no fresh valid pose | restore stream; do not relax timing/TF |
| F04 unreachable target, stationary preview | approach status `NO_GOAL` or planner failure | use known-safe target; no direct goal |
| F05 physically blocked route | inspect costmaps and planner-only step 6.2 before motion | no path through blocker; move blocker only after stopped |
| F06 scan interruption/stale clock | simulate only isolated/offline; no physical mission | expect stale-data safety stop; on hardware do not intentionally remove scan while moving |
| F07 ROS/network loss | simulate only isolated/offline, with physical stop plan | never rely on remote E-stop when network lost; actual behavior unverified until separately approved test |
| F08 Nav2 cancellation | supervised ordinary goal, RViz Cancel Goal | verify terminal status and actual stop; stop unconfirmed is fail |
| F09 semantic cancellation | supervised mission, step 10.2 | same, plus NBV idle; no new goal until confirmed |
| F10 NBV does not stop | stop immediately; `monitor`, idle_check | do not proceed; record `stop_unconfirmed` and inspect |
| F11 invalid/stale pose | stationary cover or wait for rejection, 8.2 | valid must clear; no stale pose used as a live authorization |

Each test needs timestamp, setup, expected/actual result, physical stop verification and logs. Simulated outcomes are simulation evidence only.

## Phase 12 — Acceptance record

Copy this table into a session file; use separate entries for ordinary Nav2, recognition, 3 measured target locations, preview, complete semantic missions and safe failures. If stopped early mark NOT RUN, never pass.

| ID | Start robot pose | Target position | Expected | Actual | Localization error | Navigation error | Duration | Warnings/errors | Pass/fail | Notes/evidence |
|---|---|---|---|---|---|---|---|---|---|---|
| NAV-01 | | n/a | short safe goal | | n/a | | | | | |
| SEM-01 | | | detect, localize, preview, safely approach | | | | | | | |

**Current blocker:** No semantic mission acceptance is possible while the stale-snapshot behavior in phase 10 remains unresolved. The candidate footprint/path checks in phase 9 are not complete swept-footprint proofs.

**Proposed supervised acceptance:** at least three ordinary goals in different directions; at least three independent target positions with 10 fresh samples each; three supervised full missions from different clear starts; all meet pre-agreed position/yaw tolerances, no collisions, unsafe stale data or unknown stop, and appropriate target-loss/cancellation failures behave safely. Failures are recorded, fixed and the affected test repeated; do not silently discard them. One demonstration proves only that one run worked; repeated supervised results are not proof of unattended operation.

## Phase 13 — Shutdown and documentation

### 13.1 Cancel, stop and save
**Purpose:** prevent orphaned goals/nodes. In terminal B use phase 10.2 if a mission may be active; cancel an RViz goal in Navigation2 panel. Confirm action status terminal, NBV idle, robot and feedback stopped. If uncertain use physical intervention and E-stop. Then:
```bash
cd ~/projects/autonomous-semantic-navigation
source ros2_ws/hardware_env.bash
scripts/lab_diagnostics.py evidence
```
Evidence directory contains bounded command output, semantic samples, failures and the launch-log tail; terminal A log is `~/asn-lab-launch.log`. To preserve its full contents, replace the example evidence directory below by the one just printed, then run on LAPTOP:
```bash
cp -- ~/asn-lab-launch.log /absolute/path/to/printed/evidence/directory/launch_full.log
```
The destination is a placeholder; use the actual existing output directory. Review for private data before sharing. Stop supervisor with Ctrl+C in terminal A, wait; `scripts/lab_diagnostics.py processes` and step 4.1 identify leftovers. Never blindly kill the robot's service or discovery. Record what remains.

### 13.2 Power down
On the robot, follow lab/Create 3 power-off procedure; do not assume Pi shutdown powers down the base. **LAPTOP:**
```bash
ssh ubuntu@192.168.77.1
```
**ROBOT, only after stopped and authorized:**
```bash
sudo shutdown -h now
```
SSH disconnects as Pi halts. Wait for shutdown and power off Create 3 using the lab's model-specific procedure; do not unplug during disk writes. Disconnect Turtlebot05 in the laptop Wi-Fi menu when done. If hardware shutdown is uncertain, ask the lab operator rather than guess.

### 13.3 Report and version control
Append actual measured outcomes, failures and evidence paths to `hardware_validation.md`; do not rewrite old observations as new passes. **LAPTOP:**
```bash
git status --short
git diff -- hardware_validation.md
git diff --check
```
Review all intended source/doc changes and avoid credentials, recordings and unrelated user changes. If authorized and reviewed, stage explicit paths with `git add -- path/to/file` and commit with `git commit -m "Document hardware validation"`; do not use `git add -A` on this working tree. A commit is local and does not upload.

## Laptop versus robot quick reference

| Task | Where | Command |
|---|---|---|
| ROS setup | each laptop shell | `source ~/projects/autonomous-semantic-navigation/ros2_ws/hardware_env.bash` |
| Clock synchronization | laptop, motion stopped | `./turtlebot4_sync_time.sh` |
| Robot status | robot SSH | `hostname; date -u; systemctl is-active turtlebot4.service` |
| Full launch | laptop | `./turtlebot4_semantic.sh full "$PWD/ros2_ws/maps/lab_remap.yaml"` |
| Diagnostics | laptop | `scripts/lab_diagnostics.py --help` |
| Emergency software stop | laptop; network dependent | `./turtlebot4_emergency_stop.sh` |
| Mission start | laptop; **MOTION** | `ros2 service call /semantic/mission/start std_srvs/srv/Trigger '{}'` |
| Mission cancel | laptop; does not guarantee stop | `ros2 service call /semantic/mission/cancel std_srvs/srv/Trigger '{}'` |

# Ethernet investigation note — 19 November 2026

At approximately 16:37 MST, the laptop had `192.168.78.2/24` on `eno1` and the robot had `192.168.78.1/24` on `eth0`; SSH and ping worked. The laptop used `ASN_DISCOVERY_SERVER=192.168.78.1:11811`. The robot's separate `discovery.service` was active on UDP 11811 and the camera container was running. These checks did not establish working camera communication.

Fresh graph checks were inconsistent and omitted the OAK-D topics. In a simultaneous 30-second passive monitor run, both the Pi and laptop received zero compressed RGB and depth messages. The Pi's non-interactive `/etc/turtlebot4/setup.bash` sets `ROS_SUPER_CLIENT=False`; set `ROS_SUPER_CLIENT=TRUE` **after** sourcing it when inspecting the complete graph, while still checking actual messages independently. The camera container held the `fastrtps_port7439_el` lock and had a full UDP 7436 receive queue with drops. Do not delete that live lock. These observations do not distinguish a stalled camera pipeline from a participant/discovery failure; the root cause and corrective action remain unverified.

The Pi was roughly 0.4 seconds ahead in a coarse SSH timing check with approximately 0.9 seconds round trip; this is not precise enough to validate capture ages or transport delays. Do not compare ages across hosts until clock offset is measured accurately. Before any service restart or network change, obtain the operator's approval, confirm physical stationarity and absence of active goals, and preserve Wi-Fi recovery access. Do not start a mission or send velocity commands during these checks.

**Partial camera recovery, 16:42–16:44 MST:** With operator confirmation that the robot was stationary, no goals were active, and an independent stop was available, the camera service stop/start was attempted but no request was sent because `/oakd/stop_camera` was unavailable. The existing `/oakd_container` (PID 14198 at the time) received SIGTERM but did not exit after 15 seconds. After separate approval it was force-stopped, and a camera-only `ros2 launch turtlebot4_bringup oakd.launch.py camera:=oakd_lite` was started under a separate launch process. These PIDs are historical; never reuse them blindly. The separate camera launch is **not** managed by `turtlebot4.service`. Before a future bringup restart, identify and safely manage it to prevent a duplicate camera launch. Log: `/tmp/asn_oakd_camera_relaunch_20261119.log` on the Pi.

The next simultaneous 30-second monitor measured Pi RGB 151 messages (5.02 Hz, median/p95 capture age 0.129/0.156 s) and depth 150 (4.98 Hz, 0.141/0.174 s). RGB/depth nearest capture-stamp differences had median and p95 approximately 1.7 ms; no within-stream capture-stamp gap exceeded 0.3 s. This cannot establish zero camera-internal frame loss. Stereo CameraInfo, `/scan`, `/odom` and dynamic TF were received on the Pi. The laptop received zero RGB/depth messages, so Ethernet camera recovery and cross-host delay are **not validated**. Ethernet discovery UDP traffic was observed in both directions; no DDS/network setting was changed. The reason the original container stopped responding and the laptop discovery problem remain unresolved. This is a temporary partial recovery, not a validated startup procedure.

**Ethernet recovery, 16:46 MST:** With separate operator approval, the Pi's independent discovery server was restarted once using `sudo -n systemctl restart discovery.service`; `turtlebot4.service` was not restarted. The new server bound UDP 11811. Subsequent fresh probes received `/scan`, `/odom`, dynamic TF and calibrated stereo CameraInfo on both devices, and the laptop resolved `base_link -> rplidar_link`. A simultaneous 30-second check recorded Pi RGB/depth 5.03/4.99 Hz (median capture ages 0.128/0.142 s) and laptop 4.85/4.82 Hz (0.198/0.213 s); laptop startup discovery accounts for part of the whole-window rate. Of the Pi frames in the overlapping timestamp interval, 117/117 RGB and 116/116 depth timestamps also appeared on the laptop. No laptop capture-stamp gap exceeded 0.201 s. Nearest laptop RGB/depth capture timestamps differed by 1.5 ms median, 1.68 ms p95. A persistent SSH clock probe estimated the Pi approximately 74 ms behind the laptop; time offset should be rechecked in each session. Packet capture showed large datagrams from the camera container's UDP socket on `eth0` to `192.168.78.2` and no packets addressed to that laptop on `wlan0` during the sample. This establishes the observed stream path, not a permanent Wi-Fi interface restriction.

For a laptop check, `export ASN_DISCOVERY_SERVER=192.168.78.1:11811` **before** `source ros2_ws/hardware_env.bash`, then run `python3 scripts/robot_message_latency_monitor.py --seconds 30 --output /tmp/asn_laptop_check.csv`. On the Pi source `/etc/turtlebot4/setup.bash`, then set `ROS_SUPER_CLIENT=TRUE` and run the same monitor with `--role robot`. These checks are passive; preserve distinct output files. The two service/process interventions above were specific, individually approved recovery actions, not a routine startup recipe. Camera launch ownership remains temporary: the separate `oakd.launch.py` process must be accounted for before any future `turtlebot4.service` restart, and a durable managed startup has not been validated. The underlying cause of the stuck camera container and stale/incomplete discovery remains unproven.

**Managed camera and Ethernet configuration, 19 November 2026:** The standalone camera launcher was stopped gracefully; only after its container exited, `turtlebot4.service` was restarted with operator approval. One OAK-D container subsequently started in `/system.slice/turtlebot4.service`, and camera preflight passed. The laptop NetworkManager profile `ASN TurtleBot Ethernet` saves `192.168.78.2/24` on `eno1` with autoconnect priority 100 and no default route. On the Pi `/etc/netplan/99-asn-ethernet.yaml` sets `eth0` to `192.168.78.1/24` with DHCP disabled; Wi-Fi was retained. The project hardware environment now defaults to `192.168.78.1:11811`; `ASN_DISCOVERY_SERVER` still overrides it. Neither profile was activated during the working session and no reboot was performed: persistent activation after reboot is **not yet verified**.

For a stationary startup after checking there are no existing project processes, use two laptop terminals in the project root:

```bash
source ros2_ws/hardware_env.bash
ros2 launch asn_bringup navigation.launch.py hardware:=true "map:=$PWD/ros2_ws/maps/small_room.yaml" use_rviz:=false
```

```bash
source ros2_ws/hardware_env.bash
ros2 launch asn_bringup semantical_navigation_hardware.launch.py enable_perception:=true use_rviz:=false
```

These launches were running during the test; do not start duplicates. The perception-only launch omits the mission manager and NBV goal node. Set the actual robot initial pose through RViz only after physically verifying its position and heading: until then AMCL cannot provide `map -> odom` and Nav2's global costmap will wait. Never invent a pose. Nav2's collision monitor output was verified on `/nav2_validation_cmd_vel` with no subscriber; this is deliberately isolated from motor `/cmd_vel`, so this procedure does not enable robot motion. No navigation goal or semantic mission was sent.

During a 30-second measurement with Nav2 starting and perception running, Pi RGB/depth rates were 4.85/4.81 Hz (median capture ages 0.130/0.145 s); laptop rates were 4.71/4.67 Hz (0.193/0.208 s). Of Pi frames in the overlapping timestamp interval 124/124 RGB and 123/123 depth were received on the laptop; maximum laptop capture-stamp gap was 0.200 s. Rates include initial discovery. The planned 30-minute baseline was stopped at the user's request after approximately 53 seconds; it does not demonstrate long-term stability. Discovery-server socket drops increased from 249 to 6270 around stack startup and stayed at 6270 in the subsequent 30-second sample. The cause remains unproven; do not assume a buffer change fixes it. Preserve logs and verify safety and actual ROS data before any further recovery.

In this particular run, the initial pose was not available before the global costmap's timeout, and `lifecycle_manager_navigation` reported that Nav2 bringup aborted. Loading the map and starting processes are therefore not a Nav2-ready result; after the operator supplies the real initial pose, inspect and recover the navigation lifecycle and verify it is active. An RViz window was started with the Nav2 view, but its log reported a GLSL map shader error; whether the map is usable on the display is unverified. Do not choose a pose from a blank or unverified display.

