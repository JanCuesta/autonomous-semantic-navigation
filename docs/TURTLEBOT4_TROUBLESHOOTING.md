# TurtleBot 4 offline troubleshooting

Start with the last failed runbook step. Stop movement and keep the independent physical intervention ready. A command timing out, a missing message or a status not observed means **UNKNOWN**, not healthy. Never disable collision/timeout checks, forge an initial pose, release a stop with goals active, or repeatedly restart/change DDS without evidence. Examples are suggestions for this robot's configured root namespace, not proof of the current robot state.

In every laptop terminal first:
```bash
cd ~/projects/autonomous-semantic-navigation
source ros2_ws/hardware_env.bash
```
`timeout` bounds waiting; exit 124 means timeout. If any step is ambiguous, save `scripts/lab_diagnostics.py evidence` and return to a known stopped state. Full launch already owns sensor converters; never start another copy. SSH commands below are read-only unless explicitly described otherwise.

## 1. Network and boot symptoms

### 1.1 Wi-Fi will not connect
**Cause:** wrong adapter/SSID, credentials or radio off. **Diagnose:** `nmcli -t -f DEVICE,TYPE,STATE,CONNECTION device status`; `nmcli radio wifi`. **Interpret:** identify which adapter is connected to `Turtlebot05`, not merely `asu guest`. **Recover:** use desktop NetworkManager to connect the intended adapter; if guest and robot compete, temporarily disconnect guest. **Verify:** `ip route get 192.168.77.1`; it must use robot adapter. No network changes to Pi.

### 1.2 Ping fails
**Cause:** wrong route, robot AP not booted or Wi-Fi disconnected. **Diagnose:** `ip -br address; ip route get 192.168.77.1; ping -c 3 -W 2 192.168.77.1`. **Interpret:** packet loss or wrong interface is IP-level, not a YOLO problem. **Recover:** reconnect robot Wi-Fi and wait for Pi boot. **Verify:** route and ping again. Ping success doesn't prove DDS.

### 1.3 SSH fails
**Cause:** IP route, Pi boot, credentials or host-key mismatch. **Diagnose:** `ssh -vv -o ConnectTimeout=8 ubuntu@192.168.77.1`. **Interpret:** timeout is transport, authentication denied is credentials, host-key warning needs independent verification. **Recover:** repair the diagnosed layer; do not remove host-key protections indiscriminately or share passwords. **Verify:** `ssh ubuntu@192.168.77.1 hostname`.

### 1.4 SSH works but ROS topics invisible / `ros2 topic list` hangs
**Cause:** wrong sourced environment, DDS graph/daemon or server/network issue. **Diagnose:**
```bash
scripts/lab_diagnostics.py connection
timeout 10 ros2 topic list -t
ssh ubuntu@192.168.77.1 'systemctl is-active turtlebot4.service; pgrep -af "[f]astdds.*discovery|[d]iscovery.*server"'
```
**Interpret:** SSH proves TCP reachability only; ROS discovery/server process is not proof of DDS data delivery. Match domain 0, Fast DDS, server `192.168.77.1:11811`, super client TRUE; test actual scan after graph returns. **Recover:** source `hardware_env.bash`, check route, inspect service logs; bounded `timeout 8 ros2 daemon stop` then `timeout 8 ros2 daemon start` affects the **laptop ROS CLI daemon only**, and may help stale daemon state but is not a fix for broken robot DDS. If still broken capture evidence and ask lab staff; don't cycle speculative environment variables. **Verify:** `timeout 10 ros2 node list` then `python3 scripts/check_hardware_time.py --camera --timeout 45`.

### 1.5 Discovery server appears absent
**Diagnose:** `ssh ubuntu@192.168.77.1 'systemctl status turtlebot4.service --no-pager; ps -ef | grep -i "[d]iscovery"'`. **Interpret:** inspect actual command; process matching can miss alternate naming. **Recover:** check lab bringup procedure and logs `ssh ubuntu@192.168.77.1 'journalctl -u turtlebot4.service -n 80 --no-pager'`; do not restart system services while goals/motion may be active. **Verify:** process, node graph and actual sensor samples all work.

### 1.6 Service active but LiDAR/camera stopped, battery missing
**Cause:** dock policy, stalled drivers, discovery, disconnected devices. **Diagnose:** `timeout 8 ros2 topic info /scan -v`; `timeout 8 ros2 topic info /battery_state -v`; `timeout 8 ros2 topic info /oakd/rgb/image_raw/compressed -v`; `python3 scripts/check_hardware_time.py --camera --timeout 20`. **Interpret:** publisher presence is not received data; dock state must be observed physically. **Recover:** inspect robot and bringup logs, check charge/boot. Only while stationary and after lab approval, request `timeout 30 ros2 service call /start_motor std_srvs/srv/Empty '{}'` and `timeout 30 ros2 service call /oakd/start_camera std_srvs/srv/Trigger '{}'` if appropriate; no drive command. Missing service or denied response is not success. **Verify:** preflight and visual stream; do not assume battery level from stale data.

### 1.7 LiDAR does not spin / camera does not publish
**Diagnose:** physically observe LiDAR safely; `timeout 12 ros2 topic hz /scan`; `timeout 12 ros2 topic hz /oakd/rgb/image_raw/compressed`. **Interpret:** missing physical spin vs no DDS samples are different faults. **Recover:** 1.6, then inspect driver and dock state; do not poke moving sensor. **Verify:** valid samples/rate and camera image change in RViz.

## 2. Clock and TF symptoms

### 2.1 Clock shows old date, timestamps old, odom/scan disagree
**Cause:** Pi, Create 3 and laptop are separate time sources; root cause of historical resets is not established. **Diagnose:** `date -u`; `ssh ubuntu@192.168.77.1 date -u`; `python3 scripts/check_hardware_time.py --camera --timeout 25`. **Interpret:** compare sample age, not raw scan-vs-odom timestamps from different publish moments. Large offset/stale messages invalidate navigation. **Recover:** with all goals canceled and physical stop confirmed, run `./turtlebot4_sync_time.sh`; it stops/restarts bringup and requests sensor start if needed. On failure inspect `ssh ubuntu@192.168.77.1 'systemctl status turtlebot4.service --no-pager'`; do not blindly repeat during motion. **Verify:** `python3 scripts/check_hardware_time.py --camera --timeout 45` and small Pi offset. Capture output.

### 2.2 `map → odom` missing / AMCL cannot localize
**Diagnose:** `timeout 8 ros2 lifecycle get /amcl`; `timeout 8 ros2 run tf2_ros tf2_echo map odom`; `timeout 8 ros2 topic echo /amcl_pose --once`; inspect scan and map. **Interpret:** AMCL needs active lifecycle, map, scan, odometry and a reasonable initial pose. **Recover:** set RViz **2D Pose Estimate** from actual physical location/heading, then inspect laser-wall alignment; if map changed, remap. Never assume (0,0,0). **Verify:** TF updates, AMCL pose exists and scan aligns in multiple wall directions; stationary stability and real-room check required.

### 2.3 Target-frame TF extrapolation
**Diagnose:** `timeout 8 ros2 topic echo /semantic/perception/status --once`; `timeout 8 ros2 topic echo /hardware_depth/image_raw --once --field header --qos-reliability best_effort`; `timeout 8 ros2 run tf2_ros tf2_echo map OPTICAL_FRAME` (replace placeholder with actual depth frame); check timestamp via `scripts/lab_diagnostics.py timing --seconds 30`. **Interpret:** current transform alone doesn't prove availability at image capture time. Negative/old header ages, delayed TF or incorrect optical frame are different causes. **Recover:** correct clock/stream/TF source; don't replace timestamped lookup with latest or weaken checks. **Verify:** status has sustained valid fresh map poses without extrapolation and marker matches physical object.

## 3. Startup, map and navigation symptoms

### 3.1 Prior process refuses to stop / duplicate sensors
**Diagnose:** `scripts/lab_diagnostics.py processes`; `ps -u "$USER" -o pid,ppid,pgid,args --forest | less`. **Interpret:** identify current parent/child and command; robot bringup and discovery are not local ASN children. **Recover:** Ctrl+C the owning terminal, wait; only after confirming a current local project PID run `kill -INT PID`, then if necessary `kill -TERM PID` and recheck. `PID` is a placeholder. Never copy historical PIDs, use broad `pkill`/group signals, or terminate system drivers. If ambiguous stop and ask for help. **Verify:** process list shows no prior pipeline, then only one of each converter after restart.

### 3.2 Nav2 startup hangs / lifecycle nodes inactive
**Diagnose:** `tail -n 100 ~/asn-lab-launch.log`; `timeout 8 ros2 lifecycle get /amcl`; `timeout 8 ros2 lifecycle get /planner_server`; `timeout 8 ros2 lifecycle get /controller_server`; `timeout 8 ros2 topic echo /map --once --field info --qos-durability transient_local`. **Interpret:** waiting for initial pose/map, bad TF, server crash and DDS failure need distinct fixes. **Recover:** check 2.2, time, map YAML and dependencies; do not blindly force activation. **Verify:** required nodes active and `/navigate_to_pose` and `/compute_path_to_pose` listed.

### 3.3 RViz process exists but window absent
**Diagnose:** `ps -u "$USER" -o pid,args | grep '[r]viz2'`; `echo "$DISPLAY"`; `tail -n 80 ~/asn-lab-launch.log`; `timeout 8 ros2 topic info /map -v`. **Interpret:** ROS samples visible with no window suggests desktop/graphics; absent ROS data is a separate problem. **Recover:** check all desktops/window manager and software rendering. Only if no existing RViz process, run the command in runbook 4.3. **Verify:** one window shows map and camera updates. Do not launch duplicate RViz instances to fix DDS.

### 3.4 RViz opens but no map / map is misaligned
**Diagnose:** `timeout 8 ros2 topic echo /map --once --field info --qos-durability transient_local`; `timeout 8 ros2 run tf2_ros tf2_echo map base_link`. **Interpret:** check RViz Fixed Frame `map`, Map display `/map`, topic QoS and actual map. A visible map can still be physically wrong. **Recover:** set 2D Pose Estimate based on current pose; check walls, furniture and current room; remap if geometry has changed. **Verify:** scan overlays several actual walls, correct heading and stable location; otherwise no motion.

### 3.5 Planner cannot find path
**Diagnose:** lifecycle/TF checks above, RViz costmaps, and planner-only command in runbook 6.2 for a nearby known-free point. **Interpret:** start/goal occupied, missing TF, unknown cells, map changes and inactive planner require different remedies. **Recover:** correct pose/map/physical obstruction or choose safe free goal; do not shrink footprint or disable collision monitoring to pass. **Verify:** `error_code: 0`, nonempty visible path, physical clearances.

### 3.6 Path exists but robot does not move
**Diagnose:** `scripts/lab_diagnostics.py monitor --seconds 20`; `timeout 8 ros2 topic info /cmd_vel -v`; `timeout 8 ros2 topic echo /wheel_status --once --qos-reliability best_effort`; `timeout 8 ros2 lifecycle get /collision_monitor`; check terminal A. **Interpret:** no action, stopped wheels, active E-stop, stale scan, competing publishers and obstacle stop are distinct. **Recover:** cancel and physically verify stopped; inspect documented stop/release procedure and action ownership with lab operator. Never bypass E-stop or disable safety to force movement. **Verify:** all gates and an explicitly approved new test.

### 3.7 Robot moves and stops prematurely
**Diagnose:** stop/cancel; inspect `~/asn-lab-launch.log`, `/scan`, `/odom`, `/navigate_to_pose/_action/status` and collision monitor status; visually inspect physical obstacles. **Interpret:** a safety stop can be correct. **Recover:** resolve actual obstacle/stale sensor/localization, not just reset Nav2. **Verify:** fresh streams, safe costmaps and a new authorized supervised trial.

## 4. Perception and semantic symptoms

### 4.1 YOLO does not start
**Diagnose:** `tail -n 100 ~/asn-lab-launch.log`; `ls -l .venv-perception/bin/python ~/.cache/asn/models/yolo11s.pt`; `timeout 8 ros2 node list`. **Interpret:** model file, Python dependencies, startup error and DDS are different faults; fallback model may require a download and offline availability isn't guaranteed. **Recover:** inspect actual log and installed environment; do not install from internet during offline lab without preparation. **Verify:** node present, camera annotated view updates, detection JSON publishes.

### 4.2 YOLO misses target or labels a different class
**Diagnose:** `timeout 8 ros2 param get /yolo_detector_node confidence_threshold`; `timeout 10 ros2 topic echo /semantic/search/detections_json --once`; inspect live image. **Interpret:** hardware launch threshold 0.40, three confirmation frames; confidence is model score, not a guarantee. All-class topic may contain other classes even with target selected. **Recover:** confirm target command/ack, visibility, lighting and orientation; avoid repeatedly lowering thresholds. **Verify:** 10 observed frames and cover/removal test, log false positives/misses.

### 4.3 Depth missing or RGB/depth sync rejected
**Diagnose:** `python3 scripts/check_hardware_time.py --camera --timeout 25`; `scripts/lab_diagnostics.py timing --seconds 30`; `timeout 8 ros2 topic echo /semantic/perception/status --once`; `timeout 8 ros2 param get /object_localizer_node max_sync_difference_s`. **Interpret:** default configured guard 0.10 s; 0.20 s received pairs correctly reject. Similar header stamps but delayed arrival suggests transport/processing/clock issues; measurements cannot by themselves establish root cause. **Recover:** verify both streams, computer load, times, dock state and no duplicate pipeline; do not increase threshold or suppress rejections. **Verify:** sustained valid fresh poses and independently measured distance with no unexplained rejection.

### 4.4 Localization invalid or marker absent
**Diagnose:** `scripts/lab_diagnostics.py monitor --seconds 30`; `timeout 8 ros2 topic info /semantic/perception/target_markers -v`; `timeout 8 ros2 topic echo /hardware_depth/image_raw --once --field header --qos-reliability best_effort`. **Interpret:** target confidence, valid depth, calibration, pairing, camera-time TF and three confirmation observations are all needed. Marker is live only while valid; terminal mission state may clear it. **Recover:** inspect specific WAITING/REJECTED status, correct frame/time, select target; enable RViz `Object location` with Fixed Frame `map`. Confirm runtime code was rebuilt. **Verify:** current `target_valid: true`, recent `target_pose` in `map`, matching ADD marker and physical location. A prior/latched pose alone is not live validity.

### 4.5 No approach candidate
**Diagnose:** `timeout 10 ros2 topic echo /semantic/approach/status --once`; `timeout 10 ros2 topic echo /semantic/approach/goal_valid --once`; check current valid target and map TF. **Interpret:** NO_GOAL can mean static map/footprint or straight path blocked; target may be stale. **Recover:** address real obstruction/localization/map; never call `/semantic/approach/send_goal` during preview, do not shrink safety settings. `target_path_clearance_m` override is not consumed in inspected source. **Verify:** fresh goal/validity and planner-only path, visually safe in current costmaps.

### 4.6 Mission will not start / fails halfway

**Current blocker:** Mission code may reuse a last-valid target for up to 12 s and replace its timestamp at lock. Do not start hardware semantic missions until corrected/reviewed and tested; terminal status alone cannot establish a live target. See runbook phase 10.
**Diagnose:** `scripts/lab_diagnostics.py monitor --seconds 30`; `timeout 8 ros2 service call /semantic/nbv/idle_check std_srvs/srv/Trigger '{}'`; inspect action state, `~/asn-lab-launch.log`. **Interpret:** target missing, NBV active, stale pose, blocked approach, Nav2 failures or unavailable services are different. **Recover:** cancel, verify physical stop, address reported cause; no manual Nav2 goal concurrently. **Verify:** all phase gates and explicit supervised retry. A service success means request accepted, not mission success.

### 4.7 Mission cancellation does not complete / NBV keeps moving
**Act:** use independent physical intervention immediately; then `./turtlebot4_emergency_stop.sh` if communication works. **Diagnose after stopped:** `scripts/lab_diagnostics.py monitor --seconds 30`; `timeout 8 ros2 service call /semantic/nbv/idle_check std_srvs/srv/Trigger '{}'`; `timeout 8 ros2 topic echo /odom --once`; inspect action status and stop result. **Interpret:** `CANCELLING`, no terminal result, `stop_unconfirmed`, missing feedback or timeouts are unsafe UNKNOWN. **Recover:** do not release stop or restart mission; resolve with lab staff. **Verify:** terminal actions, NBV idle, wheel/odom feedback and independent physical observation before any release.

## Compact stop and evidence card

For planned cancellation, use runbook 10.2 (or RViz Cancel Goal for an ordinary goal). In an emergency, intervene physically immediately; do not wait for mission cancellation before requesting the software E-stop:

```bash
# LAPTOP: software E-stop; requires network, remains engaged
cd ~/projects/autonomous-semantic-navigation
./turtlebot4_emergency_stop.sh
# Then cancel any semantic goal; cancellation alone does not confirm stopping
source ros2_ws/hardware_env.bash
timeout 8 ros2 service call /semantic/mission/cancel std_srvs/srv/Trigger '{}'
# After physically stopped: capture bounded evidence
scripts/lab_diagnostics.py evidence
```
