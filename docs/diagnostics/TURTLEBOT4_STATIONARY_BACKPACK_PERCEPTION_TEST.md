# TurtleBot 4 — Stationary backpack detection and RGB-D localization test

**Purpose:** Run the *updated semantic perception pipeline* on the real TurtleBot 4 **without launching Nav2, NBV search, the mission manager, or approach-goal execution**. Select `backpack`, watch YOLO and 3D localization, record the new matching/history warnings, and preserve evidence from the lab.

**Use after:** `TURTLEBOT4_RGBD_RATE_DIAGNOSTIC_RUNBOOK.md` (first measure the camera's baseline rates, without introducing extra load).

**Robot:** `turtlebot05`, TurtleBot 4 Lite with OAK-D Lite, `192.168.77.1`  
**Laptop:** Ubuntu 24.04, ROS 2 Jazzy  
**Repository:** `~/projects/autonomous-semantic-navigation`  
**Mode:** Stationary RGB + depth + YOLO + 3D localizer; **no autonomous movement**.

> **Safety boundary:** The commands in this guide launch only perception and sensor conversion; they do not send velocity or navigation goals. This does **not** make the robot physically incapable of moving if some *other* process or operator still controls it. Confirm no existing goals/teleop, keep an independent physical stop available, and use a lab-approved immobilization/E-stop procedure if zero movement must be guaranteed. **Do not release an engaged E-stop during this test.** Stop testing if action ownership or physical stillness is uncertain.
>
> **Source version:** This guide uses inspected repository launch interfaces plus the user's report of a newer, locally modified RGB-D pipeline. The `target_observation_json` output and new parameter names must be verified in the **actual local checkout**; GitHub `main` may not include the uncommitted Codex changes.

## 0 — One-page lab sequence

- [ ] Complete the separate camera-rate diagnosis **before** launching YOLO.
- [ ] Robot physically stationary and charged; stop/control ownership known; no active Nav2 goal or teleop.
- [ ] Check ROS connection, clocks, RGB, compressed depth, TF, and existing project processes.
- [ ] Build the updated laptop packages and confirm `target_observation_json` exists in source.
- [ ] Start **one** depth decoder pipeline if none exists.
- [ ] Start semantic **perception-only** with `enable_perception:=true`, `enable_full_stack:=false`, `use_rviz:=false`, `map_frame:=odom`.
- [ ] Select `find a backpack` (this selects an object class; it does **not** start motion).
- [ ] Record detections, combined 3D observations, synchronization counters, warnings, and known object distance.
- [ ] Cover/remove the backpack, then reveal it; verify freshness/expiry and absence of fake 3D observations.
- [ ] Shut down only the launch terminals created during this experiment and save logs.

## 1 — Preparation (LAPTOP, Terminal A)

Connect the laptop's TurtleBot Wi-Fi adapter to `Turtlebot05`. Run:

```bash
cd ~/projects/autonomous-semantic-navigation
source ros2_ws/hardware_env.bash

ip route get 192.168.77.1
ping -c 3 -W 2 192.168.77.1
scripts/lab_diagnostics.py connection
scripts/lab_diagnostics.py processes
```

**Interpretation:** Ping and node discovery alone do not prove image publication. Review the process list. Identify any previous `turtlebot4_semantic.sh full`, Nav2, mission manager, YOLO, or duplicate image decoders. If any previous action/goal is unknown, **do not proceed**. Close only an identified previous project launch through its own terminal after confirming it is inactive and the robot is physically stopped. **Never use broad `pkill` commands to clean up the robot.**

Create a unique evidence folder:

```bash
export SESSION_DIR="$PWD/results/stationary_backpack_$(date -u +%Y%m%dT%H%M%SZ)"
mkdir -p "$SESSION_DIR"
printf '%s\n' "$SESSION_DIR" > /tmp/asn_stationary_backpack_session_dir
date -u | tee "$SESSION_DIR/start_utc.txt"
git status --short | tee "$SESSION_DIR/git_status_before.txt"
git rev-parse HEAD | tee "$SESSION_DIR/git_head.txt"
```

In **every new laptop terminal**, first run:

```bash
cd ~/projects/autonomous-semantic-navigation
source ros2_ws/hardware_env.bash
export SESSION_DIR="$(cat /tmp/asn_stationary_backpack_session_dir)"
```

### Stationary/stop check

A person must verify the robot is physically stationary and cannot be inadvertently commanded by a prior process or joystick. If your lab authorizes use of the project's **software** Create 3 E-stop for a stationary experiment, the optional command is:

```bash
# OPTIONAL, ONLY with operator approval and confirmed inactive goals:
./turtlebot4_emergency_stop.sh
```

That command changes robot state, depends on SSH/DDS, and **does not cancel goals**. A failed or timed-out response means stop is **unconfirmed**. The independently available physical stop provision remains necessary. Keep any stop engaged until the lab-approved release procedure, **after** the test. If the E-stop or docking policy disables sensors, document that; do not quietly bypass the stop for better data.

## 2 — Check actual camera data and timestamps (read-only)

**LAPTOP, Terminal A:**

```bash
python3 scripts/check_hardware_time.py --camera --timeout 25 \
  2>&1 | tee "$SESSION_DIR/camera_time_preflight.txt"

ros2 topic info /oakd/rgb/image_raw/compressed -v \
  | tee "$SESSION_DIR/rgb_topic_info.txt"
ros2 topic info /oakd/stereo/image_raw/compressedDepth -v \
  | tee "$SESSION_DIR/depth_topic_info.txt"

# The --qos-reliability option is supported by `ros2 topic echo`, not by `ros2 topic hz` here.
timeout 12s ros2 topic echo /oakd/rgb/image_raw/compressed \
  sensor_msgs/msg/CompressedImage --once --field header \
  --qos-reliability best_effort

timeout 12s ros2 topic echo /oakd/stereo/image_raw/compressedDepth \
  sensor_msgs/msg/CompressedImage --once --field header \
  --qos-reliability best_effort
```

**Expected:** Fresh RGB and depth headers, correct wall clock. If either camera topic has no messages, do not treat this as a 0 Hz performance result or continue to localization. Follow the separate camera diagnostic runbook first. **Do not restart camera services or synchronize clocks during active goals.**

Before attempting 3D output, inspect the camera frame and TF. We use `odom` for this test because a perception-only launch does **not** start AMCL (`map → odom` may be absent):

```bash
timeout 8s ros2 run tf2_ros tf2_echo odom base_link
# For camera optical TF, substitute the ACTUAL frame_id displayed in the depth header above:
# timeout 8s ros2 run tf2_ros tf2_echo odom <actual_depth_optical_frame_id>
```

If TF to the depth optical frame at **capture time** is missing, you may still test 2D YOLO but cannot claim 3D localization. `odom` coordinates are **diagnostic**, not globally map-fixed and **must never be used as map-frame approach goals**.

## 3 — Build and verify the updated local code (NO robot commands)

Only do this when the previous project launch has ended or is known not to use the files being rebuilt.

**LAPTOP, Terminal A:**

```bash
cd ~/projects/autonomous-semantic-navigation

# Verify this checkout actually includes the new atomic observation output.
rg -n 'target_observation_json|RGBD_MATCH|HISTORY_RESET' \
  ros2_ws/src/asn_semantical_navigation

# Build in the local ROS workspace (not on the Raspberry Pi).
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select asn_semantical_navigation asn_bringup \
  2>&1 | tee "$SESSION_DIR/colcon_build.txt"
cd ..
source ros2_ws/hardware_env.bash
ros2 pkg prefix asn_semantical_navigation
ros2 pkg prefix asn_bringup
```

**STOP if the build fails, or if the `rg` check cannot find the new observation topic.** Fix the local source/build rather than assuming the newer Codex implementation is active. Save build errors. The test result `77 passed, 1 skipped` was reported by Codex; it is not yet proof of the executable launched today.

**Optional offline test rerun** (if you have time, still no robot motion):

```bash
source /opt/ros/jazzy/setup.bash
ROS_LOG_DIR="$SESSION_DIR" \
PYTHONPATH="$PWD/ros2_ws/src/asn_semantical_navigation:$PWD/ros2_ws/src/asn_semantical_navigation_mapless:${PYTHONPATH:-}" \
/usr/bin/python3 -m pytest -q ros2_ws/src/asn_semantical_navigation/test \
  --ignore=ros2_ws/src/asn_semantical_navigation/test/test_flake8.py \
  --ignore=ros2_ws/src/asn_semantical_navigation/test/test_pep257.py \
  2>&1 | tee "$SESSION_DIR/offline_pytest.txt"
```

## 4 — Start depth conversion, only if it is not already running

The Pi's existing TurtleBot driver owns the OAK-D camera. **Do not run another OAK-D driver or `oakd_container`.** The laptop may need one depth-decoding/point-cloud pipeline.

**LAPTOP, Terminal A:**

```bash
ros2 node list | grep -E '^/(hardware_depth_decode|coverage_depth_resize|hardware_depth_cloud)$' || true
ros2 topic info /hardware_depth/image_raw -v
scripts/lab_diagnostics.py processes
```

If the **same** `hardware_depth_decode` node is already running and publishing fresh `/hardware_depth/image_raw`, **do not start it again**. Keep its original terminal identified and continue to Step 5.

If there is **no** existing project decoder and you need one, open **LAPTOP Terminal B**, source the environment + `SESSION_DIR`, then run:

```bash
set -o pipefail
ros2 launch asn_bringup hardware_sensors.launch.py \
  2>&1 | tee "$SESSION_DIR/hardware_sensors_launch.log"
```

**Keep Terminal B open.** This launches laptop image conversion and coverage point cloud, **not** Nav2 or motor control. It does **not** launch a second physical OAK-D driver.

In Terminal A, verify one decoder and live output:

```bash
ros2 topic info /hardware_depth/image_raw -v
timeout 12s ros2 topic echo /hardware_depth/image_raw \
  sensor_msgs/msg/Image --once --field header \
  --qos-reliability best_effort
```

If missing, stop at this step and investigate the decoder/camera before starting semantic perception.

## 5 — Launch semantic perception ONLY (LAPTOP, Terminal C)

First verify there is not already a project YOLO/localizer running:

```bash
ros2 node list | grep -E '^/(yolo_detector_node|object_localizer_node|search_command_node|semantical_mission_manager_node|nbv_auto_node|approach_goal_node)$' || true
```

**Expected before starting:** No second YOLO/localizer/search node. If a full semantic stack is active, **do not start a duplicate**. Resolve ownership and exit the full stack safely before continuing.

Open Terminal C, source the environment + `SESSION_DIR`, then launch:

```bash
set -o pipefail
ros2 launch asn_bringup semantical_navigation_hardware.launch.py \
  enable_perception:=true \
  enable_full_stack:=false \
  use_rviz:=false \
  map_frame:=odom \
  2>&1 | tee "$SESSION_DIR/semantic_perception_launch.log"
```

**Keep Terminal C open.** This runs target selection, RGB preview, YOLO, object localizer and coverage. With `enable_full_stack:=false`, this launch does **not** start the mission manager, NBV auto, approach planner or Nav2. With `use_rviz:=false`, it avoids adding rendering load during performance measurements.

**Do NOT use** `./turtlebot4_semantic.sh full`, `enable_full_stack:=true`, `/semantic/mission/start`, `/semantic/approach/send_goal`, `Nav2 Goal`, or `/cmd_vel` during this experiment.

### Check nodes, parameter values and new topic

**LAPTOP, Terminal A:**

```bash
ros2 node list | grep -E 'yolo_detector_node|object_localizer_node|search_command_node|hardware_depth_decode'
ros2 topic list -t | grep -E '/semantic/(search|perception)/|/hardware_depth/image_raw'

# Should show String on the atomic observation topic in the new local version.
timeout 10s ros2 topic info /semantic/perception/target_observation_json -v

# Record actual runtime values. New param names may differ from older main.
timeout 10s ros2 param dump /object_localizer_node \
  | tee "$SESSION_DIR/localizer_effective_parameters.yaml"
timeout 8s ros2 param get /yolo_detector_node confidence_threshold
timeout 8s ros2 param get /yolo_detector_node confirmation_frames
```

Expected values **according to the Codex implementation report** (verify in the dump): stationary tolerance **0.15 s**, moving/unknown **0.10 s**, sync wait **1.0 s**, capture age **2.0 s**, rolling history **4.0 s**, **3 distinct** RGB and depth observations, max position disagreement **0.45 m**, reset after **2 outliers**. Hardware YOLO confidence **0.40**, **3 consecutive processed frames**.

If `target_observation_json` is missing, investigate the active executable/install path; **do not claim you are running the updated pipeline**. `object_localizer_node` must see camera info + aligned depth; an RGB box alone does not prove the 3D geometry is registered.

## 6 — Select a backpack (NO MOTION)

**At the robot:** Place a clearly visible backpack roughly **0.8–1.5 m from the camera** (measure the actual distance from the camera, not the robot bumper), with no people in front. Keep both robot and backpack stationary. Note position, estimated center range, and orientation. Avoid multiple backpacks during this initial test.

**LAPTOP, Terminal A:**

```bash
# Selects YOLO's COCO class `backpack`, not motion.
timeout 15s ros2 topic pub --once /semantic/search/command \
  std_msgs/msg/String "{data: 'find a backpack'}"

# Confirm the target selector received the request.
timeout 10s ros2 topic echo /semantic/search/target_class \
  --once --qos-durability transient_local
```

**Expected:** `data: backpack`. The YOLO node's detections JSON should progress to `confirmed: true` after three consecutive qualifying processed RGB frames. With no depth it can still detect backpack in **2D**; 3D localization additionally requires three independent valid RGB-depth measurements.

To inspect one detection:

```bash
timeout 15s ros2 topic echo /semantic/search/detections_json --once
```

Look for `target`, `detections`, confidence, `bbox_xyxy`, `confirmation_count`, `confirmed`, and the source RGB capture timestamp.

## 7 — Monitor the improved localizer and save the evidence

Use Terminal A for a simple 60-second read-only summary:

```bash
scripts/lab_diagnostics.py monitor --seconds 60 \
  2>&1 | tee "$SESSION_DIR/semantic_monitor_60s.txt"
```

This older diagnostic helper reports detection/pose/status snapshots, but **may not itself subscribe to the newly added atomic observation or sync-diagnostics topics**. For those, use the next commands.

**LAPTOP, Terminal D** (source environment and `SESSION_DIR`), record the key new topics for 90 seconds. All subscribers are read-only; the `timeout` exit is expected:

```bash
# Start all four subscriptions; collect at roughly the same time.
(timeout -s INT 90s ros2 topic echo /semantic/search/detections_json \
  > "$SESSION_DIR/detections_90s.txt" 2>&1) & P1=$!
(timeout -s INT 90s ros2 topic echo /semantic/perception/target_observation_json \
  > "$SESSION_DIR/atomic_observations_90s.txt" 2>&1) & P2=$!
(timeout -s INT 90s ros2 topic echo /semantic/perception/sync_diagnostics_json \
  > "$SESSION_DIR/sync_diagnostics_90s.txt" 2>&1) & P3=$!
(timeout -s INT 90s ros2 topic echo /semantic/perception/status \
  > "$SESSION_DIR/localization_status_90s.txt" 2>&1) & P4=$!
wait "$P1" "$P2" "$P3" "$P4" || true

printf 'Logs saved in: %s\n' "$SESSION_DIR"
```

Wait until subscribers are running before starting a new exposure/occlusion test. If the logger finishes before your experiment, run it again with a new filename/suffix. A few extra subscribers add load; do not run many large image subscribers simultaneously.

To review progress while the robot remains still, use **another laptop terminal**:

```bash
cd ~/projects/autonomous-semantic-navigation
source ros2_ws/hardware_env.bash
export SESSION_DIR="$(cat /tmp/asn_stationary_backpack_session_dir)"
tail -f "$SESSION_DIR/localization_status_90s.txt"
```

Press `Ctrl+C` to exit `tail -f` (it does not stop the robot or semantic launch).

**Expected diagnostic events** (exact spelling depends on new source):

| Event | Meaning |
|---|---|
| `RGBD_MATCH` | An RGB detection was paired with a depth capture; check the reported `dt` and tolerance |
| `POSITION_ACCEPTED ... 1/3`, `2/3`, `3/3` | A fresh independent 3D observation contributed to the rolling 4 s history |
| `TARGET_LOCALIZED` | Three consistent distinct observations established a validated 3D target position |
| `RGBD_TIMEOUT` | One pending detection expired without eligible depth; previous valid history should be retained |
| `DEPTH_REJECTED`, `TF_REJECTED` | That observation was rejected; check whether history was retained |
| `POSITION_OUTLIER` | A position disagreed with the current cluster; check first versus second outlier |
| `POSITION_EXPIRED` | A previous observation exceeded the 4 s rolling history window |
| `HISTORY_RESET` | A full reset occurred; the log must give a reason and previous count |

Inspect the *actual* atomic JSON for target class, measurement association, original capture stamps, `odom` frame, live validity and sequence identifiers. Do not assume a retained position is fresh merely because it still appears on a marker.

### Suggested three stationary trials

1. **Visible backpack, 60 s.** Note how long until the first `TARGET_LOCALIZED`, the maximum `count/3`, and the measured versus estimated distance. Keep position fixed.
2. **Temporary occlusion/removal, 20–30 s.** Hide the backpack without touching the robot; expect no new valid 3D measurement, and eventually loss of **live** validity. Historical observations may remain visible but must not acquire fresh timestamps. Reveal the backpack and log recovery.
3. **Second position, 60 s.** With the robot fully still, move the backpack to another measured location, then allow a fresh set of confirmations. Check that old/new positions are not silently combined. If this causes repeated spatial contradictions or resets, save the warnings rather than loosening thresholds mid-test.

Optionally repeat with the backpack closer to the edge of the camera view to look for RGB/depth registration errors. Do not adjust confidence, timestamp tolerance, FPS, QoS or depth-processing settings during the baseline trial.

## 8 — Validate rates and inspect results (still stationary)

**LAPTOP, Terminal A:**

```bash
scripts/lab_diagnostics.py timing --seconds 30 \
  2>&1 | tee "$SESSION_DIR/perception_load_rgbd_timing_30s.txt"

grep -E 'RGBD_MATCH|POSITION_ACCEPTED|TARGET_LOCALIZED|RGBD_TIMEOUT|DEPTH_REJECTED|TF_REJECTED|POSITION_OUTLIER|POSITION_EXPIRED|HISTORY_RESET' \
  "$SESSION_DIR/semantic_perception_launch.log" \
  | tail -n 100 > "$SESSION_DIR/interesting_perception_events.txt"

# Read-only check that no mission or movement-capable semantic nodes started as part of this test:
ros2 node list | grep -E 'mission_manager|nbv_auto_node|approach_goal_node|controller_server|bt_navigator' || true
```

An empty final grep is expected when no unrelated navigation process is active. If any movement-related node appears, it may belong to an **existing independent stack**; do not infer ownership from its presence or absence. Investigate before continuing.

**Record results:**

| Metric | Trial 1 | Trial 2 | Trial 3 |
|---|---|---|---|
| Start UTC | | | |
| Backpack actual camera range (m) | | | |
| YOLO confirmation achieved? | | | |
| Valid RGB-depth matches | | | |
| Maximum 3D history count | | | |
| Time to first live 3D localization (s) | | | |
| 3D frame (`odom` expected) | | | |
| Estimated object range / position | | | |
| Depth timeouts | | | |
| TF failures | | | |
| Position outliers | | | |
| Full history resets + reason | | | |
| Live validity expires after occlusion? | | | |

**Pass criteria for this limited test:** (1) clear 2D backpack detection; (2) if depth and historical TF are available, three **independent, consistent** 3D observations; (3) one missing depth/TF sample does not wipe valid unexpired history; (4) stale/occluded object does not keep getting newly authorized live observations; (5) no movement occurred. **A pass here is NOT permission to start semantic approach or autonomous motion.**

## 9 — Common problems

| Symptom | Check / next action |
|---|---|
| Camera headers absent | See camera-rate diagnostic runbook; camera may be stopped on dock or after power loss. Do not blindly restart. |
| `/hardware_depth/image_raw` absent | Sensor converter missing, wrong topic, stale OAK-D or DDS/QoS. Verify there is exactly one `hardware_depth_decode`. |
| YOLO node absent / model error | Inspect `semantic_perception_launch.log`, `.venv-perception`, and model cache; do not trigger unplanned online downloads. |
| Selected target is not `backpack` | Inspect `/semantic/search/target_class`, `/search_command_node`, and actual YOLO classes. |
| Detections visible but never `confirmed` | Check 0.40 confidence, 3 consecutive processed frames, lighting and actual model class. |
| 2D works, no 3D status | Inspect CameraInfo, aligned image dimensions, depth encoding, timestamp mismatch and `odom → camera_optical_frame` TF at capture time. |
| `TF_REJECTED` or missing `odom` TF | Verify robot clock, odometry and real camera optical frame. Never fabricate TF or use latest TF to hide capture-time failures. |
| `target_observation_json` topic absent | The new locally modified code may not be built/loaded. Check `rg`, `colcon` output and node logs. |
| `HISTORY_RESET` repeating | Inspect the exact `reason`, prior count and individual timestamp/geometry warnings; do not remove safety checks. |
| No ROS data after E-stop/docking | Record whether the stop/dock policy intentionally disables camera streams; do not release safety mechanisms just to recover images. |
| Robot moves or unknown goal becomes active | **Stop experiment; operator uses independent stop provision.** Do not rely on `Ctrl+C` of a monitor to stop motion. |

## 10 — Shutdown (do not stop Pi drivers)

1. Confirm the robot is physically stationary. Keep any lab-approved E-stop engaged until the lab-authorized release procedure.
2. In **Terminal C**, press `Ctrl+C` on `semantical_navigation_hardware.launch.py` and wait for its child processes to end.
3. In **Terminal B**, press `Ctrl+C` on `hardware_sensors.launch.py` **only if you started that instance**. If the converter existed beforehand, leave the prior owner's process alone.
4. Stop any remaining diagnostic `tail -f` by `Ctrl+C`; note that diagnostic subscriptions never controlled movement.
5. From Terminal A, save and review:

```bash
cd ~/projects/autonomous-semantic-navigation
source ros2_ws/hardware_env.bash
export SESSION_DIR="$(cat /tmp/asn_stationary_backpack_session_dir)"
scripts/lab_diagnostics.py processes \
  2>&1 | tee "$SESSION_DIR/processes_after.txt"
ros2 topic list -t | grep -E '/semantic/perception|/hardware_depth' \
  | tee "$SESSION_DIR/topics_after.txt" || true
date -u | tee "$SESSION_DIR/end_utc.txt"
printf 'Evidence folder: %s\n' "$SESSION_DIR"
```

**Send back:** `semantic_perception_launch.log`, `localizer_effective_parameters.yaml`, `detections_90s.txt`, `atomic_observations_90s.txt`, `sync_diagnostics_90s.txt`, `localization_status_90s.txt`, `semantic_monitor_60s.txt`, and `perception_load_rgbd_timing_30s.txt`, plus the three measured backpack distances and any real-world observations. Also include the **first runbook's** Pi-versus-laptop camera-rate results so we can determine whether the pipeline is software-limited or camera-delivery-limited.

---

**What this session does not test:** Nav2 navigation, map-frame localization through AMCL, swept-footprint clearance, goal authorization, mission cancellation, base watchdog or physical stop performance. Those require separate safety-gated tests. The sole purpose here is reliable, inspectable **stationary perception**.
