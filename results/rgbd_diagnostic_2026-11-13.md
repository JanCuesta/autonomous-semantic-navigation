# TurtleBot 4 RGB-D diagnostic — 13 November 2026

## A. Readiness, hardware and camera configuration

**Conclusion:** The current test is blocked before performance measurement. Both RGB and compressed depth were absent during the 25-second camera freshness check, and the robot's own ROS graph had neither topic. The bringup service and `/oakd` node remained present, but logs show the TurtleBot node sent `oakd/stop_camera` at 18:39:50 and the driver reported `Camera stopped!` and success at 18:40:35 MST. The robot reports `is_docked: true`. Its installed `/opt/ros/jazzy/share/turtlebot4_bringup/config/turtlebot4.yaml` sets `power_saver: true` and states that this disables the camera and lidar while docked. Together these strongly support dock power saving as the reason for the **current stopped state**; the actual internal trigger was not independently traced. No evidence establishes it caused the earlier reduced streaming rate.

- SSH and ping to 192.168.77.1 succeeded; `turtlebot4.service` active. Discovery server active. Active laptop launch used `10.43.77.1:11811`, so checks used that override. `eno1` is 1 Gbit/s; three Ethernet pings 0.107–0.167 ms. Three Wi-Fi pings 5.177–6.741 ms, later two 2.497–2.530 ms. Neither proves which interface carried DDS payload. Wi-Fi signal from `/proc/net/wireless`: -49 dBm, quality 61; instantaneous rates and throughput UNKNOWN.
- Preflight: `/odom` age +0.043 s at output; no `/scan`, compressed RGB, compressed depth or stereo CameraInfo. This was a bounded readiness check, not a throughput test. The graph reported a scan publisher but no scan messages. Camera freshness and TF at camera time cannot be tested. Laptop NTP reports synchronized; Pi reports not synchronized. Separate wall-clock readings were not simultaneous and do not establish offset; clock offset and drift UNKNOWN. Charging state UNKNOWN: battery sample timed out.
- Driver package `ros-jazzy-depthai-ros-driver` 2.12.2-1noble.20260124.211201; DepthAI 2.31.0-1noble.20260121.220544. Installed YAML and live parameter dump both show RGB, left, and right 5.0 fps; RGB 1280×720 configured, left/right 640×480; stereo 1280×720 configured, aligned to RGB, `HIGH_ACCURACY`, LR check and subpixel enabled. Declared settings do not prove actual output geometry or cadence. Stereo `i_max_q_size=30`, RGB 10; queue blocking behavior UNKNOWN. `camera.i_enable_sync=true`, `pipeline_gen.i_enable_sync=false`, and per-stream `i_synced=false` are different parameters; actual installed driver pipeline semantics are unverified.
- At inspection the unbooted MyriadX enumerated on USB 2 at 480M; kernel logs show running Luxonis device at SuperSpeed 18:16:21, and USB disconnect/re-enumeration coincided with the requested stop at 18:40:33–34. This is not proof of an unexpected disconnect or current streaming speed. Earlier historical I/O errors were supplied by user and not causally established here.
- Pi: load 1.00/1.24/1.34, 2.8 GiB available, 55.5°C, `throttled=0x0` while stopped. Laptop: 7.4 GiB available, 1.9 GiB swap used, load 4.51/5.17/6.70; RViz process lifetime-average ~241% CPU, YOLO ~15%, decoder ~1%; sample GPU 0%. Lifetime averages and one GPU sample are not controlled workload measurements. One visible robot OAK-D container and one local decoder; no duplicate camera driver or converter was found, though graph names alone cannot prove absence of all duplicates. Multiple RViz graph nodes share a name and need separate review.

## B. Throughput comparison

The only prior numbers below are user-supplied diagnostic subscriber observations from a different window. They are not internal boundary counts and cannot be subtracted to assign drops. No valid current throughput comparisons were attempted after failed readiness.

| Pipeline stage | Frames | Rate | Delay | Missing/late evidence | Confidence |
|---|---:|---:|---:|---|---|
| Camera/DepthAI | UNKNOWN | UNKNOWN | UNKNOWN | Stopped now; 5 Hz configured | High for stopped state; none for prior rate |
| Pi ROS publication | UNKNOWN | UNKNOWN | UNKNOWN | No camera publisher in robot graph now | High for current graph |
| Laptop decoder input | UNKNOWN | UNKNOWN | UNKNOWN | Prior independent compressed subscriber 2.27 Hz; not decoder callback count | Low for internal stage |
| Laptop decoder output | UNKNOWN | UNKNOWN | UNKNOWN | Prior independent raw subscriber 1.90 Hz; matched observation median arrival difference ~4 ms, not decode time | Low for internal stage |
| Localizer subscription | UNKNOWN for window | UNKNOWN | UNKNOWN | Cumulative callback count 3422; window unspecified | High for reported counter, not rate |
| Accepted RGB-depth pairs | UNKNOWN for window | UNKNOWN | UNKNOWN | Cumulative exact 0, after-wait 0; detection eligibility unspecified | No throughput conclusion |

Previous diagnostic RGB 3.53 Hz, nearest received median difference 2 ms, ~49% beyond 100 ms, and unmatched compressed observations are historical, not validated against current conditions. Timestamp pairing and independent subscribers cannot prove decoder loss.

## C. Root-cause assessment

- **Confirmed:** Current camera intentionally received a successful stop request, camera topics absent both at robot graph and laptop readiness, dock reported true, and configured dock power saver describes disabling both sensors.
- **Strongly supported:** Dock power saving accounts for present camera and lidar inactivity, consistent with configuration, stop log, and dock state. The initiating code path was not proven.
- **Possible:** Previous low rates from stereo production, ROS compression/publication, DDS delivery, executor scheduling or decoder/downstream reception. Heavy RViz CPU is a candidate for an approved controlled test, not proven causation. Subscriber interference and clock offset also remain possible.
- **Unverified:** Which stage reduced the previous depth rate, actual network route for DDS data, source frame counts, transport loss/retransmission, compression/decoding latency, queue drops, active streaming USB speed and physical RGB/depth registration. No conclusion about the 3.53/2.27/1.90 Hz differences can be assigned to a specific stage.

## D. Ranked next steps and corrections

1. **Restore a valid stationary measurement condition with operator approval.** A camera start while docked, or another operator-managed stationary arrangement, may interact with power saver; the exact supported procedure and whether the operator wants the dock state changed must be agreed. Do not undock, move, change power-saver settings, start the camera, or restart services without approval. Benefit: restores observability; risks: sensor starts and power policy interaction. Success: continuous fresh RGB, compressed depth and CameraInfo, valid TF and known clock offset; also resolve absent scan before any navigation. No code correction is justified by the stopped state.
2. **Instrument true boundaries with minimal counters**, after approval for a separately prepared test build and controlled restart. On Pi capture driver output queue callback / compressed ROS publish events; on laptop capture decoder compressed callback, decode success/failure, raw publish and localizer callback. Log capture stamp or device sequence, monotonic event time and cumulative counts; include process/host and dropped-event counters, bounded memory and low-rate summaries. Compare exact stamp/sequence sets over guarded shared capture windows, distinguish per-host monotonic timing and measure clock offset independently. Verify observer overhead with repeated runs. A separate subscriber cannot prove drops inside a process. This improves diagnosis rather than promising higher throughput; logging overhead and build/driver compatibility are risks.
3. Only after measurements, test one supported change targeted to the proven bottleneck. RViz load, compression, DDS QoS or queues must not be altered on the strength of these data. Success requires at least three comparable runs, measured CPU/RAM/GPU and frame/latency distributions, same subscribers and exact conditions, plus before/after counters. Disabling RViz or stopping consumers requires approval; record any intervention and reverse only with authorization.

## E. Synchronization and geometry

Retain the current detection-first design provisionally. The inspected source copies the RGB input header through `rgb_preview_node`, serializes YOLO input timestamps, buffers depth and chooses the closest currently eligible timestamp with earlier-timestamp tie breaking; non-exact pairs wait up to configured 0.75 s and reject gaps above configured 0.10 s. It rejects stale/future captures, resolves expired pending detections before admitting a new depth callback, and queries TF at depth capture time. These are source observations, not successful end-to-end validation. It intentionally ignores out-of-order detections. The installed Python import points to the build copy, which compared byte-for-byte equal to source; the source predates the running process, but in-memory behavior has not been directly proven. No geometry test could be conducted. CameraInfo resolution/frame checks exist but do not prove alignment. Independent physical measurements across depths and image locations remain required.

| Approach | Benefits and limitations |
|---|---|
| Current detection-first | Keeps detection timestamp and allows delayed, bounded nearest matching; already implemented. Cannot restore missing upstream frames; latency includes inference and configured waiting. |
| [ROS 2 message_filters](https://raw.githubusercontent.com/ros2/message_filters/jazzy/doc/index.rst) before YOLO | Timestamp synchronization and queues can simplify pairing; would need careful QoS, bounded slop, buffering and detection timestamp propagation. Cannot restore missing delivery; pre-pairing may discard RGB and retain large images during inference. |
| [RTAB-Map RGBDSync](https://raw.githubusercontent.com/introlab/rtabmap_ros/ros2/rtabmap_sync/src/nodelets/rgbd_sync.cpp) | Provides approximate/exact synchronization, queue and interval parameters and RGB-D output; adds dependencies, conversion and integration cost. It pairs received frames, so no demonstrated upstream rate recovery. |
| [Luxonis DepthAI ROS](https://github.com/luxonis/depthai-ros) camera-side | Potential device grouping may associate frames before transport, but exact support and behavior in installed 2.12.2 must be verified from installed version/source. Grouping can add waiting and still cannot guarantee ROS/network delivery or create frames absent from the sensors. |

No migration is justified until the missing throughput and geometry evidence exists.

## F. Commands, evidence and repeatability

The following commands were run from the repository (the two script implementations and environment file were inspected first). Times and counts above describe this particular session, not repeatable performance results.

```bash
source ros2_ws/hardware_env.bash
export ROS_DISCOVERY_SERVER=10.43.77.1:11811
python3 scripts/lab_diagnostics.py connection
python3 scripts/check_hardware_time.py --camera --timeout 25
ros2 topic info /oakd/stereo/image_raw/compressedDepth -v
ros2 topic info /hardware_depth/image_raw -v
ros2 topic info /oakd/rgb/image_raw/compressed -v
ros2 topic echo /semantic/perception/sync_diagnostics_json --once --full-length
ip route get 192.168.77.1
ip route get 10.43.77.1
ping -c 3 -W 1 192.168.77.1
ping -c 3 -W 1 10.43.77.1
cat /proc/net/wireless
cat /sys/class/net/eno1/speed
date -Ins; timedatectl status; free -h; uptime; nvidia-smi
ssh -o BatchMode=yes ubuntu@192.168.77.1 'date -Ins; timedatectl status; systemctl status turtlebot4.service --no-pager -l; lsusb; lsusb -t; uptime; free -h; vcgencmd measure_temp; vcgencmd get_throttled'
ssh -o BatchMode=yes ubuntu@192.168.77.1 'dpkg-query -W "*depthai*"; cat /opt/ros/jazzy/share/turtlebot4_bringup/config/oakd_lite.yaml; head -12 /opt/ros/jazzy/share/turtlebot4_bringup/config/turtlebot4.yaml'
ssh -o BatchMode=yes ubuntu@192.168.77.1 'journalctl -u turtlebot4.service --since "2026-11-13 18:38:30" --until "2026-11-13 18:41:00" --no-pager; journalctl -k --since "3 hours ago" --no-pager | grep -iE "usb|xhci" | tail -50'
```

On the robot, sourced `/opt/ros/jazzy/setup.bash` and set `ROS_DOMAIN_ID=0`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, `ROS_DISCOVERY_SERVER=127.0.0.1:11811`, `ROS_SUPER_CLIENT=TRUE`; `ros2 node info /oakd`, topic info for the two camera topics and `ros2 param dump /oakd` confirmed the observations. `ros2 topic echo /dock_status --once --qos-reliability best_effort` returned `is_docked: true`. The laptop lacks the DockStatus message type, so that echo must run on the robot. Battery echo timed out. The SSH check in `lab_diagnostics.py` was a single successful BatchMode attempt.

After readiness is restored and the required interventions approved, measure robot-local and laptop-local observations concurrently in three repeated windows, with exact start/end, QoS and participant counts; collect header-stamp and monotonic-arrival sequences, sizes, p50/p95/max gaps, duplicates and exact-stamp correlations. Compare true boundary counters first. Inspect supported Fast DDS statistics and network interface counters without load generation. Quantify baseline with and without the diagnostic observer. Capture camera geometry, actual transport and live USB link. Repeat with a single approved variable changed per comparison. Separate physical geometry trials need known stationary targets and independent distances. A subscriber or unmatched stamp alone cannot isolate internal loss.

## G. One next engineering task

**Next change: add opt-in, bounded boundary telemetry to the decoder and localizer, coordinated with driver-side publication telemetry.** The current republisher is the ROS `image_transport/republish` binary, not project-owned decoder code; replacing it without testing would itself alter the pipeline. First determine whether its installed source exposes noninvasive tracing hooks; if not, prepare an instrumented build of the same component/transport plugin preserving QoS and behavior, not a new synchronization architecture. Instrument driver publication in a separate matching build only if existing tracepoints cannot expose it. Deployment requires an approved controlled restart.

Implementation-and-test prompt:

> Add disabled-by-default, low-overhead, bounded diagnostic telemetry at the existing compressed-depth publisher, decoder callback entry, decode success/failure and raw-publish boundary, and existing localizer depth callback. Preserve transport, QoS, timestamps, queue behavior and matching. Capture source sequence/stamp, host and process ID, monotonic event time, cumulative successes/failures and telemetry drops; do not log image data. Prefer existing tracepoints and avoid replacing the component if possible. Provide offline correlation over guarded windows, handle duplicate stamps and out-of-order arrivals, and report ambiguity instead of asserting loss. Unit-test counter behavior, decode failures, duplicate stamps and correlation boundaries; benchmark overhead with telemetry disabled/enabled. Prepare a deployment and rollback procedure; do not deploy or restart without approval. Once a stationary streaming baseline and clock offset are verified, run at least three matched windows and show actual event counts and latency distributions before proposing any performance fix.
