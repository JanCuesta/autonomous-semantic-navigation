# TurtleBot 4 — RGB-D Depth-Rate Diagnostic Runbook

**Goal:** Determine where the observed depth rate falls from the configured ~5 Hz to the ~2 Hz measured on the laptop: **OAK-D/Pi → Fast DDS/Wi-Fi → laptop decoder → laptop consumers**.

**Robot:** `turtlebot05` (TurtleBot 4 Lite, OAK-D Lite), `192.168.77.1`  
**Laptop:** Ubuntu 24.04, ROS 2 Jazzy  
**Repository:** `~/projects/autonomous-semantic-navigation`  
**Scope:** **Stationary, passive tests only.** No navigation, no wheel commands, no mission start, no changes to FPS/QoS or camera configuration.

> **Baseline from previous lab sessions (not new results):** In 30 s, RGB **106 frames / 3.53 Hz**, compressed depth **68 / 2.27 Hz**, decoded depth **57 / 1.90 Hz**; observed matched RGB-depth capture stamps typically differ by **~2 ms**. These are **diagnostic-subscriber observations**, not publisher-level drop counters. The installed camera YAML previously showed RGB/left/right at 5 Hz; check the *current* robot configuration.

## 0. Fast lab checklist (do this in order)

- [ ] Robot is stationary, adequately charged, physically secure, and no mission/goal may command motion. **Do not assume that a motionless robot has no active goal.** If unsure, stop this procedure and resolve with the lab operator.
- [ ] Laptop connects to `Turtlebot05` and has a route to `192.168.77.1`.
- [ ] Interactive SSH works. Automatic SSH may fail merely because password authentication is required.
- [ ] Pi/laptop time and camera stamps are plausible **before** interpreting frame ages.
- [ ] Camera really publishes *new* RGB and compressed-depth messages; node visibility alone is insufficient.
- [ ] Run **Test A (Pi vs laptop, same compressed depth topic)**.
- [ ] Run **Test B (laptop compressed vs decoded depth, same window)**.
- [ ] Run **Test C (RGB comparison)** and inspect load, USB and errors.
- [ ] Fill in the result sheet and use the decision table; **do not change settings while establishing the baseline**.

**Safety:** The robot can remain on the dock for passive tests, but TurtleBot firmware/bringup may stop camera and LiDAR while docked or when power is low. If no camera messages arrive, **do not classify it as a 0-Hz performance problem**. First identify whether the sensor is intentionally off or has crashed. Do not restart it without a separate operator decision. If robot motion starts or an existing goal is uncertain, stop testing.

## 1. Connect (LAPTOP, Terminal A)

Open a laptop terminal and run:

```bash
cd ~/projects/autonomous-semantic-navigation
source ros2_ws/hardware_env.bash

ip route get 192.168.77.1
ping -c 3 -W 2 192.168.77.1
env | grep -E 'ROS_DOMAIN_ID|RMW_IMPLEMENTATION|ROS_DISCOVERY_SERVER|ROS_SUPER_CLIENT'
```

Expected: route through robot Wi-Fi adapter; ping replies; ROS domain 0, `rmw_fastrtps_cpp`, discovery server `192.168.77.1:11811`, super client enabled.

Check SSH **interactively**:

```bash
ssh -o ConnectTimeout=8 ubuntu@192.168.77.1
```

Enter the robot password privately. The shell prompt should change to `ubuntu@turtlebot05`. To leave it, type `exit`.

Set up a **laptop-side result directory** once in Terminal A:

```bash
cd ~/projects/autonomous-semantic-navigation
export TEST_DIR="$PWD/results/depth_rate_lab_$(date -u +%Y%m%dT%H%M%SZ)"
mkdir -p "$TEST_DIR"
printf '%s\n' "$TEST_DIR" > /tmp/asn_depth_rate_test_dir
printf 'Test directory: %s\n' "$TEST_DIR"
date -u | tee "$TEST_DIR/laptop_date_utc.txt"
```

In every **new laptop terminal** used below, re-run:

```bash
cd ~/projects/autonomous-semantic-navigation
source ros2_ws/hardware_env.bash
export TEST_DIR="$(cat /tmp/asn_depth_rate_test_dir)"
```

## 2. Verify robot bringup, clock and camera existence (read-only)

**On robot SSH terminal** (Terminal B):

```bash
source /etc/turtlebot4/setup.bash
hostname
date -u
systemctl is-active turtlebot4.service
ps -eo pid,ppid,comm,args | grep -E '[o]akd_container|[c]omponent_container|[t]urtlebot4-start'
lsusb -t
```

Look for the OAK-D under a USB **5000M / SuperSpeed** path (historically observed; not a current guarantee). A process or USB device existing is **not** proof of image publishing.

**On laptop** (Terminal A):

```bash
date -u
python3 scripts/check_hardware_time.py --camera --timeout 25
```

Expected: Pi and laptop wall clocks reasonably agree, fresh camera stamps if the streams are running. This script is read-only. If the clocks differ by days/months, or the camera stamps are stale/future-dated, **do not trust the timing-age results**. Record that problem separately. **Do not immediately run `./turtlebot4_sync_time.sh`: it restarts TurtleBot bringup and can interrupt a mission.** Clock correction requires confirmed inactive goals, physical stop, and operator approval.

**Robot (Terminal B): identify camera publishers and QoS:**

```bash
timeout 12s ros2 topic info /oakd/rgb/image_raw/compressed -v
timeout 12s ros2 topic info /oakd/stereo/image_raw/compressedDepth -v
```

**Robot (Terminal B): confirm actual frames, not just topics:**

```bash
timeout 12s ros2 topic echo /oakd/rgb/image_raw/compressed \
  sensor_msgs/msg/CompressedImage --once --field header \
  --qos-reliability best_effort

timeout 12s ros2 topic echo /oakd/stereo/image_raw/compressedDepth \
  sensor_msgs/msg/CompressedImage --once --field header \
  --qos-reliability best_effort
```

If either command receives no header: **STOP rate comparison** and go to [Section 7](#7-no-image-messages--camera-crashed--dock-state). You need a live stream first.

> **ROS CLI pitfall:** ROS 2 Jazzy's `ros2 topic hz` on this setup does **not** accept `--qos-reliability best_effort`. The QoS flag above is for `ros2 topic echo`, not `ros2 topic hz`.

## 3. TEST A — Is compressed depth already slow on the Pi, or only on the laptop?

**Purpose:** Compare receipt rates for **the same original compressed-depth topic** at two locations. Run both commands **at almost the same time** for a comparable ~35 s window. This is more informative than Pi and laptop tests performed minutes apart.

Open two laptop terminals, source the laptop environment and load `TEST_DIR` in both (Section 1). One command SSHes into the Pi and writes its output to a laptop file.

**Terminal A — PI-SIDE compressed depth:**

```bash
ssh ubuntu@192.168.77.1 \
  'bash -lc "source /etc/turtlebot4/setup.bash; timeout -s INT 35s ros2 topic hz /oakd/stereo/image_raw/compressedDepth"' \
  2>&1 | tee "$TEST_DIR/A_pi_compressed_depth_hz.txt"
```

**Terminal C — LAPTOP-SIDE compressed depth (start immediately after A):**

```bash
timeout -s INT 35s ros2 topic hz /oakd/stereo/image_raw/compressedDepth \
  2>&1 | tee "$TEST_DIR/A_laptop_compressed_depth_hz.txt"
```

These are subscriptions only; no motor command or parameter changes. Initial discovery can consume part of the window. Ignore the initial warning if samples then arrive, and use the **later stable average rate**. If either receives no samples, write `NO DATA`, not `0 Hz proven at publisher`.

**Record:**

| Test A | Pi-side observed | Laptop-side observed |
|---|---:|---:|
| Compressed depth stable rate (Hz) | ___ | ___ |
| Max observed inter-arrival gap (s) | ___ | ___ |
| Warnings / stopped stream | ___ | ___ |

**Initial interpretation:**

- **Pi ~2 Hz, laptop ~2 Hz:** reduced production/publication or Pi-side subscriber delivery **is already observable at the robot**; inspect OAK-D pipeline, CPU, USB, drivers and dock state first.
- **Pi near configured 5 Hz, laptop ~2 Hz:** investigate **network/DDS and laptop subscriber scheduling** first.
- **Both near 5 Hz:** the prior low rate was transient or workload-dependent; proceed to decoded-depth comparison.
- **Both inconsistent across windows:** look for intermittent camera/restart or changing workload; repeat under controlled conditions.

**Important:** A local `ros2 topic hz` subscriber is not an internal publisher counter. These results **narrow** the fault location, but cannot conclusively prove exactly where frames are dropped.

## 4. TEST B — Does decoded depth fall behind compressed depth on the laptop?

**Prerequisite:** The project's existing sensor pipeline must already be running, with **exactly one** `hardware_depth_decode` node. **Do not launch `hardware_sensors.launch.py` a second time.**

**Laptop, Terminal A:**

```bash
cd ~/projects/autonomous-semantic-navigation
source ros2_ws/hardware_env.bash
export TEST_DIR="$(cat /tmp/asn_depth_rate_test_dir)"

ps -eo pid,ppid,%cpu,%mem,args \
  | grep -E '[i]mage_transport/republish|[c]rop_decimate_node|[p]oint_cloud_xyz_node|[h]ardware_sensors.launch.py'

ros2 topic info /hardware_depth/image_raw -v
```

Expected: one `hardware_depth_decode` publisher; don't confuse obsolete ROS graph entries with live processes.

Run the existing **simultaneous** laptop stream diagnostic:

```bash
scripts/lab_diagnostics.py timing --seconds 30 \
  2>&1 | tee "$TEST_DIR/B_laptop_timing_30s.txt"
```

It reports RGB, compressed and decoded depth samples, capture stamps, exact-stamp overlap and arrival delays. It is a **diagnostic-subscriber sample**, not a direct decoder-internal measurement.

**Record:**

| Test B | Value |
|---|---:|
| RGB rate (Hz) | ___ |
| Compressed-depth rate (Hz) | ___ |
| Decoded-depth rate (Hz) | ___ |
| Interior source / decoded exact-stamp matches | ___ / ___ |
| Source stamps with no observed decoded counterpart | ___ |
| Median compressed → decoded arrival offset (s) | ___ |
| RGB samples lacking depth within 0.10 s | ___ / ___ |

**Interpretation:**

- If compressed-depth delivery to the laptop is healthy but decoded-depth observation is much slower, investigate **decoder input/output, DDS delivery to the diagnostic subscriber, and CPU/queue behavior**.
- If both compressed and decoded are slow, decoder changes alone are unlikely to fix the upstream limitation.
- A **small matched arrival offset** (for example earlier median ~0.004–0.009 s) does **not** prove all input frames were decoded.
- Unmatched stamps **do not by themselves prove decoder loss**: two independent subscribers can miss different samples; messages may be delayed past the test window. Strong attribution needs counters *inside* decoder input and output or a controlled recorded replay.

## 5. TEST C — Check RGB source rate and laptop workload

Repeat Test A for **RGB**, with two terminals running simultaneously.

**Terminal A — PI-SIDE RGB:**

```bash
ssh ubuntu@192.168.77.1 \
  'bash -lc "source /etc/turtlebot4/setup.bash; timeout -s INT 35s ros2 topic hz /oakd/rgb/image_raw/compressed"' \
  2>&1 | tee "$TEST_DIR/C_pi_rgb_hz.txt"
```

**Terminal C — LAPTOP-SIDE RGB:**

```bash
timeout -s INT 35s ros2 topic hz /oakd/rgb/image_raw/compressed \
  2>&1 | tee "$TEST_DIR/C_laptop_rgb_hz.txt"
```

Then inspect current workload. **Robot SSH terminal:**

```bash
uptime
free -h
ps -eo pid,comm,%cpu,%mem --sort=-%cpu | head -n 15
command -v vcgencmd >/dev/null && vcgencmd get_throttled || true
```

**Laptop terminal:**

```bash
uptime
free -h
powerprofilesctl get
ps -eo pid,comm,%cpu,%mem --sort=-%cpu | head -n 15
nvidia-smi
```

Inspect whether RViz is consuming several CPU cores, whether YOLO is running on CPU, and whether the Pi reports throttling or heavy load. **Do not stop any live process just to make a better measurement.** A later RViz-on/off experiment should be separate, documented and authorized once no active mission depends on visualization.

Optional **brief bandwidth observation** (one subscriber, laptop; run only if streams are stable and robot is stationary):

```bash
timeout -s INT 15s ros2 topic bw /oakd/stereo/image_raw/compressedDepth \
  2>&1 | tee "$TEST_DIR/C_laptop_compressed_bw.txt"
```

This reports *bandwidth seen by that subscriber*, not Wi-Fi link capacity or complete publisher throughput.

## 6. Inspect camera parameters, USB and relevant crash logs (read-only)

**Robot SSH terminal:**

```bash
source /etc/turtlebot4/setup.bash

ros2 param get /oakd left.i_fps
ros2 param get /oakd right.i_fps
ros2 param get /oakd rgb.i_fps
ros2 param get /oakd camera.i_pipeline_type

lsusb -t
uptime
journalctl -b -u turtlebot4.service --no-pager \
  | grep -Ei 'oakd|depthai|USB SPEED|Pipeline type|Camera ready|camera stopped|disconnected|input/output error|exception|failed' \
  | tail -80

journalctl -b -k --no-pager \
  | grep -Ei 'usb|xhci|myriad|luxonis|reset|disconnect|under-voltage|throttl' \
  | tail -60
```

A missing parameter name is **not proof that camera FPS is zero**—inspect the installed YAML and ROS parameter list instead:

```bash
ros2 param list /oakd | grep -Ei 'fps|pipeline|align|sync|low_bandwidth'
sed -n '1,220p' /opt/ros/jazzy/share/turtlebot4_bringup/config/oakd_lite.yaml
```

Look particularly for recurring OAK-D disconnect/reconnect, `Device already closed or disconnected`, unexpected camera-stop events, USB-speed changes and heavy Pi load. The prior crash was a real driver/device I/O error, but its cause was **not established**.

## 7. No image messages / camera crashed / dock state

If **RGB or compressed depth is absent** (including no headers in Section 2), **skip Tests A–C** and gather only these read-only facts first:

**Robot SSH:**

```bash
systemctl is-active turtlebot4.service
ps -eo pid,ppid,args | grep -E '[o]akd_container|[c]omponent_container|[t]urtlebot4-start'
lsusb -t
journalctl -b -u turtlebot4.service -n 120 --no-pager \
  | grep -Ei 'oakd|camera|stereo|stop|start|error|fail|usb|power' \
  | tail -60
```

Check whether the robot is docked, battery is low, the camera was intentionally stopped, or the driver crashed. **Do not blindly restart the whole robot or the Pi.** A targeted camera-only stop/start can sometimes recover streaming (as it did in an earlier lab session), but only after the mission/goal state is confirmed inactive, the operator approves, and the relevant driver services are verified. That recovery is **not part of this read-only baseline procedure**.

## 8. Decision table — what to investigate next

| Observation (repeatable) | Most useful next investigation | What it does **not** prove |
|---|---|---|
| Pi compressed depth ~2 Hz; laptop ~2 Hz | OAK-D stereo pipeline, Pi processing, USB, camera driver, dock/power | Exact onboard loss point |
| Pi compressed depth ~5 Hz; laptop ~2 Hz | Fast DDS, Wi-Fi throughput/latency, QoS, laptop subscriber scheduling | That Wi-Fi alone dropped packets |
| Laptop compressed depth ~5 Hz; decoded depth ~2 Hz | Decoder input/output instrumentation, QoS, CPU and subscriber queues | That the decoder dropped 60% internally |
| RGB and compressed depth both decline during heavy CPU load | CPU, message handling, publisher backpressure; controlled workload test | Which process caused slowdown |
| Rates normal after camera restart but worsen later | OAK-D driver/device health, USB errors, thermal/power and load over time | Specific hardware defect |
| Good rates but RGB-depth match ratio still poor | Stamp alignment, different effective FPS, out-of-order delivery, image registration, localizer buffers | A clock mismatch automatically |
| No frames, even though `/oakd` exists | Stream stopped, camera crash, DDS endpoint/discovery, dock/charging behavior | 0 Hz at the sensor hardware |

**Strongest possible follow-up, if these tests remain inconclusive:** add *diagnostic-only* stamped-frame counters at OAK-D publish, decoder input, decoder output and localizer receive. Correlate exact capture stamps with buffered observation windows. Do not change image headers or increase the 0.10 s RGB-depth matching tolerance to hide gaps.

## 9. Repeatability and evidence

Do **at least two comparable windows**, preferably three, before attributing a problem to one stage. Maintain the same dock/power state, camera parameters, YOLO/ROS process set, Wi-Fi connection and visualization load. Record if a stream restarts or clocks jump; discard those windows from rate comparisons. Avoid running multiple redundant high-bandwidth observers at once.

Fill this in after each run:

| Run | UTC start | Dock/charge state | Pi RGB Hz | Laptop RGB Hz | Pi compressed-depth Hz | Laptop compressed-depth Hz | Laptop decoded-depth Hz | Pi CPU/load | Laptop RViz/CPU | Notes/errors |
|---|---|---|---:|---:|---:|---:|---:|---|---|---|
| 1 | | | | | | | | | | |
| 2 | | | | | | | | | | |
| 3 | | | | | | | | | | |

**Save the laptop results directory** printed in Section 1. Robot-side `journalctl` output and settings should be copied into the lab notes; logs may contain private network/host information, so review before sharing publicly. Keep the *raw terminal output*, even if the test fails.

### After the lab: what to send for interpretation

Paste or provide these outputs/files:

1. `A_pi_compressed_depth_hz.txt` and `A_laptop_compressed_depth_hz.txt`
2. `B_laptop_timing_30s.txt`
3. `C_pi_rgb_hz.txt` and `C_laptop_rgb_hz.txt`
4. Pi USB/driver logs, effective camera FPS parameters, and Pi/laptop CPU summaries
5. Whether camera time checks passed, whether camera ever stopped, and whether robot was docked

**Exit criterion for this experiment:** We can say whether low depth rates are **already observed on the Pi**, **appear predominantly between Pi and laptop**, or **appear predominantly after laptop compressed-depth receipt**. We should not claim a specific internal frame-loss cause without corresponding instrumentation. After identifying the likely stage, make **one** controlled change and repeat the baseline. The later YOLO/3D localization and motion-safety tests remain separate.
