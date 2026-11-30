# TurtleBot 4 `turtlebot05` — Connectivity and USB Investigation Handoff

**Status:** Deferred; resume at a later lab session.  
**Robot:** TurtleBot 4 Lite (`turtlebot05`, Raspberry Pi `ubuntu@192.168.77.1`)  
**Laptop:** Ubuntu 24.04 / ROS 2 Jazzy, adapter `wlx7820515043d2`  
**Project:** `~/projects/autonomous-semantic-navigation`  
**Observation dates:** November 17–18, 2026 (Arizona local time); most November 18 tests appear as November 19 UTC in logs.  
**Purpose:** Preserve evidence and next diagnostic actions, **not** declare a confirmed root cause.

## Executive summary

- The robot was historically reliable while charging on a table, but earlier undocking/handling sessions involved loss of Wi-Fi/AP access, LiDAR USB disappearance, OAK-D `X_LINK_ERROR`, and reboots/service recovery.
- A controlled stationary session with laptop and Raspberry Pi loggers **did not reproduce a complete disconnect** during docked, undocked-on-table, lift-from-sides, or floor/distance trials.
- During the floor endurance trial, we **did capture a brief RGB-D frame-rate reduction on both hosts coincident with high ping latency**, while LiDAR remained near its usual rate. The streams recovered automatically.
- The OAK-D Lite currently enumerates over a **USB 2.0 480 Mbps** path behind a VIA USB 2.0 hub. The Pi's USB 3.0 root bus shows no attached devices. Confirm whether this is intentional wiring before changing anything.
- Current Pi uptime was over one day; `vcgencmd get_throttled` returned `0x0`; no matching system journal events were found around the new slowdown. Therefore **neither a Pi reboot nor undervoltage nor a new USB disconnect was demonstrated during that event**.
- Historical kernel logs contain multiple LiDAR, OAK-D, and Realtek USB device disconnect/re-enumeration events on November 17, but some may coincide with deliberate cable reconnections and camera firmware boot transitions.

## Session and experiment records

**Logger session:** `/home/master-jan/handling-20261119T010558Z/` on the laptop.  
**Files:** `laptop.jsonl`, `markers.jsonl`, copied `pi-*.jsonl`, `interim_timeline.txt`; original Pi logs under `/home/ubuntu/handling-logs/`.

Both loggers were verified running on November 18. Laptop and Pi sensor baselines were approximately **7.6–7.8 Hz for `/scan`** and **~5.0 Hz each for `/oakd/rgb/image_raw/compressed` and `/oakd/stereo/image_raw/compressedDepth`**. Laptop ping to `192.168.77.1` was normally successful.

| Trial | Physical condition | Observed result | Important limitation |
|---|---|---|---|
| A | Docked on table | Stable baseline | A started **01:11:34 UTC** and ended **01:13:39 UTC** (Nov 19 UTC). |
| B | Undocked without lifting; remains on table | Rates stayed near 7.7/5/5 Hz on both hosts | User accidentally marked this trial `A`; valid interval identified by notes **01:20:37–01:22:38 UTC**. |
| C | Lifted from sides, replaced on table | Reported stable, no failure reproduced | Markers **01:26:31–01:28:27 UTC**; no full C telemetry pasted into chat. |
| D/E | Robot on floor and distance comparison | No sensor dropout in shown excerpt; one high-ping event | Only `D START` at **01:30:06 UTC** and `E END` at **01:32:20 UTC** were logged, so the two conditions cannot be separated accurately. |
| G | Undocked, stationary on floor | Short camera-rate degradation with latency spikes and recovery | Marked **01:33:37–01:37:25 UTC** = **~3 min 48 sec**, though described as a 5-minute check. |

**D/E incidental network event:** ~**01:32:13 UTC**, ping averaged **94.8 ms**, maximum **262.8 ms**, **0% packet loss** in that probe; sensor rates remained normal. `associated=False` in the timeline cannot be trusted because `iw` was not installed on the laptop (`No such file or directory: 'iw'`), so association/signal were not measured.

### G: important transient degradation (November 19 UTC)

| Time (UTC) | Laptop LiDAR | Laptop RGB | Laptop depth | Pi RGB | Pi depth | Wi-Fi measurement |
|---|---:|---:|---:|---:|---:|---|
| ~01:36:04–14 | ~7.6–7.8 Hz | ~5.0 Hz | ~4.9–5.0 Hz | ~5.0 Hz | ~5.0 Hz | Normal-rate baseline |
| **01:36:20–27** | — | — | — | — | — | Ping average **299.4 ms**, max **428.3 ms**, 0% loss; then average **388.0 ms**, max **746.4 ms**, 0% loss |
| **01:36:24** | **7.35 Hz** | **2.88 Hz** | **1.99 Hz** | **3.29 Hz** | **2.59 Hz** | Both hosts show lower camera rates, LiDAR still near normal |
| **01:36:34** | **7.77 Hz** | **4.39 Hz** | **2.69 Hz** | **5.79 Hz** | **3.49 Hz** | Camera recovery underway |
| **01:36:44 onward** | ~7.7 Hz | ~5 Hz (temporary rebound) | ~5 Hz | ~5 Hz | ~5 Hz | Normal rates resumed |

**Interpretation:** Simultaneous camera degradation on the Pi and laptop is **not well explained by laptop-only Wi-Fi reception loss**. Possible camera/USB pipeline stalls, CPU scheduling/load, power transients not caught by Pi flags, and/or shared communication/resource contention remain open. The Wi-Fi latency spikes are correlated but **not shown to be causal**. Ten-second rate windows cannot establish individual-frame timing or exact duration. No complete network disconnection was observed in this excerpt.

## Hardware and OS evidence

### Present USB topology

Command: `ssh ubuntu@192.168.77.1 'lsusb; lsusb -t'`

```text
Bus 001 Device 002: ID 2109:3431 VIA Labs, Inc. Hub
Bus 001 Device 014: ID 10c4:ea60 Silicon Labs CP210x UART Bridge   # LiDAR serial interface
Bus 001 Device 017: ID 03e7:f63b Intel Myriad VPU                 # booted OAK-D / Luxonis

/:  Bus 001.Port 001: Dev 001, Driver=xhci_hcd/1p, 480M
    |__ Port 001: Dev 002, Driver=hub/4p, 480M
        |__ Port 001: Dev 014, Driver=cp210x, 12M
        |__ Port 003: Dev 017, Driver=usbfs, 480M
/:  Bus 002.Port 001: Dev 001, Driver=xhci_hcd/4p, 5000M
    [no devices attached]
```

**Conclusion:** The camera is currently connected at USB **High-Speed (480 Mbps)**, not USB 3 SuperSpeed, because of the path shown. This is **a configuration/bandwidth question worth reviewing**, not proof of fault or proof that camera frequency must be higher than ~5 Hz. Verify the TurtleBot 4 Lite's intended camera cable, hub, port, and driver configuration before re-routing hardware.

### Power and reboot evidence

```text
vcgencmd get_throttled  -> throttled=0x0
uptime -p               -> up 1 day, 2 hours, 1 minute
journalctl around 2026-11-18 18:36–18:37 local -> No matching system events
```

**Interpretation:** The sampled Pi reported no recorded under-voltage/throttle condition, no contemporaneous recognized journal errors, and no Pi reboot. This **does not measure every transient**, nor does it establish Create 3 battery/regulator health or camera USB voltage stability. A missing journal event could also reflect incomplete logging coverage.

### Historical USB disconnects — **November 17**, not G

Kernel log excerpts from the boot history show:

- **17:01–17:07 local:** Multiple disconnect/reconnections of CP210x `10c4:ea60` (`/dev/ttyUSB*`, LiDAR interface), as well as `0bda:c820` Realtek USB device.
- **17:08–17:19 local:** Luxonis/Myriad device on `usb 1-1.3` cycles `03e7:2485` (firmware boot state) and `03e7:f63b` (running state), with associated disconnect/re-enumeration entries.
- The earlier session also saw OAK-D `X_LINK_ERROR` and USB errors `-32` / `-71`, with the camera at times enumerating at 480 Mbps versus 5000 Mbps.

**Caution:** Operators had been reconnecting cables and restarting camera/LiDAR services around that earlier session. Some USB disconnect entries may be *expected consequences of those actions*. Firmware load can also re-enumerate a Myriad device. **Do not call all of these spontaneous failures without correlating operator actions and logs.** The Realtek device identity/role should be checked before attributing its loss to the robot's hotspot.

## Working hypotheses — ranked for investigation, not probabilities

1. **Intermittent physical USB/cable/hub fault or camera USB pipeline stall.** Directly supported as a past failure class by actual enumeration events and `X_LINK_ERROR`; current contribution unresolved.
2. **Camera bandwidth/USB topology or load sensitivity.** Camera runs through a 480 Mbps USB 2.0 hub; may contribute to brief RGB-D throughput reductions. Requires comparison with official wiring and controlled tests.
3. **Shared Pi/robot power delivery or connector interruption.** Could explain multiple affected subsystems during historical handling episodes; current G test does not demonstrate undervoltage or reboot.
4. **Wireless interference / AP / adapter-specific reliability.** High ping latency measured with no loss; missing `iw` prevents signal/association diagnosis. Wi-Fi alone does not explain reduced Pi-side camera rates.
5. **ROS transport, camera driver or CPU contention under load.** Possible transient bottleneck even with no kernel errors; needs process/resource metrics.

**Not established:** The robot only works on its dock; lifting normally shuts down Wi-Fi; a Pi power fault happened during G; all historical USB disconnects were spontaneous; the camera must be rewired without checking the hardware manual.

## Recommendations for a later lab session (ordered)

1. **Preserve current logs** and annotate any known manual plug/unplug/service restarts in the historical timeline. Copy Pi logs before a reboot.
2. **Fix wireless observability on laptop:** install/check `iw` only with lab/local-admin approval; run `iw dev wlx7820515043d2 link` and note signal, BSSID, frequency. The present timeline's `associated=False` is not a reliable link-state measurement.
3. **Inspect physical connections with robot powered down and supervisor approval:** Create 3-to-Pi USB-C power/communication cable and adapter, OAK-D USB cable, LiDAR serial connection, VIA hub, plugs, strain relief, Wi-Fi antenna clearance. Photograph/record the original topology before changing anything.
4. **Verify intended TurtleBot 4 Lite OAK-D port wiring.** Compare `lsusb -t` with the official TurtleBot 4 sensor/hardware setup and Luxonis USB deployment guidance. If a manufacturer-approved USB 3 path is available, test a known-good SuperSpeed cable and compare rates/latency with identical camera settings. Do not hot-swap or reroute while active.
5. **Repeat stationary G with richer diagnostics**, using low-overhead CPU/thermal/resource tracking (`top`, `free`, Pi CPU frequencies), OAK-D driver/container logs, network packet/loss measurements, and **Pi- versus laptop-side ROS rates**. Prefer at least 10–20 minutes if lab time permits; mark every physical transition precisely.
6. **Controlled A/B camera workload:** same physical position, compare camera pipeline streaming on/off or reduced output rates (with approval and without changing wiring). Observe whether ping latency and RGB-D slowdowns correlate. Avoid stopping/restarting services while capturing a baseline unless it is the explicit test.
7. **Wired network isolation test:** with a safe, approved Ethernet setup, compare Wi-Fi and wired connectivity while Pi stays powered. If Wi-Fi disappears but wired SSH and Pi sensor rates remain healthy, investigate wireless/AP independently.
8. **Compare with another known-good TurtleBot 4 Lite** under similar conditions if the hardware fault repeats; escalate to the lab/supervisor if USB device disappearance returns.
9. **Only after hardware reliability is credible:** resume map/AMCL alignment and safe stationary semantic-navigation checks; do not infer navigation safety from functioning YOLO/localization.

## Quick commands for future inspection

On the laptop:

```bash
cd ~/projects/autonomous-semantic-navigation
source ros2_ws/hardware_env.bash
export SESSION="$HOME/handling-20261119T010558Z"

# Raw network and ROS data (the recorder's exact key formatting matters)
grep '"kind":"network"' "$SESSION/laptop.jsonl" | tail -n 5
grep '"kind":"rates"' "$SESSION/laptop.jsonl" | tail -n 5
cat "$SESSION/markers.jsonl"

# Historical timeline if all JSONL files are present
python3 scripts/handling_timeline.py "$SESSION"/*.jsonl > "$SESSION/timeline.txt"
```

On the robot (read-only):

```bash
ssh ubuntu@192.168.77.1 '
  echo "=== POWER ==="; vcgencmd get_throttled
  echo "=== UPTIME/BOOT ==="; uptime -p; cat /proc/sys/kernel/random/boot_id
  echo "=== USB ==="; lsusb; lsusb -t
  echo "=== KERNEL USB LOG ===";
  journalctl -k -b --no-pager | grep -Ei "usb.*(error|disconnect|reset|device)|xhci|under.voltage|throttl" | tail -n 100
'
```

### How to read next failure

- **Pi camera rates fall, laptop camera rates fall, LiDAR normal:** focus on camera/USB pipeline and load.
- **Pi camera rates normal but laptop camera rates fall, ping/link bad:** focus on Wi-Fi / ROS transport.
- **All Pi sensor rates disappear and Pi boot ID changes:** investigate reboot/power interruption.
- **Pi boot ID stable, Linux loses `/dev/RPLIDAR` or OAK-D USB entry:** investigate device/hub/cabling or USB driver failures.
- **High ping latency without loss:** not equivalent to disconnected; check signal and resource contention.

## Useful references (to re-check if hardware changes are proposed)

- TurtleBot 4 user manual — sensor setup: <https://turtlebot.github.io/turtlebot4-user-manual/software/sensors.html>
- TurtleBot 4 user manual — troubleshooting FAQ: <https://turtlebot.github.io/turtlebot4-user-manual/troubleshooting/faq.html>
- Luxonis USB deployment guidance: <https://docs.luxonis.com/hardware/platform/deploy/usb-deployment-guide>
- Community reports discussed during investigation: <https://github.com/turtlebot/turtlebot4/issues/22>, <https://github.com/turtlebot/turtlebot4/issues/684>, <https://github.com/turtlebot/turtlebot4/issues/674>

> **Bottom line:** A short, reproducible camera-rate dip with high wireless latency was logged while Pi uptime and LiDAR remained stable. Historical USB faults are real but not conclusively related. Preserve this evidence and inspect cable/topology and camera-load behavior in a separate session; the underlying cause remains open.
