# TurtleBot 4 — read-only handling and connection investigation

**Purpose:** Reproduce an intermittent robot-AP, LiDAR or OAK-D failure when the TurtleBot 4 is undocked, lifted or moved. Two independent recorders correlate **Pi-side message arrival** with **laptop-side arrival and Wi-Fi health**. No motion, navigation or sensor-start commands are issued by these scripts.

**Robot:** `turtlebot05` (`ubuntu@192.168.77.1`)  
**Laptop:** ROS 2 Jazzy, `~/projects/autonomous-semantic-navigation`  
**Robot Wi-Fi adapter on laptop:** `wlx7820515043d2`

## 0. Safety and prerequisites

- Robot stationary before every test, no active Nav2 goal or teleop; keep the lab's physical stop available. Do not lift a powered moving robot or risk dropping it from the table. Use the lab's approved handling procedure.
- Do **not** restart the robot's bringup, camera, LiDAR or ROS discovery server as part of monitoring. The scripts only subscribe and read status.
- First confirm the laptop is connected to the robot hotspot and SSH works. If Pi clock is wrong, note that in the logs; synchronizing clocks during a live capture changes timestamps and must be treated as an intervention. **Do not run `turtlebot4_sync_time.sh` during a handling trial.**
- Default laptop monitoring subscribes to compressed RGB + compressed depth + LiDAR. **This increases network traffic.** For a less intrusive link-only baseline, use `--no-ros` on the laptop; to keep LiDAR but omit camera traffic, use `--no-camera`. Do not compare tests with different subscriber loads as equivalent.
- **Log files contain Wi-Fi metadata, IP addresses and possibly battery/robot status.** Share selectively.

## 1. Install the revised files

After downloading `turtlebot4_handling_monitor_final.zip` from ChatGPT, unpack it into your project root. The ZIP contains these paths relative to the repository root:

```text
TURTLEBOT4_HANDLING_MONITOR.md
scripts/handling_monitor.py
scripts/handling_timeline.py
scripts/test_handling_timeline.py
optional_pi_autostart/run_handling_monitor_pi.sh
optional_pi_autostart/turtlebot4-handling-monitor.service
```

Back up the existing files first, then unpack the ZIP (adjust the ZIP path if your browser saved it elsewhere):

```bash
cd ~/projects/autonomous-semantic-navigation
cp scripts/handling_monitor.py "scripts/handling_monitor.py.bak.$(date -u +%Y%m%dT%H%M%SZ)"
cp scripts/handling_timeline.py "scripts/handling_timeline.py.bak.$(date -u +%Y%m%dT%H%M%SZ)"
unzip -o ~/Downloads/turtlebot4_handling_monitor_final.zip -d .
```

This overwrites only the two named existing scripts and the guide if present, and adds the test and optional service files. You can run the offline regression test on your laptop:

```bash
python3 scripts/test_handling_timeline.py
python3 -m py_compile scripts/handling_monitor.py scripts/handling_timeline.py
```

## 2. Start laptop logger (laptop terminal A)

```bash
cd ~/projects/autonomous-semantic-navigation
source ros2_ws/hardware_env.bash
export SESSION="$HOME/handling-$(date -u +%Y%m%dT%H%M%SZ)"
mkdir -p "$SESSION"
nohup python3 -u scripts/handling_monitor.py laptop \
  --interface wlx7820515043d2 --target 192.168.77.1 \
  > "$SESSION/laptop.jsonl" 2>&1 < /dev/null &
echo $! > "$SESSION/laptop.pid"
printf 'Session: %s\n' "$SESSION"
```

The logger tracks ping packet loss, min/average/maximum latency (from the raw ping output), Wi-Fi association, signal, IP and received ROS topic rates. It performs **no Wi-Fi scans**. Network sampling is roughly every 5–9 seconds including ping; ROS rate windows are 10 seconds.

To reduce Wi-Fi load, restart the laptop logger with `--no-camera` or `--no-ros` appended to the Python command (stop old logger first).

## 3. Start independent Pi logger (laptop terminal A; SSH available)

**Use only one Pi logger.** First check for an existing one:

```bash
ssh -o ConnectTimeout=5 ubuntu@192.168.77.1 \
  'test -f ~/handling-logs/current.pid && kill -0 "$(cat ~/handling-logs/current.pid)" 2>/dev/null && echo "Previous Pi logger active" || echo "No Pi logger recorded"'
```

If none is active, copy and start it:

```bash
scp scripts/handling_monitor.py ubuntu@192.168.77.1:~/handling_monitor.py
ssh -o ConnectTimeout=5 ubuntu@192.168.77.1 'bash -s' <<'REMOTE'
mkdir -p ~/handling-logs
source /etc/turtlebot4/setup.bash
log="$HOME/handling-logs/pi-$(date -u +%Y%m%dT%H%M%SZ)-$(cat /proc/sys/kernel/random/boot_id).jsonl"
nohup python3 -u "$HOME/handling_monitor.py" pi > "$log" 2>&1 < /dev/null &
echo $! > ~/handling-logs/current.pid
echo "Pi log: $log"
REMOTE
```

Verify data **after** the starting SSH session has closed:

```bash
ssh -o ConnectTimeout=5 ubuntu@192.168.77.1 \
  'kill -0 "$(cat ~/handling-logs/current.pid)" && tail -n 5 "$(ls -t ~/handling-logs/pi-*.jsonl | head -n 1)"'
```

Expect `start`, `heartbeat`, `pi_sample`, `ros_started` and `rates` records within ~10–20 seconds. Pi monitor counts `/scan`, compressed RGB and compressed depth **locally on the robot**, monitors battery/dock/hazard/lift topics when available, inspects `/dev/RPLIDAR`, USB tree (`lsusb -t`), network/AP state and Pi throttling status, and streams *accessible* journal entries. If a command is unavailable or journal permissions are insufficient, the JSONL records that limitation.

The default Pi logger survives **loss of SSH/Wi-Fi**, but **not a Pi reboot**. For supervised automatic restart across reboots, see Section 7; that option changes system startup configuration and is **not enabled by default**.

## 4. Run the manual experiments — mark every transition

Mark **START and END separately**; markers are written to `markers.jsonl`, **not** `laptop.jsonl` (avoids corrupting/overwriting concurrent log output).

```bash
python3 scripts/handling_monitor.py mark --file "$SESSION/markers.jsonl" A 'START docked on table'
# ... observe 3 minutes ...
python3 scripts/handling_monitor.py mark --file "$SESSION/markers.jsonl" A 'END docked on table'
```

| Trial | Physical state | Intended comparison |
|---|---|---|
| A | Docked, table, no handling | Stable baseline; note that docking can intentionally affect sensor publication |
| B | Undock **without lifting**, leave on same table | Charging/docking transition |
| C | Lift safely **from sides**, replace in same table position | Handling/cable movement without distance change |
| C2 (optional) | Document normal front-handling response **without deliberately pressing sensors**; lab operator present | Different grip/sensor interaction |
| D | Carry safely to floor close to the table/laptop | Height/orientation/environment (distance held approximately constant) |
| E | Floor placement; change laptop distance but don't alter other conditions | RF range / antenna / interference |
| F (optional) | Lab-approved dock relocated to floor; dock and undock there | Docking versus floor location |

During a failure, **leave both recorders running** if possible. Observe Pi LED, Wi-Fi SSID visibility (phone/laptop), LiDAR spin, OAK-D LEDs and the Create 3 ring; add notes with the marker command. Do **not** power-cycle or reseat cables until the failure interval is logged. If a safety issue arises, stop the experiment using the lab-approved procedure.

## 5. Stop, recover logs and generate timeline

**Laptop:**

```bash
kill -TERM "$(cat "$SESSION/laptop.pid")"
```

**Robot (when reachable):**

```bash
ssh -o ConnectTimeout=5 ubuntu@192.168.77.1 \
  'test -f ~/handling-logs/current.pid && kill -TERM "$(cat ~/handling-logs/current.pid)"'
scp 'ubuntu@192.168.77.1:~/handling-logs/pi-*.jsonl' "$SESSION/"
ssh -o ConnectTimeout=5 ubuntu@192.168.77.1 \
  'journalctl --list-boots --no-pager; journalctl -b -1 -o short-iso-precise --no-pager 2>&1 | tail -n 3000' \
  > "$SESSION/pi-previous-boot-journal.txt"
```

The previous-boot journal may be unavailable; this is **missing evidence**, not proof no reboot occurred. If the Pi rebooted, the original non-service logger stopped and must be restarted in the new boot. The log files under `~/handling-logs` remain on the Pi for retrieval, unless storage itself failed.

**Produce the report:**

```bash
python3 scripts/handling_timeline.py "$SESSION"/*.jsonl \
  "$SESSION/pi-previous-boot-journal.txt" > "$SESSION/timeline.txt"
less "$SESSION/timeline.txt"
```

The report now includes every 10-second ROS rate window (including zeroes/recoveries), partial ping loss, high latency, Wi-Fi association transitions, Pi USB/device changes, and available journal events. If multiple Pi sessions are copied, review them by boot ID and their start times. Include `markers.jsonl`; otherwise the timeline cannot align the physical experiments.

## 6. Interpret carefully

- **Pi-side rates normal; laptop-side rates lost:** Wi-Fi/DDS transport/laptop reception more likely. Compare ping, association and RSSI.
- **Pi-side rates zero and `/dev/RPLIDAR` disappears:** Investigate LiDAR USB/power/driver. If USB tree changes or `X_LINK_ERROR` appears, investigate shared USB and power paths.
- **Pi boot ID changes or uptime restarts:** The Pi rebooted, supporting power/reset hypotheses. A clock jump without boot-ID change can be a time correction, not a reboot.
- **Pi stays running while hotspot disappears:** Look for AP service, Wi-Fi adapter/antenna, association and radio-driver logs.
- **Dock state changes but Wi-Fi stays alive:** A sensor stop may be deliberate docking policy; don't automatically classify camera 0 Hz as a fault.
- **No ROS rates:** Could be no data, missing ROS environment, QoS/discovery trouble, or logger failure. `ros_started` / `ros_unavailable` distinguish some cases.

Time ordering across hosts is **provisional** if the Pi clock was wrong. `monotonic` is only directly comparable within a single host and boot. A 10-second rate window cannot timestamp a drop more precisely than that window; correlation is evidence, not proof of cause.

## 7. Optional: survive Pi reboot (requires lab permission)

The package contains a systemd **service template**, intentionally **disabled**. Use this **instead of**, not in addition to, the Pi `nohup` logger in Section 3. Enabling it requires sudo and approval because it modifies system startup behavior. It writes a new persistent JSONL log per boot/restart.

After examining both files in `optional_pi_autostart/`, and **only with administrator/lab approval**:

```bash
scp scripts/handling_monitor.py optional_pi_autostart/run_handling_monitor_pi.sh \
  ubuntu@192.168.77.1:~/
scp optional_pi_autostart/turtlebot4-handling-monitor.service \
  ubuntu@192.168.77.1:~/turtlebot4-handling-monitor.service
ssh -t ubuntu@192.168.77.1 \
  'chmod +x ~/run_handling_monitor_pi.sh && sudo install -m 644 ~/turtlebot4-handling-monitor.service /etc/systemd/system/ && sudo systemctl daemon-reload && sudo systemctl enable --now turtlebot4-handling-monitor.service'
```

Check with `ssh ubuntu@192.168.77.1 'systemctl status turtlebot4-handling-monitor.service --no-pager; ls -lt ~/handling-logs/pi-*.jsonl | head'`. To disable afterwards: `sudo systemctl disable --now turtlebot4-handling-monitor.service` on the Pi. Service assumes the Pi SSH user/home is `ubuntu`/`/home/ubuntu`.

**The service is never installed or enabled automatically by these files.**
