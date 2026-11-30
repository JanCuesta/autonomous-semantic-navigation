# Read-only handling monitor

Run these steps from the laptop in the repository root. The logger observes only; it never commands the robot. It does subscribe to the existing scan and compressed camera topics on the laptop, which adds network traffic. No images are saved or decoded. Both logs contain network details and robot status.

## Start

Choose a session directory (keep this terminal open for the commands below):

```bash
cd ~/projects/autonomous-semantic-navigation
source ros2_ws/hardware_env.bash
SESSION="$HOME/handling-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$SESSION"
nohup python3 -u scripts/handling_monitor.py laptop > "$SESSION/laptop.jsonl" 2>&1 < /dev/null &
echo $! > "$SESSION/laptop.pid"
```

Copy the standalone script and start it on the Pi. Replace `ubuntu` if your SSH account differs. This uses SSH only to launch; `nohup` and detached input let it continue after SSH drops. It does not automatically restart after a Pi reboot.

```bash
scp scripts/handling_monitor.py ubuntu@192.168.77.1:~/handling_monitor.py
ssh ubuntu@192.168.77.1 'mkdir -p ~/handling-logs; log="$HOME/handling-logs/pi-$(date +%Y%m%d-%H%M%S)-$(cat /proc/sys/kernel/random/boot_id).jsonl"; nohup bash -c '\''source /etc/turtlebot4/setup.bash; exec python3 -u "$HOME/handling_monitor.py" pi'\'' > "$log" 2>&1 < /dev/null & echo $! > ~/handling-logs/current.pid; echo "$log"'
```

Confirm that the printed Pi file grows and contains `start` and `pi_sample` records: `ssh ubuntu@192.168.77.1 'tail -n 10 ~/handling-logs/pi-*.jsonl'`. If ROS setup is unavailable, network and system sampling still run; `ros_unavailable` explains missing ROS observations. A missing `journal` entry is not proof of no errors: check journal permissions and whether `journal_started` appears. On the Pi, `journalctl -n 1` checks read access. No privilege changes are made by these scripts.

## Mark each manual test

Run this on the laptop at each transition, substituting A through F and a short observation. It still works while disconnected:

```bash
python3 - "$SESSION/laptop.jsonl" A 'lifted from dock' <<'PY'
import datetime, json, sys, time
with open(sys.argv[1], 'a') as f:
    f.write(json.dumps({'time': datetime.datetime.now().astimezone().isoformat(timespec='seconds'), 'monotonic': round(time.monotonic(), 2), 'kind': 'marker', 'test': sys.argv[2], 'note': sys.argv[3]}) + '\n')
PY
```

Mark both start and end or any observed loss, and record the physical dock/lift state in the note. The Pi records status changes only when matching ROS topics are present and deliver messages. An absent topic or unchanged last value does not prove a state. The logger checks `/battery_state`, `/dock_status`, `/hazard_detection`, `/wheel_status`, and `/kidnap_status` using types discovered at runtime. A rate of zero means no messages arrived during the interval, not necessarily that a driver stopped. ROS discovery and message QoS affect visibility.

## Stop and retrieve

```bash
kill -TERM "$(cat "$SESSION/laptop.pid")"
ssh -o ConnectTimeout=5 ubuntu@192.168.77.1 'kill -TERM "$(cat ~/handling-logs/current.pid)"' # if still running
scp 'ubuntu@192.168.77.1:~/handling-logs/pi-*.jsonl' "$SESSION/"
ssh ubuntu@192.168.77.1 'journalctl --list-boots --no-pager; journalctl -b -1 --no-pager -o short-iso-precise 2>&1 | tail -n 3000' > "$SESSION/pi-previous-boot-journal.txt"
python3 scripts/handling_timeline.py "$SESSION"/*.jsonl "$SESSION/pi-previous-boot-journal.txt" > "$SESSION/timeline.txt"
cat "$SESSION/timeline.txt"
```

If the Pi is unreachable, retry stop/retrieval after it reconnects; the laptop log continues until stopped. If the Pi rebooted, the original logger stopped: start a new Pi logger using the start command to observe the new boot. The timeline includes matching lines from the previous-boot journal; it may be unavailable if persistent journaling or permissions are absent. The command includes only its last 3,000 lines. Pi log files persist in `~/handling-logs`; retrieval copies all sessions, so use a clean session folder and select the relevant Pi files when analyzing repeated sessions.

The timeline orders wall-clock timestamps, which can be misleading when the Pi clock is wrong. Compare Pi boot IDs, `monotonic` values within each host and boot, clock samples and manual markers; cross-host monotonic values cannot be compared directly. A reboot may have no final stop record. Journal event timestamps can also be wrong. Polling intervals can delay detection; chronological proximity is evidence, not proof of cause.
