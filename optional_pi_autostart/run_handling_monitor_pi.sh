#!/usr/bin/env bash
# Optional, lab-approved systemd entrypoint. Never starts ROS drivers or movement.
set -u
mkdir -p "$HOME/handling-logs"
# The monitor keeps system-level logging if ROS setup is unavailable.
if [[ -r /etc/turtlebot4/setup.bash ]]; then
  source /etc/turtlebot4/setup.bash || echo 'WARN: failed to source TurtleBot ROS setup' >&2
else
  echo 'WARN: missing TurtleBot ROS setup' >&2
fi
log="$HOME/handling-logs/pi-$(date -u +%Y%m%dT%H%M%SZ)-$(cat /proc/sys/kernel/random/boot_id).jsonl"
exec /usr/bin/python3 -u "$HOME/handling_monitor.py" pi >> "$log" 2>&1
