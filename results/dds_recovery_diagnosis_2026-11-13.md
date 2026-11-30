# TurtleBot 4 ROS and RGB-D recovery diagnosis — 13 November 2026

## Outcome

**PARTIALLY RECOVERED without a DDS restart:** a fresh laptop subscriber received current `/scan` and `/odom`, but no RGB, compressed depth or stereo CameraInfo in a bounded 5-second readiness test. No performance comparison was performed because camera readiness failed. The earlier low streaming rate remains unisolated.

## Initial state and new evidence

- Robot `turtlebot05` is reachable via Ethernet and `turtlebot4.service` is active. Five Wi-Fi pings to 192.168.77.1 were 1.45–6.69 ms, 0% loss. Laptop ROS domain 0, Fast DDS, default discovery 192.168.77.1:11811; existing laptop stack was launched using 10.43.77.1:11811. Robot setup uses 127.0.0.1:11811, domain 0 and Fast DDS. Active laptop launch and decoder process environments confirm the Ethernet discovery address.
- Discovery is owned by the independent `discovery.service`, not turtlebot4.service: systemd main PID 3443, `/usr/sbin/discovery` launches server PID 3455, UDP 0.0.0.0:11811. No second server was identified. `systemctl show` exposed no `PartOf`, `RequiredBy`, or `ConsistsOf` entries. These fields alone do not guarantee no runtime dependency. Installed Fast DDS 2.14.5; default robot participant XML contains empty `<rtps/>`. Standard server mode is shown in logs. Restart could disrupt discovery across robot and laptop, including active motion-control processes. [Fast DDS 2.14 documentation](https://fast-dds.docs.eprosima.com/en/2.14.x/fastdds/use_cases/wifi/discovery_server_use_case.html) describes rediscovery after server loss; successful reconnection and timing for this installation remain unverified.
- Fresh `ros2 node list --no-daemon` on laptop and Pi produced no application nodes; fresh topic lists showed only `/parameter_events` and `/rosout`. Existing CLI daemon graph returned other nodes and publishers; treat it as potentially stale. Earlier, a fresh Pi subscriber observed no matching camera publishers or messages. Despite those graph symptoms, a subsequent fresh laptop preflight received `/scan` age +0.122 s and `/odom` +0.068 s; camera messages were absent. Different checks occurred at different times, so this is partial recovery, not proof graph discovery works normally or that the earlier broad failure had one cause.
- At 19:50:50 the camera driver logged ready at USB SuperSpeed. At 19:55:40 the kernel recorded a disconnect of the running SuperSpeed Luxonis device; the driver simultaneously began recurring `sys_logger_queue` `X_LINK_ERROR` diagnostics. At 19:55:41 it re-enumerated as `03e7:2485` MyriadX at 480M. Errors persisted at 20:00. This establishes an interrupted camera/host communication episode; its cause (cable, power, device reset, software or other) is UNKNOWN. Current 480M is the post-disconnect enumeration, not a streaming speed measurement.
- User stated robot is safe and no goal is active. A semantic mission status reported `FAILED`, but NBV status was `AUTO_STOP_REQUESTED`; `/navigate_to_pose/_action/status` timed out. Independent verification that all motion actions are terminal is unavailable. Independent physical stop/containment and other operators/dependents were not specifically confirmed. The robot reported docked in the prior session; current dock/charge state is UNKNOWN. No claim of current physical stationarity or charging can be independently made from available data.

## Restart assessment and actions

**No service was restarted.** ROS data for scan and odometry returned spontaneously, and the camera now has a directly observed USB/XLink error. A discovery restart is a possible test of an incompletely understood graph issue, but is not the smallest justified correction for the camera failure. The required motion-safety gates are not fully established, and a `FAILED` mission alone does not establish terminal action state. The user authorized only an independent discovery restart conditional on those gates. No camera, DDS, Nav2, laptop stack or robot bringup was restarted; no parameters, clocks, production files or motion state were changed.

If a future discovery restart becomes justified after satisfying all gates, the identified command would be `sudo -n systemctl restart discovery.service` on the robot, **once**, after capturing the state. Verify that service and socket return, then fresh messages on both hosts. Rollback is to stop further interventions and inspect logs and participants if the service or data fail; do not restart bringup or other processes without separate approval. Automatic reconnection and uninterrupted active participant operation are not guaranteed.

## Before and after

| Component | Earlier baseline | Latest observation without restart | Assessment |
|---|---|---|---|
| Discovery | Active; UDP 11811 bound | Active; latest inspected receive queue 0 | Process/socket presence does not prove healthy discovery |
| Robot ROS graph | Fresh subscriber saw no camera publisher | Fresh no-daemon graph saw no application nodes | Incomplete/abnormal graph, cause unknown |
| Laptop ROS graph | No camera publisher from graph; no sensor messages | Fresh no-daemon graph saw only ROS system topics | Graph state inconsistent with subsequently received scan/odom |
| RGB | Absent | Absent | Not recovered |
| Depth | Absent | Absent | Not recovered |
| LiDAR | Absent | Fresh scan +0.122 s | Partially recovered spontaneously |
| Odometry | Absent | Fresh odom +0.068 s | Partially recovered spontaneously |
| Camera clock freshness | Unknown | Unknown | No camera data |

The scan and odom figures are ages at the end of a brief check, not a validated sustained baseline. RGB-D frequencies, matched-frame rates, geometry, camera TF and current clock offset are UNKNOWN.

## Repeatable read-only commands

```bash
cd ~/projects/autonomous-semantic-navigation
source ros2_ws/hardware_env.bash
ip route get 192.168.77.1
ping -c 5 -W 2 192.168.77.1
scripts/lab_diagnostics.py processes
ps -eo pid,ppid,stat,args | grep -E '[r]os2 launch|[r]viz2|[f]astdds|[f]ast-discovery-server'
export ROS_DISCOVERY_SERVER=10.43.77.1:11811
timeout 10s ros2 node list --no-daemon
timeout 10s ros2 topic list -t --no-daemon
python3 scripts/check_hardware_time.py --camera --timeout 5
timeout 8 ros2 topic echo /navigate_to_pose/_action/status --once --qos-durability transient_local --full-length
timeout 8 ros2 topic echo /semantic/mission/status_json --once --full-length
timeout 8 ros2 topic echo /semantic/nbv/execution_status --once --full-length

ssh -o BatchMode=yes -o HostKeyAlias=192.168.77.1 ubuntu@10.43.77.1 \
  'systemctl is-active turtlebot4.service discovery.service; systemctl status turtlebot4.service --no-pager -l; ps -eo pid,ppid,pgid,stat,args | grep -E "[f]astdds discovery|[f]ast-discovery-server|[d]iscovery|[r]os2 launch"; systemctl list-units --all --type=service | grep -Ei "discovery|fastdds|turtlebot"; ss -lunp | grep 11811; lsusb -t'
ssh -o BatchMode=yes -o HostKeyAlias=192.168.77.1 ubuntu@10.43.77.1 \
  'journalctl -k --since "2026-11-13 19:55:20" --until "2026-11-13 19:55:50" --no-pager; journalctl -u turtlebot4.service --since "2026-11-13 19:55:20" --until "2026-11-13 19:55:46" --no-pager'
```

## One next action

With the robot kept stationary, inspect and preserve the camera's physical USB/power connections and the device/driver logs around the disconnect; do not unplug or reconnect hardware or restart the camera without explicit authorization. The objective is to identify a reproducible source of the XLink failure and restore stable camera publication through a separately approved intervention. Success is continuous fresh RGB, depth and CameraInfo at the robot and laptop, stable USB SuperSpeed, no new XLink errors, and a successful 25-second readiness test; only then proceed to three comparable RGB-D timing windows and boundary-correlated measurements. Resolving this disconnect does not by itself explain the prior low frame rates.
