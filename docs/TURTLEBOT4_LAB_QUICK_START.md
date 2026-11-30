# TurtleBot 4 lab quick start — supervised only

Full instructions, acceptance gates and failure branches: `docs/TURTLEBOT4_FINAL_LAB_RUNBOOK.md`; symptom guide: `docs/TURTLEBOT4_TROUBLESHOOTING.md`. Laptop commands unless explicitly marked. **Do not move** until physical intervention independent of Wi-Fi, operator, clear area, stopping, map alignment and all prior gates are confirmed. Mission cancel is not an E-stop. A timeout/UNKNOWN is not a pass. Verify actual physical stopping.

1. **Connect** laptop to `Turtlebot05`, then:
```bash
cd ~/projects/autonomous-semantic-navigation
ip route get 192.168.77.1
ping -c 3 -W 2 192.168.77.1
ssh ubuntu@192.168.77.1 'hostname; date -u; systemctl is-active turtlebot4.service'
```
2. **Check robot** is safely placed, has battery, correct route and operator. Source every new laptop shell:
```bash
source ros2_ws/hardware_env.bash
scripts/lab_diagnostics.py connection
```
3. **Synchronize** only with movement/goals stopped; script restarts robot bringup and may start sensors:
```bash
./turtlebot4_sync_time.sh
```
4. **Sensors** must be fresh; do not continue on failure:
```bash
scripts/lab_diagnostics.py preflight
```
5. **Duplicates:** inspect; Ctrl+C owning project terminal. Never kill system drivers; see full step 4.1.
```bash
scripts/lab_diagnostics.py processes
```
6. **Launch once**, keep terminal A open (includes sensors, Nav2, semantic nodes and RViz; starts disarmed):
```bash
set -o pipefail
./turtlebot4_semantic.sh full "$PWD/ros2_ws/maps/lab_remap.yaml" 2>&1 | tee ~/asn-lab-launch.log
```
7. **Initialize current pose:** in RViz choose `2D Pose Estimate`, click actual position, drag in actual forward direction. Check scan matches walls and map matches today’s room; never assume (0,0,0).
8. **Validate Nav2:** terminal B, source environment; check lifecycle active, action ownership, collision monitor, costmaps, TF, physical stopping and planner-only test in runbook phase 6. Ordinary RViz goal only with separate explicit approval.
```bash
cd ~/projects/autonomous-semantic-navigation
source ros2_ws/hardware_env.bash
timeout 8 ros2 run tf2_ros tf2_echo map base_link
timeout 8 ros2 lifecycle get /planner_server
timeout 8 ros2 lifecycle get /controller_server
timeout 8 ros2 lifecycle get /collision_monitor
timeout 8 ros2 service call /semantic/nbv/idle_check std_srvs/srv/Trigger '{}'
```
9. **Stationary perception:** select backpack, see detection/valid pose/marker; measure location independently. No movement is started by target selection.
```bash
timeout 15 ros2 topic pub --once /semantic/search/command std_msgs/msg/String "{data: 'find a backpack'}"
scripts/lab_diagnostics.py timing --seconds 30
scripts/lab_diagnostics.py monitor --seconds 30
```
10. **Semantic mission — MOTION: CURRENTLY BLOCKED.** The supervisor can approach using a recently lost target snapshot. Do not run this command until the phase 10 blocker is corrected, tested and approved. Afterward, all gates and specific mission approval are also required:
```bash
ros2 service call /semantic/mission/start std_srvs/srv/Trigger '{}'
```
11. **Monitor:**
```bash
scripts/lab_diagnostics.py monitor --seconds 300
```
12. **Cancel/stop:** watch actual robot; use independent physical intervention immediately if necessary. Cancel does not guarantee stopping; E-stop depends on network and remains engaged.
```bash
./turtlebot4_emergency_stop.sh
timeout 8 ros2 service call /semantic/mission/cancel std_srvs/srv/Trigger '{}'
```
13. **Collect evidence:** after physically stopped, verify action terminal and NBV idle. Captures semantic samples and a bounded launch-log tail; preserve full log separately:
```bash
scripts/lab_diagnostics.py evidence
```
14. **Shutdown:** Ctrl+C supervisor, inspect leftovers; follow runbook 13 for Pi shutdown, Create 3 power-off and report.
```bash
scripts/lab_diagnostics.py processes
```
