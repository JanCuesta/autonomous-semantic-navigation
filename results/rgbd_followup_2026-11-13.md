# RGB-D follow-up — 13 November 2026

This supplements `rgbd_diagnostic_2026-11-13.md`. The streaming baseline remains invalid. A successful camera start is visible in the robot's own logs, but fresh ROS subscribers on both hosts did not receive the required streams.

## Observations

- At 19:50:43–50 MST, `turtlebot4_node` reported OAK-D started, requested `/oakd/start_camera`, and logged success; the driver reported `Camera ready!`, RGBD pipeline, OAK-D Lite, and `USB SPEED: SUPER`. `lsusb -t` showed the device at 5000M. The same controller also logged starting the RPLIDAR. The initiating cause of this controller action was not observed. My later SSH service-call client over 192.168.77.1 did not return and was cancelled; there is no evidence that my request reached or started the camera, and I did not repeat it.
- A 25-second laptop preflight using the existing launch's discovery address `10.43.77.1:11811` returned no messages for `/scan`, `/odom`, RGB, compressed depth, or stereo CameraInfo. An independent laptop echo of `/odom` and `/oakd/stereo/camera_info` also timed out. The laptop ROS graph showed zero compressed-depth publishers, but graph data may be stale.
- A newly created Pi-local rclpy node using the Pi discovery server at `127.0.0.1:11811` observed **zero messages and zero matched publishers** for RGB compressed, compressed depth and stereo CameraInfo during a 15-second bounded readiness window. This supports a current ROS discovery/publication readiness problem observable even on the Pi; it does not distinguish a missing publisher from failed discovery, lazy publication, or a driver problem. A ROS CLI graph also returned zero compressed-depth publishers, but CLI graph state can be stale.
- The discovery-server UDP receive queue was observed around 168–172 kB at three snapshots. This is a queued-byte observation, not proof of saturation, loss or causality. The process was running. Wi-Fi ping to 192.168.77.1 was 864–1300 ms in a three-packet sample; Ethernet ping to 10.43.77.1 was 0.138–0.186 ms. SSH via Ethernet worked using the previously verified Wi-Fi host key alias. The DDS data route and cause of Wi-Fi latency are unverified.
- The robot clock midpoint estimates over three SSH round trips were +476 to +495 ms, but each SSH round trip was approximately 1.0 s. The conservative half-round-trip uncertainty is about ±500 ms plus execution asymmetry; these samples do not demonstrate meaningful clock synchronization. Camera freshness and capture-time TF remain unverified.
- Driver startup logs include warnings for several `rgb.rgb.*`, `left.left.*`, and `right.right.*` parameters not found. Their effect is unverified and the camera nonetheless reported ready.

## Assessment and next step

Current camera readiness at the driver is confirmed; current ROS camera delivery is absent in two bounded independent subscriber checks. The earlier frame-rate reduction remains **UNKNOWN** at camera production, Pi ROS publication, network delivery, decoder and localizer. This is not evidence of a decoder fault and no performance comparison was made while streams were absent. The observed discovery-server queue is a lead only.

The smallest next safe diagnostic is to inspect the active Fast DDS discovery configuration, server health and endpoint state without restarting any process, then obtain operator approval for a specific controlled recovery if necessary. A discovery-server or bringup restart may disrupt the existing navigation and perception stack; it was explicitly prohibited in the original request and camera-start authorization alone does not authorize it. When ROS streams are continuously fresh, repeat camera and TF readiness, measure clock offset with a lower-uncertainty method, and resume three controlled boundary-correlated runs described in the original report. Physical geometry validation still requires measured targets.

## Commands used

```bash
# Attempted once; SSH client cancelled after no response, no confirmed service execution:
ssh -o BatchMode=yes ubuntu@192.168.77.1 \
  'source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DISCOVERY_SERVER=127.0.0.1:11811 ROS_SUPER_CLIENT=TRUE; timeout 30 ros2 service call /oakd/start_camera std_srvs/srv/Trigger "{}"'

# Laptop readiness, with the existing stack's discovery setting:
source ros2_ws/hardware_env.bash
export ROS_DISCOVERY_SERVER=10.43.77.1:11811
python3 scripts/check_hardware_time.py --camera --timeout 25
ros2 topic info /oakd/stereo/image_raw/compressedDepth -v
ping -c 3 -W 1 192.168.77.1
ping -c 3 -W 1 10.43.77.1

# Robot read-only evidence via verified host-key alias:
ssh -o BatchMode=yes -o HostKeyAlias=192.168.77.1 ubuntu@10.43.77.1 \
  'journalctl -u turtlebot4.service --since "2026-11-13 19:49:00" --no-pager; lsusb -t; ss -unlp | grep 11811'
```

The fresh Pi subscriber used `rclpy`, `qos_profile_sensor_data`, topic types `sensor_msgs/CompressedImage` for the two compressed streams and `sensor_msgs/CameraInfo` for stereo info, and printed message counts and `get_publisher_count()` after 15 seconds. Its ROS environment used `ROS_DOMAIN_ID=0`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, `ROS_DISCOVERY_SERVER=127.0.0.1:11811`, and `ROS_SUPER_CLIENT=TRUE`.

Additional read-only discovery inspection: `discovery.service` was active, with server ID 0 listening on UDP 0.0.0.0:11811; its generated command is `fastdds discovery -i 0 -l 0.0.0.0 -p 11811`. Robot bringup sources `/etc/turtlebot4/setup.bash`, which sets domain 0 and discovery server 127.0.0.1:11811; the installed default Fast DDS profile has an empty `<rtps/>`. A later socket snapshot showed 196,672 queued bytes. Configuration and queue snapshots alone do not establish why fresh endpoints fail to match or justify restarting the server.
