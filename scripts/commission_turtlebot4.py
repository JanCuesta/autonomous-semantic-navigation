#!/usr/bin/env python3
"""Prepare and inspect the Pi autonomous profile; never arm or route motor commands."""
import argparse
import os
from pathlib import Path
import re
import shlex
import signal
import subprocess
import sys
import time


def run(args, **kwargs):
    return subprocess.run(args, check=True, **kwargs)


def confirm(message, token):
    print(message, flush=True)
    if input("Type " + token + " to continue: ").strip() != token:
        raise RuntimeError("Operator did not authorize this step")


def laptop(args):
    root = Path(__file__).resolve().parents[1]
    package = root / "ros2_ws/src/asn_safety"
    if not (package / "package.xml").is_file():
        raise RuntimeError("asn_safety source package not found")
    if not re.fullmatch(r"[A-Za-z0-9_.-]+@[A-Za-z0-9_.-]+", args.host):
        raise RuntimeError("Use user@host for --host")
    remote = run(["ssh", args.host, "mktemp -d /tmp/asn-commission.XXXXXXXX"],
                 stdout=subprocess.PIPE, text=True).stdout.strip()
    if not re.fullmatch(r"/tmp/asn-commission\.[A-Za-z0-9]+", remote):
        raise RuntimeError("Unexpected remote workspace: " + remote)
    print("Pi workspace:", remote, flush=True)
    run(["scp", "-r", str(package), str(Path(__file__).resolve()),
         args.host + ":" + remote + "/"])
    flags = ["--pi"]
    if args.recover_discovery:
        flags.append("--recover-discovery")
    if args.shadow_profile:
        flags.append("--shadow-profile")
    command = (
        "set -e; cd " + shlex.quote(remote)
        + "; source /etc/turtlebot4/setup.bash; export ROS_SUPER_CLIENT=TRUE; "
        + "colcon build --base-paths asn_safety --packages-select asn_safety "
        + "--event-handlers console_direct+; source install/setup.bash; "
        + "export ROS_SUPER_CLIENT=TRUE; exec python3 "
        + shlex.join([Path(__file__).name, *flags])
    )
    run(["ssh", "-t", args.host, "bash -c " + shlex.quote(command)])


def probe(shadow, seconds=50.0):
    """Use a persistent participant, rather than a series of short-lived CLI nodes."""
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import TwistStamped
    from irobot_create_msgs.msg import WheelStatus
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data

    rclpy.init()
    node = rclpy.create_node("asn_commissioning_observer")
    received = {}
    nonzero = False
    diagnostics = {}

    def record(key):
        def callback(msg):
            received[key] = time.monotonic()
        return callback

    def on_shadow(msg):
        nonlocal nonzero
        received["shadow"] = time.monotonic()
        v = msg.twist
        if any(x != 0.0 for x in (v.linear.x, v.linear.y, v.linear.z,
                                  v.angular.x, v.angular.y, v.angular.z)):
            nonzero = True

    def on_health(msg):
        for status in msg.status:
            if status.name == "asn_safety/gate":
                diagnostics.clear()
                diagnostics.update((v.key, v.value) for v in status.values)
                received["health"] = time.monotonic()

    subs = [
        node.create_subscription(WheelStatus, "/wheel_status", record("wheel"), qos_profile_sensor_data),
        node.create_subscription(LaserScan, "/scan", record("scan"), qos_profile_sensor_data),
        node.create_subscription(Odometry, "/odom", record("odom"), qos_profile_sensor_data),
    ]
    if shadow:
        subs.extend([
            node.create_subscription(TwistStamped, "/safety/shadow_cmd_vel", on_shadow, 10),
            node.create_subscription(DiagnosticArray, "/safety/health", on_health,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
        ])

    def endpoints(topic, publish):
        infos = (node.get_publishers_info_by_topic(topic) if publish
                 else node.get_subscriptions_info_by_topic(topic))
        return sorted((i.node_namespace, i.node_name) for i in infos)

    deadline = time.monotonic() + seconds
    stable_since = None
    last = None
    try:
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            now = time.monotonic()
            pubs = endpoints("/cmd_vel", True)
            motor_subs = endpoints("/cmd_vel", False)
            wheel_pubs = endpoints("/wheel_status", True)
            nodes = node.get_node_names_and_namespaces()
            gate_count = nodes.count(("safety_gate", "/"))
            heartbeat_count = nodes.count(("nav2_heartbeat", "/"))
            fresh = {k: now - received.get(k, float("-inf")) < 2.0
                     for k in ("wheel", "scan", "odom")}
            checks = {
                "bridge motor subscriber": motor_subs.count(("/", "create3_repub")) == 1,
                "bridge wheel publisher": wheel_pubs == [("/", "create3_repub")],
                **{k + " received recently": v for k, v in fresh.items()},
            }
            if shadow:
                checks.update({
                    "no public motor publisher": not pubs,
                    "no unstamped bridge subscriber": ("/", "create3_repub") not in endpoints("/cmd_vel_unstamped", False),
                    "joystick parked": endpoints("/safety/teleop_parked", True) == [("/", "teleop_twist_joy_node")],
                    "one gate and heartbeat": gate_count == heartbeat_count == 1,
                    "shadow output owned by gate": endpoints("/safety/shadow_cmd_vel", True) == [("/", "safety_gate")],
                    "fresh zero-only shadow": now - received.get("shadow", float("-inf")) < 2.0 and not nonzero,
                    "gate faulted and unarmed": now - received.get("health", float("-inf")) < 2.0 and diagnostics.get("state") == "FAULT",
                })
                if nonzero:
                    raise RuntimeError("Unexpected nonzero shadow sample")
            else:
                checks.update({
                    "stock teleop is sole motor publisher": pubs == [("/", "teleop_twist_joy_node")],
                    "no duplicate gate or heartbeat": gate_count == heartbeat_count == 0,
                })
            if checks != last:
                print("PASS:", ", ".join(k for k, v in checks.items() if v), flush=True)
                print("WAIT:", ", ".join(k for k, v in checks.items() if not v), flush=True)
                last = checks
            if all(checks.values()):
                stable_since = stable_since or now
                if now - stable_since >= 2.0:
                    print("Graph and live sample preflight passed.", flush=True)
                    return
            else:
                stable_since = None
        raise RuntimeError("Preflight failed or timed out; do not proceed")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def stop_group(process):
    # Never start the stock service while a replacement launch may still exist.
    try:
        os.killpg(process.pid, signal.SIGINT)
    except ProcessLookupError:
        pass
    deadline = time.monotonic() + 20.0
    while time.monotonic() < deadline:
        process.poll()
        try:
            os.killpg(process.pid, 0)
        except ProcessLookupError:
            return True
        time.sleep(0.25)
    return False


def pi(args):
    run(["systemctl", "is-active", "--quiet", "turtlebot4.service"])
    if args.recover_discovery:
        confirm("Secure the base, confirm no active or uncertain goals, and have "
                "an independent stop operator present. This restarts discovery only.",
                "SECURED")
        run(["sudo", "systemctl", "restart", "discovery.service"])
    probe(False)
    if not args.shadow_profile:
        print("Pi overlay built and stock discovery preflight passed. "
              "No hardware routing was changed.", flush=True)
        return
    confirm("Confirm the runbook Phase 3 shadow tests passed, mission/action idleness "
            "was positively established, the base is secured, and an independent "
            "stop operator is present. This replaces the stock bringup in SHADOW mode.",
            "SHADOW")
    run(["sudo", "systemctl", "stop", "turtlebot4.service"])
    process = None
    try:
        result = subprocess.run(["systemctl", "is-active", "turtlebot4.service"],
                                stdout=subprocess.PIPE, text=True)
        if result.stdout.strip() != "inactive":
            raise RuntimeError("Stock service did not stop cleanly")
        log = Path.cwd() / "shadow_bringup.log"
        with log.open("w") as stream:
            process = subprocess.Popen(
                ["ros2", "launch", "asn_safety", "gated_lite_bringup.launch.py",
                 "command_topic:=/nav2_validation_cmd_vel",
                 "gate_output_topic:=/safety/shadow_cmd_vel"],
                stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
            print("Shadow bringup log:", log, flush=True)
            probe(True)
            if process.poll() is not None:
                raise RuntimeError("Shadow bringup exited")
            print("Shadow routing preflight passed; motors remain disconnected. "
                  "No arming or commands performed. Complete remaining runbook checks. "
                  "Ctrl+C to stop the shadow profile.", flush=True)
            if process.wait() != 0:
                raise RuntimeError("Shadow bringup exited unexpectedly")
    finally:
        clean = process is None or stop_group(process)
        if clean:
            print("Replacement process group stopped. Verify no remaining hardware "
                  "nodes, then restore stock only when the operator approves: "
                  "sudo systemctl start turtlebot4.service", flush=True)
        else:
            print("WARNING: replacement process group still exists. Do NOT start "
                  "stock bringup; inspect and stop the remaining processes first.",
                  file=sys.stderr, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="ubuntu@192.168.77.1")
    parser.add_argument("--recover-discovery", action="store_true")
    parser.add_argument("--shadow-profile", action="store_true")
    parser.add_argument("--pi", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    # Treat terminal hangup/termination like Ctrl+C so shadow cleanup runs.
    def interrupt(_signum, _frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGHUP, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    try:
        (pi if args.pi else laptop)(args)
    except KeyboardInterrupt:
        return 130
    except (RuntimeError, subprocess.CalledProcessError, OSError, EOFError) as exc:
        print("STOP:", exc, file=sys.stderr, flush=True)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
