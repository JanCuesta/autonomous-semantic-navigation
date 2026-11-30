"""Isolated graph test: the gate only writes to /test/safety_output."""

import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import pytest
import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from std_srvs.srv import Trigger


@pytest.mark.launch_test
def generate_test_description():
    gate = launch_ros.actions.Node(
        package="asn_safety",
        executable="safety_gate_node",
        parameters=[{
            "command_topic": "/test/safety_input",
            "expected_command_publisher": "safety_gate_integration_test",
            "output_topic": "/test/safety_output",
            "heartbeat_topic": "/test/safety_heartbeat",
            "scan_topic": "/test/safety_scan",
            "odom_topic": "/test/safety_odom",
            "emergency_stop_topic": "/test/safety_estop",
            "command_timeout_s": 0.30,
            "heartbeat_timeout_s": 0.30,
            "sensor_timeout_s": 0.30,
            "publish_rate_hz": 50.0,
        }],
    )
    return launch.LaunchDescription([gate, launch_testing.actions.ReadyToTest()]), {}


class TestShadowGate(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = Node("safety_gate_integration_test")
        cls.command = cls.node.create_publisher(TwistStamped, "/test/safety_input", 10)
        cls.heartbeat = cls.node.create_publisher(Bool, "/test/safety_heartbeat", 10)
        cls.scan = cls.node.create_publisher(LaserScan, "/test/safety_scan", 10)
        cls.odom = cls.node.create_publisher(Odometry, "/test/safety_odom", 10)
        cls.output = []
        cls.node.create_subscription(
            TwistStamped, "/test/safety_output", cls.output.append, 10)
        cls.clear = cls.node.create_client(Trigger, "/safety_gate/clear_fault")
        cls.arm = cls.node.create_client(Trigger, "/safety_gate/arm")
        cls.arm_if_safe = cls.node.create_client(Trigger, "/safety_gate/arm_if_safe")

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin_for(self, seconds, publish=True, command=0.0, stale_stamp=False, heartbeat=True):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if publish:
                cmd = TwistStamped()
                stamp = self.node.get_clock().now().to_msg()
                if not stale_stamp:
                    cmd.header.stamp = stamp
                cmd.twist.linear.x = command
                self.command.publish(cmd)
                if heartbeat:
                    self.heartbeat.publish(Bool(data=True))
                scan = LaserScan()
                scan.header.stamp = stamp
                self.scan.publish(scan)
                odom = Odometry()
                odom.header.stamp = stamp
                self.odom.publish(odom)
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def call(self, client):
        self.assertTrue(client.wait_for_service(timeout_sec=5.0))
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=3.0)
        self.assertTrue(future.done())
        return future.result()

    def test_fault_arm_forward_and_stale_stop(self):
        # ReadyToTest only means the process was spawned. Wait for the Pi to
        # finish construction and match all four fixture streams first.
        self.assertTrue(self.clear.wait_for_service(timeout_sec=8.0))
        publishers = (self.command, self.heartbeat, self.scan, self.odom)
        deadline = time.monotonic() + 5.0
        while (not all(pub.get_subscription_count() for pub in publishers) and
               time.monotonic() < deadline):
            rclpy.spin_once(self.node, timeout_sec=0.05)
        self.assertTrue(all(pub.get_subscription_count() for pub in publishers))
        self.spin_for(0.4, command=0.0)
        self.assertTrue(self.call(self.arm_if_safe).success)
        self.spin_for(0.2, command=0.12)
        self.assertTrue(any(abs(msg.twist.linear.x - 0.12) < 1e-6 for msg in self.output))
        self.spin_for(0.4, publish=False)
        self.spin_for(0.2, command=0.0)
        response = self.call(self.clear)
        self.assertTrue(response.success, response.message)
        self.assertTrue(self.call(self.arm).success)
        self.spin_for(0.3, command=0.12)
        self.assertTrue(any(abs(msg.twist.linear.x - 0.12) < 1e-6 for msg in self.output))
        self.spin_for(0.5, publish=False)
        self.assertTrue(self.output)
        self.assertAlmostEqual(self.output[-1].twist.linear.x, 0.0)

        self.spin_for(0.2)
        self.assertTrue(self.call(self.clear).success)
        self.assertTrue(self.call(self.arm).success)
        self.spin_for(0.2, command=0.12, stale_stamp=True)
        self.assertAlmostEqual(self.output[-1].twist.linear.x, 0.0)
        self.spin_for(0.2)
        self.assertFalse(self.call(self.arm).success)

        self.assertTrue(self.call(self.clear).success)
        self.assertTrue(self.call(self.arm).success)
        disarm = self.node.create_client(Trigger, "/safety_gate/disarm")
        self.assertTrue(self.call(disarm).success)
        self.spin_for(0.2, command=0.12)
        self.assertAlmostEqual(self.output[-1].twist.linear.x, 0.0)

        self.spin_for(0.3)
        self.assertTrue(self.call(self.clear).success)
        self.assertTrue(self.call(self.arm).success)
        other = Node("unexpected_command_publisher")
        try:
            other.create_publisher(TwistStamped, "/test/safety_input", 10)
            self.spin_for(0.3, command=0.12)
            self.assertAlmostEqual(self.output[-1].twist.linear.x, 0.0)
        finally:
            other.destroy_node()

        self.spin_for(0.4)
        self.assertTrue(self.call(self.clear).success)
        self.assertTrue(self.call(self.arm).success)
        self.spin_for(0.5, command=0.12, heartbeat=False)
        self.assertAlmostEqual(self.output[-1].twist.linear.x, 0.0)
