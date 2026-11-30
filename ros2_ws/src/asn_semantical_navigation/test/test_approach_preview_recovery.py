"""Offline approach preview lifecycle tests; no ROS graph or robot required."""
import time
from types import SimpleNamespace

import numpy as np
import pytest
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String

from asn_semantical_navigation.approach_goal_node import ApproachGoalNode


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class OfflineApproach:
    plan = ApproachGoalNode.plan
    on_mission_state = ApproachGoalNode.on_mission_state
    finish_approach_visualization = ApproachGoalNode.finish_approach_visualization
    clear_markers = ApproachGoalNode.clear_markers
    no_goal = ApproachGoalNode.no_goal
    status = ApproachGoalNode.status

    def __init__(self):
        self.nav2_active = self.nav_busy = False
        self.mission_state = 'PREPARING'
        self.clear_markers_when_idle = False
        self.last_plan_skip = self.last_status = None
        self.latest_goal = None
        self.locked_target_active = False
        self.target_valid = True
        self.target_received_at = time.monotonic()
        self.target = PoseStamped()
        self.target.header.frame_id = 'map'
        self.target.pose.position.x = 1.0
        self.target.pose.orientation.w = 1.0
        self.map_msg = OccupancyGrid()
        self.map_msg.header.frame_id = 'map'
        self.map_msg.info.resolution = 0.05
        self.map_msg.info.origin.position.x = -2.0
        self.map_msg.info.origin.position.y = -2.0
        self.map_msg.info.origin.orientation.w = 1.0
        self.map_grid = np.zeros((100, 100), dtype=np.int16)
        translation = SimpleNamespace(x=0.0, y=0.0)
        self.tf_buffer = SimpleNamespace(lookup_transform=lambda *a, **k:
            SimpleNamespace(transform=SimpleNamespace(translation=translation)))
        for name in ('goal_pub', 'locked_goal_pub', 'valid_pub', 'markers_pub',
                     'status_pub'):
            setattr(self, name, Publisher())
        self.logs = []

    def get_parameter(self, name):
        return SimpleNamespace(value={
            'target_timeout_s': 2.5, 'robot_frame': 'base_link',
            'clearance_m': 0.22, 'stand_off_m': 0.6,
            'target_path_clearance_m': 0.30,
        }[name])

    def get_logger(self):
        return SimpleNamespace(info=self.logs.append)

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(
            to_msg=lambda: self.target.header.stamp))

    def publish_markers(self, *args):
        pass


@pytest.mark.parametrize('terminal', ['FAILED', 'CANCELLED'])
def test_terminal_state_cleans_up_and_recovers_preview(terminal):
    node = OfflineApproach()
    node.on_mission_state(String(data=terminal))
    assert node.valid_pub.messages[-1].data is False
    node.plan()
    assert node.valid_pub.messages[-1].data is True
    assert node.latest_goal is node.goal_pub.messages[-1]
    assert not node.locked_goal_pub.messages


@pytest.mark.parametrize('guard', ['nav2_active', 'nav_busy'])
def test_navigation_suppresses_preview_and_defers_cleanup(guard):
    node = OfflineApproach()
    setattr(node, guard, True)
    node.on_mission_state(String(data='FAILED'))
    assert node.clear_markers_when_idle
    node.plan()
    node.plan()
    assert not node.goal_pub.messages
    assert len(node.logs) == 1
    assert f'{guard}=True' in node.logs[0]
    setattr(node, guard, False)
    node.plan()
    assert not node.clear_markers_when_idle
    assert node.valid_pub.messages[-1].data is True


@pytest.mark.parametrize('invalid', ['invalid', 'stale'])
def test_invalid_or_stale_target_cannot_produce_goal(invalid):
    node = OfflineApproach()
    node.on_mission_state(String(data='FAILED'))
    if invalid == 'invalid':
        node.target_valid = False
    else:
        node.target_received_at -= 10.0
    node.plan()
    assert not node.goal_pub.messages
    assert node.valid_pub.messages[-1].data is False


def test_terminal_preview_ignores_delayed_locked_target():
    node = OfflineApproach()
    node.on_mission_state(String(data='CANCELLED'))
    node.locked_target_active = True
    node.locked_target = node.target
    node.locked_target_at = time.monotonic()
    node.target_valid = False
    node.plan()
    assert not node.goal_pub.messages
    assert not node.locked_goal_pub.messages
    assert node.valid_pub.messages[-1].data is False
    node.target_valid = True
    node.plan()
    assert node.valid_pub.messages[-1].data is True
    assert not node.locked_goal_pub.messages


def test_succeeded_remains_cleaned_and_does_not_resume_preview():
    node = OfflineApproach()
    node.nav_busy = True
    node.on_mission_state(String(data='SUCCEEDED'))
    node.nav_busy = False
    node.plan()
    assert not node.clear_markers_when_idle
    assert node.valid_pub.messages[-1].data is False
    assert not node.goal_pub.messages
    assert 'mission_state=SUCCEEDED' in node.logs[-1]
