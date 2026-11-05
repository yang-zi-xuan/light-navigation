"""New navigation types retain control metadata within the existing display budget."""
import pytest
from geometry_msgs.msg import Pose
from plan_interfaces.msg import Se2Path, RelativeGoalResult
from g1_console.configuration import BUDGET_DEFAULTS
from g1_console.display import display_json


def test_se2_path_metadata_and_budget():
    message = Se2Path()
    message.plan_id = 2**54
    message.valid = False
    message.reason = 'path_collision'
    message.header.frame_id = 'map'
    message.poses = [Pose(), Pose()]
    value, sampled = display_json(message, 'plan_interfaces/msg/Se2Path', BUDGET_DEFAULTS)
    assert value['valid'] is False and value['reason'] == 'path_collision'
    assert value['plan_id'] == 2**54 and sampled == 0
    with pytest.raises(ValueError, match='pose budget'):
        display_json(message, 'plan_interfaces/msg/Se2Path', {**BUDGET_DEFAULTS, 'max_points': 1})


def test_relative_result_keeps_reference_and_matched_times():
    message = RelativeGoalResult()
    message.request_id = 'decision-42'
    message.reference_stamp.sec = 100
    message.reference_stamp.nanosec = 31
    message.matched_odom_stamp.sec = 100
    message.matched_odom_stamp.nanosec = 29
    message.accepted = True
    message.goal.pose.position.x = 4.5
    value, _ = display_json(message, 'plan_interfaces/msg/RelativeGoalResult', BUDGET_DEFAULTS)
    assert value['reference_stamp']['nanosec'] == 31
    assert value['matched_odom_stamp']['nanosec'] == 29
    assert value['goal']['pose']['position']['x'] == 4.5
