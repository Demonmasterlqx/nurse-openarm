"""Check the installed skill server against MoveIt and two GenericSystems."""

import signal
import subprocess
from pathlib import Path

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix
from openarm_control_msgs.action import ExecuteSkill
from openarm_mit_bringup.smoke_common import result, run_smoke, until, wait_for_chain
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


def check(node):
    wait_for_chain(node)
    positions = {}
    node.create_subscription(
        JointState, "/joint_states",
        lambda msg: positions.update(zip(msg.name, msg.position)), qos_profile_sensor_data,
    )
    client = ActionClient(node, ExecuteSkill, "/openarm/execute_skill")
    server = Path(get_package_prefix("openarm_skills")) / "lib/openarm_skills/skill_server"
    with subprocess.Popen([server]) as process:
        try:
            assert client.wait_for_server(timeout_sec=60)

            def start(name):
                goal = ExecuteSkill.Goal(skill_name=name, side="right", speed_scale=0.25)
                handle = result(node, client.send_goal_async(goal))
                assert handle.accepted
                return handle

            rejected = result(node, start("gripper_open").get_result_async())
            assert rejected.result.error_code == ExecuteSkill.Result.INVALID_GOAL
            moving = start("pose_hands_up")
            until(node, "right arm moving", lambda: positions.get("openarm_right_joint4", 0) > 0.05)
            assert result(node, moving.cancel_goal_async()).goals_canceling
            stopped = result(node, moving.get_result_async())
            assert stopped.status == GoalStatus.STATUS_CANCELED, stopped.result
            assert stopped.result.error_code == ExecuteSkill.Result.CANCELED
            homed = result(node, start("pose_home").get_result_async(), timeout=30)
            assert homed.status == GoalStatus.STATUS_SUCCEEDED, homed.result
            assert homed.result.success
            until(node, "right arm home", lambda: abs(positions["openarm_right_joint4"]) < 0.01)
            print("PASS retired goal rejected, moving skill canceled, subsequent home completed", flush=True)
        finally:
            process.send_signal(signal.SIGINT)
            process.wait(timeout=10)
    assert process.returncode == 0


if __name__ == "__main__":
    run_smoke("openarm_mit_moveit.launch.py", 179, __doc__, check)
