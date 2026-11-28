"""Check v1 mode rejection, measured handover and early cancellation on GenericSystem."""

import signal
import subprocess
import sys
from pathlib import Path

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix, get_package_share_path
from rclpy.action import ActionClient

from openarm_control_msgs.action import ExecuteCareMotion
from openarm_mit_bringup.openarm_mode import switch_mode
from openarm_mit_bringup.smoke_common import result, run_smoke, wait_for_chain


def check(node, arm_type):
    if arm_type != "v1.0":
        raise ValueError("care motions require v1.0")
    wait_for_chain(node)
    package = "openarm_care_motions"
    executable = Path(get_package_prefix(package)) / "lib" / package / "care_motion_server"
    server = subprocess.Popen([executable])
    try:
        action = ActionClient(node, ExecuteCareMotion, "/openarm/execute_care_motion")
        assert action.wait_for_server(timeout_sec=120.0)
        goal = ExecuteCareMotion.Goal(motion_name="salute", side="right", speed_scale=1.0)
        handle = result(node, action.send_goal_async(goal))
        refusal = result(node, handle.get_result_async())
        assert refusal.status == GoalStatus.STATUS_ABORTED and refusal.result.error_code != 0
        assert "impedance" in refusal.result.message, refusal.result
        switch_mode(node, "impedance")
        smoke = get_package_share_path(package) / "scripts/smoke_motion.py"
        subprocess.run([sys.executable, str(smoke), "handover"], check=True, timeout=120.0)
        # Issue the second goal from the first result, before parking completes.
        for _ in range(2):
            handle = result(node, action.send_goal_async(goal))
            follow = result(node, handle.get_result_async(), timeout=60.)
            assert follow.status == GoalStatus.STATUS_SUCCEEDED and follow.result.success, follow.result
        handle = result(node, action.send_goal_async(goal))
        assert result(node, handle.cancel_goal_async()).goals_canceling
        stopped = result(node, handle.get_result_async(), timeout=20.0)
        assert (
            stopped.status == GoalStatus.STATUS_CANCELED
            and stopped.result.error_code == stopped.result.CANCELED
        )
        print("PASS: gravity refusal, handover, back-to-back salutes and early cancel", flush=True)
    finally:
        server.send_signal(signal.SIGINT)
        code = server.wait(timeout=15.0)
        print(f"care_motion_server exit={code}", flush=True)
        assert code == 0


if __name__ == "__main__":
    run_smoke(
        "openarm_mit.bimanual.launch.py",
        193,
        __doc__,
        check,
        control_mode="gravity",
        launch_args=["vr_ik:=false"],
    )
