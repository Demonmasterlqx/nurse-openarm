"""Request a v1 care motion from the motion manager."""

import argparse
from uuid import uuid4

import rclpy
from rclpy.signals import SignalHandlerOptions
from action_msgs.srv import CancelGoal

from openarm_control_msgs.action import ExecuteCareMotion

from openarm_mit_bringup.motion_clients import cancel_by_id, client, new_goal_id
from .motions import NAMES
from .trajectory import SIDES


def play(node, name, speed, side):
    path = "/openarm/execute_care_motion"
    action = client(node, ExecuteCareMotion, path)
    cancel = node.create_client(CancelGoal, path + "/_action/cancel_goal")
    goal = ExecuteCareMotion.Goal(
        motion_name=name, speed_scale=speed, side=side, request_id=str(uuid4())
    )
    goal_id = new_goal_id()
    request = action.send_goal_async(goal, goal_uuid=goal_id)
    try:
        rclpy.spin_until_future_complete(node, request, timeout_sec=5.0)
        if not request.done():
            raise TimeoutError("motion manager acceptance timed out")
    except (KeyboardInterrupt, TimeoutError):
        cancel_by_id(cancel, goal_id)
        rclpy.spin_until_future_complete(node, request)
        late = request.result()
        if late.accepted:
            late.cancel_goal_async()
            rclpy.spin_until_future_complete(node, late.get_result_async())
        raise
    handle = request.result()
    if not handle.accepted:
        raise RuntimeError("motion manager rejected goal")
    result = handle.get_result_async()
    try:
        rclpy.spin_until_future_complete(node, result)
    except KeyboardInterrupt:
        rclpy.spin_until_future_complete(node, handle.cancel_goal_async(), timeout_sec=5.0)
        rclpy.spin_until_future_complete(node, result)
        raise
    outcome = result.result().result
    if not outcome.success:
        raise RuntimeError(f"{outcome.error_code}: {outcome.message}")
    return outcome


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("motion", choices=NAMES)
    parser.add_argument("--speed-scale", type=float, default=1.0)
    parser.add_argument("--side", choices=SIDES)
    args = parser.parse_args()
    if args.motion in ("handover", "salute"):
        args.side = args.side or "right"
    elif args.side:
        parser.error("--side is only used by handover and salute")
    else:
        args.side = ""
    return args


def main():
    args = arguments()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("care_motion_player")
    try:
        play(node, args.motion, args.speed_scale, args.side)
        print(f"{args.motion} succeeded")
    except (RuntimeError, TimeoutError) as exc:
        raise SystemExit(f"{args.motion} failed: {exc}") from None
    finally:
        node.destroy_node()
        rclpy.shutdown()
