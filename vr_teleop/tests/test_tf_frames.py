# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pyarrow as pa
import pytest
from builtin_interfaces.msg import Time
from dora_openarm_webxr import main as webxr
from dora_openarm_webxr.frames import build_pose_output
from scipy.spatial.transform import Rotation

from vr_teleop import vr_ros2_pub
from vr_teleop.vr_ros2_pub import TfBridge, TF_FRAMES, _arm_origin_transform
from test_model_consistency import MODEL_CASES, V1_XML, kin_for, load_urdf


def web_pose(position, angles):
    rotation = Rotation.from_euler("xyz", angles)
    return dict(
        zip(("x", "y", "z", "qx", "qy", "qz", "qw"), [*position, *rotation.as_quat()])
    )


def rigid(message):
    t, q = message.transform.translation, message.transform.rotation
    matrix = np.eye(4)
    matrix[:3, 3] = (t.x, t.y, t.z)
    matrix[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    return matrix


@pytest.mark.parametrize("mode", ["neck", "relative"])
@pytest.mark.parametrize("tool", ["parallel_link", "pinch_gripper"])
def test_webxr_tf_chain_matches_ik_target(monkeypatch, mode, tool):
    # Read the actual Dora outputs at the first sample, before smoothing introduces lag.
    monkeypatch.setattr(webxr, "_POSE_MODE", mode)
    monkeypatch.setattr(webxr, "_END_EFFECTOR", tool)
    node = Mock()
    monkeypatch.setattr(webxr, "node", node)
    state = webxr._ConnectionState()
    webxr._process_frame(
        {
            "pose_reference": web_pose([0.31, 1.42, -0.12], [0.2, -0.3, 0.4]),
            "pose_left": web_pose([-0.22, 1.18, -0.37], [-0.4, 0.1, 0.6]),
            "pose_right": web_pose([0.17, 1.05, -0.21], [0.3, -0.5, -0.2]),
            "trigger_left": 0.5,
            "trigger_right": 0.2,
        },
        state,
    )
    webxr._publish_poses(state)
    outputs = {call.args[0]: call.args[1] for call in node.send_output.call_args_list}
    bridge = Mock()
    pending = {name: outputs[name.replace("target_", "pose_")] for name in TF_FRAMES}
    bridge.get_clock.return_value.now.return_value.to_msg.return_value = Time(sec=42)
    TfBridge.publish_tf_batch(bridge, pending)
    transforms = {
        t.child_frame_id: rigid(t) for t in bridge.tf.sendTransform.call_args.args[0]
    }
    head = transforms["vr_head"]
    np.testing.assert_allclose(head[:3, 3], [0.12, -0.31, 1.42], atol=1e-6)
    world = transforms["vr_world"]
    if mode == "relative":
        np.testing.assert_allclose((world @ head)[:3, :3], np.eye(3), atol=1e-6)
        np.testing.assert_allclose(
            (world @ head)[:3, 3], webxr._FRAME_OFFSET_CELL, atol=1e-6
        )
    else:
        np.testing.assert_allclose(world[:3, :3], np.eye(3), atol=1e-6)
    basis = np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]])
    tool_turn = Rotation.from_euler("z", 90, degrees=True)
    if tool == "parallel_link":
        tool_turn *= Rotation.from_euler("x", 180, degrees=True)
    for side in ("left", "right"):
        controller = world @ transforms[f"vr_{side}_controller"]
        offset = np.linalg.inv(controller) @ transforms[f"vr_{side}_target"]
        np.testing.assert_allclose(offset[:3, 3], np.zeros(3), atol=1e-6)
        np.testing.assert_allclose(
            offset[:3, :3], basis @ tool_turn.as_matrix(), atol=1e-6
        )


def test_neutral_parallel_link_aim_matches_bent_elbow_hands(monkeypatch):
    monkeypatch.setattr(webxr, "_END_EFFECTOR", "parallel_link")
    neutral = [0, 0, 0, 1, 0, 0, 0]
    transform = webxr.arm_from_xr(
        neutral, "neck", webxr._NECK_PIVOT_OFFSET, webxr._FRAME_OFFSET_CELL
    )
    target = webxr._adjust_pose(neutral, *transform)

    joints = np.zeros(8)
    joints[3] = np.pi / 2
    hands = kin_for(V1_XML).fk_bimanual(joints, joints)
    for hand in hands:
        # q and -q represent the same hand orientation in arm_origin.
        np.testing.assert_allclose(abs(target[3:] @ hand[3:]), 1, rtol=0, atol=1e-6)


@pytest.mark.parametrize("arm_type,xml,tip", MODEL_CASES)
def test_static_origin_matches_ik_model(arm_type, xml, tip):
    robot = load_urdf(arm_type)
    parent, position, rotation = _arm_origin_transform(robot, arm_type)
    assert parent == "openarm_body_link0"
    data = kin_for(xml).setup.data
    # Both models center the site between the mounts. Their v2 shoulder
    # spacings differ by 2 mm; the midpoint is shared.
    suffix = "link0" if arm_type == "v1.0" else "base_link"
    mounts = [f"openarm_{side}_{suffix}" for side in ("left", "right")]
    origins = [robot.find(f"joint/child[@link='{m}']/../origin") for m in mounts]
    urdf_center = np.mean(
        [np.fromstring(o.get("xyz"), sep=" ") for o in origins], axis=0
    )
    mjcf_center = np.mean([data.body(m).xpos for m in mounts], axis=0)
    site = data.site("arm_origin")
    np.testing.assert_allclose(
        position - urdf_center, site.xpos - mjcf_center, atol=1e-7
    )
    # Express both orientations relative to the same shoulder.
    shoulder = Rotation.from_euler("xyz", np.fromstring(origins[0].get("rpy"), sep=" "))
    expected = data.body(mounts[0]).xmat.reshape(3, 3).T @ site.xmat.reshape(3, 3)
    np.testing.assert_allclose(
        (shoulder.inv() * rotation).as_matrix(), expected, atol=1e-7
    )


def test_targets_publish_on_arrival_and_tf_samples_controller_frames(monkeypatch):
    now = Mock(return_value=0.0)
    monkeypatch.setattr(vr_ros2_pub, "time", SimpleNamespace(monotonic=now))
    monkeypatch.setattr(vr_ros2_pub.rclpy, "ok", lambda: True)
    monkeypatch.setattr(vr_ros2_pub.rclpy, "spin_once", Mock())
    bridge = Mock(targets={f"target_{s}": Mock() for s in ("left", "right")})
    bridge.get_clock.return_value.now.return_value.to_msg.return_value = Time(sec=3)
    pose = build_pose_output(np.array([1, 2, 3, 0.5, -0.5, 0.5, -0.5, -0.2]))
    batches = []
    bridge.publish_tf_batch.side_effect = lambda batch: batches.append(set(batch))

    def events():
        for name in (
            "target_right",
            "target_right",
            "target_left",
            "controller_left",
            "command",
        ):
            yield {
                "type": "INPUT",
                "id": name,
                "value": pa.array(["quit"]) if name == "command" else pose,
            }
        assert bridge.targets["target_right"].publish.call_count == 2
        assert bridge.targets["target_left"].publish.call_count == 1
        assert bridge.commands.publish.call_args.args[0].data == "quit"
        assert batches == []
        now.return_value = 0.012
        yield {"type": "INPUT", "id": "pose_world", "value": pose}
        yield {"type": "STOP"}

    flow = Mock()
    flow.next.side_effect = events()
    TfBridge.run(bridge, flow)
    assert batches == [{"controller_left", "target_left", "pose_world"}]
    msg = bridge.targets["target_right"].publish.call_args.args[0]
    assert msg.header.stamp.sec == 3 and msg.header.frame_id == "vr_arm_origin"
    p, q = msg.pose.position, msg.pose.orientation
    np.testing.assert_allclose(
        [p.x, p.y, p.z, q.w, q.x, q.y, q.z, msg.gripper], pose.field("pose")[0].as_py()
    )
