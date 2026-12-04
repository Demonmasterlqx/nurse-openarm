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
from openarm_control_msgs.msg import DriveState
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from scipy.spatial.transform import Rotation
from std_msgs.msg import Bool, Float32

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
            "sample_us": 2799000,
            "pose_reference": web_pose([0.31, 1.42, -0.12], [0.2, -0.3, 0.4]),
            "pose_left": web_pose([-0.22, 1.18, -0.37], [-0.4, 0.1, 0.6]),
            "pose_right": web_pose([0.17, 1.05, -0.21], [0.3, -0.5, -0.2]),
            "trigger_left": 0.5,
            "trigger_right": 0.2,
        },
        state,
    )
    webxr._publish_poses(state)
    webxr._publish_poses(state)
    assert [
        call.args[2]["sample_ns"]
        for call in node.send_output.call_args_list
        if call.args[0] == "pose_right"
    ] == [2799000000] * 2
    outputs = {call.args[0]: call.args[1] for call in node.send_output.call_args_list}
    bridge = Mock()
    pending = {
        name: outputs[name.replace("target_", "pose_")].field("pose")[0].as_py()
        for name in TF_FRAMES
    }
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


@pytest.fixture
def bridge(monkeypatch):
    now = Mock(return_value=0.0)
    monkeypatch.setattr(vr_ros2_pub, "time", SimpleNamespace(monotonic=now))
    monkeypatch.setattr(vr_ros2_pub, "rclpy", Mock(ok=lambda: True))
    monkeypatch.setattr(vr_ros2_pub, "signal", Mock())
    monkeypatch.setattr(vr_ros2_pub, "TransformBroadcaster", Mock())
    monkeypatch.setattr(vr_ros2_pub, "StaticTransformBroadcaster", Mock())
    monkeypatch.setattr(vr_ros2_pub.Node, "__init__", lambda self, name: None)
    monkeypatch.setattr(
        TfBridge, "declare_parameter", Mock(return_value=SimpleNamespace(value="v1.0"))
    )
    subscriptions = {}
    monkeypatch.setattr(
        TfBridge,
        "create_subscription",
        lambda self, typ, topic, cb, qos: subscriptions.update({topic: cb}),
    )
    publishers = {}

    def publisher(self, typ, topic, qos):
        publishers[topic] = Mock(msg_type=typ, qos=qos)
        return publishers[topic]

    monkeypatch.setattr(TfBridge, "create_publisher", publisher)
    monkeypatch.setattr(TfBridge, "get_clock", Mock())
    monkeypatch.setattr(TfBridge, "destroy_node", Mock())
    node = TfBridge()
    node.get_clock().now.side_effect = lambda: vr_ros2_pub.Time(
        nanoseconds=int((3 + now()) * 1e9)
    )
    flow = Mock()
    monkeypatch.setattr(vr_ros2_pub.dora, "Node", lambda: flow)
    monkeypatch.setattr(vr_ros2_pub, "TfBridge", lambda: node)
    return SimpleNamespace(
        node=node, flow=flow, now=now, pubs=publishers, subs=subscriptions
    )


def samples(publisher):
    return [call.args[0].data for call in publisher.publish.call_args_list]


def input_event(name, value, sample_ns=3_000_000_000):
    return {
        "type": "INPUT",
        "id": name,
        "value": value,
        "metadata": {"sample_ns": sample_ns},
    }


def test_targets_publish_on_arrival_and_tf_samples_controller_frames(bridge):
    node = bridge.node
    pose = build_pose_output(np.array([1, 2, 3, 0.5, -0.5, 0.5, -0.5, -0.2]))
    batches = []
    node.publish_tf_batch = lambda batch: batches.append(set(batch))

    def events():
        for name in ("target_right", "target_right", "target_left", "controller_left"):
            yield input_event(name, pose, 2_979_000_000)
        assert node.targets["target_right"].publish.call_count == 2
        assert node.targets["target_left"].publish.call_count == 1
        assert batches == []
        bridge.now.return_value = 0.012
        yield input_event("pose_world", pose)
        yield {"type": "STOP"}

    bridge.flow.next.side_effect = events()
    vr_ros2_pub.main()
    assert batches == [{"controller_left", "target_left", "pose_world"}]
    msg = node.targets["target_right"].publish.call_args.args[0]
    assert (
        msg.header.stamp == Time(sec=2, nanosec=979000000)
        and msg.header.frame_id == "vr_arm_origin"
    )
    p, q = msg.pose.position, msg.pose.orientation
    np.testing.assert_allclose(
        [p.x, p.y, p.z, q.w, q.x, q.y, q.z, msg.gripper], pose.field("pose")[0].as_py()
    )


def test_tracking_frames_forward_controls_edges_and_available_poses(
    bridge, monkeypatch
):
    monkeypatch.setattr(webxr, "_BATCH_INPUTS", True)
    output = Mock()
    monkeypatch.setattr(webxr, "node", output)
    state = webxr._ConnectionState()
    hand = web_pose([0.3, 0.1, 0.2], [0, 0, 0])

    def events():
        for sequence, pressed in enumerate((False, True, True, False, True)):
            webxr._process_frame(
                {
                    "sequence": sequence,
                    "button_b": pressed,
                    "grip_left": 0,
                    "joystick_left": [0, 0, 0.5, 1],
                    "pose_reference": hand,
                    "sample_us": 2_999_000 + sequence,
                    "trigger_right": 1,
                    "pose_right": hand,
                },
                state,
            )
        # A late packet cannot roll back the button state or revive the left hand.
        webxr._process_frame(
            {"sequence": 3, "button_b": False, "pose_left": hand}, state
        )
        webxr._publish_poses(state)
        webxr._publish_poses(state)
        for name, value, metadata in (
            call.args for call in output.send_output.call_args_list
        ):
            yield input_event(name, value, metadata.get("sample_ns", 0))
        bridge.now.return_value = 0.012
        yield {
            "type": "ERROR",
            "error": "Timeout event stream error: Receiver timed out",
        }
        yield {"type": "STOP"}

    bridge.flow.next.side_effect = events()
    vr_ros2_pub.main()
    assert bridge.node.toggle_pub.publish.call_count == 2
    assert samples(bridge.pubs["/vr/right/b"]) == [False, True, False, True, True]
    assert samples(bridge.pubs["/vr/left/grip"]) == [0.0]
    assert samples(bridge.pubs["/vr/left/joystick_y"]) == [-1.0]
    targets = bridge.node.targets["target_right"].publish.call_args_list
    assert [call.args[0].header.stamp for call in targets] == [
        Time(sec=2, nanosec=999004000)
    ] * 2
    bridge.node.targets["target_left"].publish.assert_not_called()
    transforms = bridge.node.tf.sendTransform.call_args.args[0]
    assert {t.child_frame_id for t in transforms} == {
        "vr_head",
        "vr_world",
        "vr_right_controller",
        "vr_right_target",
    }


def test_first_latched_state_and_changes_reach_dora(bridge):
    def events():
        bridge.flow.send_output.assert_not_called()
        bridge.subs["/vr/active"](Bool(data=False))
        bridge.subs["/vr/enable"](Bool(data=False))
        bridge.subs["/vr/enable"](Bool(data=True))
        bridge.subs["/vr/active"](Bool(data=True))
        yield {"type": "STOP"}

    bridge.flow.next.side_effect = events()
    vr_ros2_pub.main()
    assert [
        (name, value[0].as_py())
        for (name, value), _ in bridge.flow.send_output.call_args_list
    ] == [
        ("teleop_state", {"enabled": False, "active": False}),
        ("teleop_state", {"enabled": True, "active": False}),
        ("teleop_state", {"enabled": True, "active": True}),
    ]


def test_each_b_rising_edge_sends_toggle_without_ack(bridge):
    axes = {"joystick_x": -0.5, "joystick_y": 0.25, "grip": 0.75}

    def events():
        for button in ("a", "x", "y"):
            yield input_event(f"button_{button}", pa.array([True]))
        for side in ("left", "right"):
            for axis, value in axes.items():
                yield input_event(
                    f"{axis}_{side}", pa.array([value], type=pa.float32())
                )
        for pressed in (False, True, True, False):
            yield input_event("button_b", pa.array([pressed]))
        assert bridge.node.toggle_pub.publish.call_count == 1
        for pressed in (True, False, True):
            yield input_event("button_b", pa.array([pressed]))
        assert bridge.node.toggle_pub.publish.call_count == 3
        yield {"type": "STOP"}

    bridge.flow.next.side_effect = events()
    vr_ros2_pub.main()
    for side, buttons in (("left", "xy"), ("right", "ab")):
        for name in (*buttons, *axes):
            pub = bridge.pubs[f"/vr/{side}/{name}"]
            assert pub.qos.depth == 1
            assert pub.qos.reliability == ReliabilityPolicy.BEST_EFFORT
            assert pub.msg_type is (Bool if name in buttons else Float32)
            if name == "b":
                assert samples(pub) == [False, True, True, False, True, False, True]
            else:
                assert samples(pub) == [axes.get(name, True)]


def test_status_tracks_both_hands_and_recovers_after_timeout(bridge):
    pose = build_pose_output(np.array([0, 0, 0, 1, 0, 0, 0, 0]))
    ready = input_event("status", pa.array(["ready"]))

    def events():
        yield ready
        yield ready
        yield input_event("target_left", pose)
        assert samples(bridge.node.status_pub) == ["waiting", "ready"]
        yield input_event("target_right", pose)
        bridge.now.return_value = 0.09
        yield input_event("target_right", pose, 3090000000)
        bridge.now.return_value = 0.101
        yield {
            "type": "ERROR",
            "error": "Timeout event stream error: Receiver timed out",
        }
        yield input_event("target_left", pose, 3101000000)
        yield {"type": "STOP"}

    bridge.flow.next.side_effect = events()
    vr_ros2_pub.main()
    assert samples(bridge.node.status_pub) == [
        "waiting",
        "ready",
        "tracking",
        "lost",
        "tracking",
        "ended",
    ]


def test_ready_after_both_targets_goes_directly_to_tracking(bridge):
    pose = build_pose_output(np.array([0, 0, 0, 1, 0, 0, 0, 0]))
    bridge.flow.next.side_effect = [
        input_event("target_right", pose),
        input_event("target_left", pose),
        input_event("status", pa.array(["ready"])),
        {"type": "STOP"},
    ]
    vr_ros2_pub.main()
    assert samples(bridge.node.status_pub) == ["waiting", "tracking", "ended"]


def test_a_rising_edge_toggles_motor_power_from_drive_state(bridge):
    def drive(side, state):
        bridge.subs[f"/openarm/{side}/drive_state"](DriveState(state=state))

    def press():
        for pressed in (True, True, False):
            yield input_event("button_a", pa.array([pressed]))

    def events():
        yield from press()  # No drive state yet: power on.
        drive("left", DriveState.ENABLED)
        drive("right", DriveState.DISABLED)
        yield from press()  # One arm powered: power off.
        drive("left", DriveState.DISABLED)
        yield from press()
        yield {"type": "STOP"}

    bridge.flow.next.side_effect = events()
    vr_ros2_pub.main()
    assert samples(bridge.pubs["/openarm/enable"]) == [True, False, True]
    assert bridge.node.toggle_pub.publish.call_count == 0


@pytest.mark.parametrize(
    "ending", [{"type": "STOP"}, {"type": "INPUT_CLOSED"}, None, KeyboardInterrupt()]
)
def test_bridge_requests_source_scoped_disable_on_exit(bridge, ending):
    pub = bridge.node.status_pub
    assert pub.qos.depth == 1 and pub.qos.durability == DurabilityPolicy.TRANSIENT_LOCAL
    assert "/vr/enable" not in bridge.pubs
    assert samples(bridge.pubs["/vr/webxr/enable_request"]) == []
    bridge.flow.next.side_effect = [ending]
    vr_ros2_pub.main()
    assert samples(bridge.node.enable_pub) == [False]
    assert samples(pub) == ["waiting", "ended"]


def test_fatal_dora_error_ends_session_with_cause(bridge, monkeypatch):
    logger = Mock()
    monkeypatch.setattr(bridge.node, "get_logger", lambda: logger)
    bridge.flow.next.side_effect = [
        {"type": "ERROR", "error": "fatal event stream error: channel closed"}
    ]
    with pytest.raises(RuntimeError, match="channel closed"):
        vr_ros2_pub.main()
    logger.error.assert_called_once_with("fatal event stream error: channel closed")
    assert samples(bridge.node.enable_pub) == [False]


def test_smoothed_target_replay_cannot_refresh_tracking(bridge):
    pose = build_pose_output(np.array([0, 0, 0, 1, 0, 0, 0, 0]))

    def events():
        yield input_event("status", pa.array(["ready"]))
        for side in ("right", "left"):
            yield input_event(f"target_{side}", pose)
        bridge.now.return_value = 0.125
        for side in ("right", "left"):
            yield input_event(f"target_{side}", pose)  # Same real WebXR frame.
        yield {"type": "STOP"}

    bridge.node.publish_tf_batch = Mock()
    bridge.flow.next.side_effect = events()
    vr_ros2_pub.main()
    assert samples(bridge.node.status_pub) == [
        "waiting",
        "ready",
        "tracking",
        "lost",
        "ended",
    ]
    assert all(
        call.args[0].header.stamp == Time(sec=3)
        for call in bridge.node.targets["target_right"].publish.call_args_list
    )
