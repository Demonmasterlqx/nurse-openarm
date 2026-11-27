# Copyright 2026 Enactic, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Coordinate transforms shared by WebXR output and ROS TF."""

import numpy as np
import pyarrow as pa
from scipy.spatial.transform import Rotation

# WebXR right/up/back to ROS forward/left/up.
XR_TO_ROS = Rotation.from_matrix([[0, 0, -1], [-1, 0, 0], [0, 1, 0]])
_POSE_STRUCT_TYPE = pa.struct({"pose": pa.list_(pa.float32())})


def build_pose_output(pose):
    """Wrap a scalar-first pose, optionally followed by a gripper position."""
    return pa.array([{"pose": pose}], type=_POSE_STRUCT_TYPE)


def raw_pose(pose):
    """Read a WebXR pose into Dora's scalar-first layout."""
    return [pose[k] for k in ("x", "y", "z", "qw", "qx", "qy", "qz")]


def arm_from_xr(reference, mode, neck_offset, frame_offset):
    """Return the rigid mapping from native WebXR local space to the IK origin."""
    position = np.asarray(reference[:3])
    head = Rotation.from_quat(reference[3:7], scalar_first=True)
    if mode == "relative":
        rotation = XR_TO_ROS * head.inv()
        return frame_offset - rotation.apply(position), rotation
    pivot = position + head.apply(neck_offset)
    return frame_offset - XR_TO_ROS.apply(pivot), XR_TO_ROS


def ros_pose(pose):
    """Change both the parent and child axes of a raw pose to REP-103."""
    x, y, z, w, qx, qy, qz = pose
    return -z, -x, y, w, -qz, -qx, qy
