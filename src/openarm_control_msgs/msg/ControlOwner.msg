# SPDX-License-Identifier: Apache-2.0
# /openarm/control/owner (depth 1, transient local), published on every change
# and at 2 Hz.

std_msgs/Header header
string owner                        # "" | bringup | vr | care_motion | moveit
builtin_interfaces/Time lease_until # zero when owner is ""
bool parking                        # true while stopping; owner is empty and acquire is refused
