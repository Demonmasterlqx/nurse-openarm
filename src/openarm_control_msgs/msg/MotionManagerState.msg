# SPDX-License-Identifier: Apache-2.0
# Published at 5 Hz and on every change on /openarm/motion_manager/state
# (depth 1, transient local).

std_msgs/Header header
string state          # idle | executing | stopping
string motion_name    # "" when idle
string request_id     # "" when idle
float32 progress
