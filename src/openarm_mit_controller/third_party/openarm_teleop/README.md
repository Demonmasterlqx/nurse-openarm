# OpenArm Teleop reference

The KDL dynamics implementation and follower friction coefficients come from
[Enactic OpenArm Teleop](https://github.com/enactic/openarm_teleop). The local
dynamics reference preallocates the KDL work buffers. The ROS controller uses
its own chain implementation in `openarm_mit_controller/src/arm_dynamics.hpp`.

Copyright 2025–2026 Enactic, Inc. See [LICENSE.txt](LICENSE.txt) for Apache-2.0.
