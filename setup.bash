# Source this file from bash to use the OpenArm ROS 2 workspace.
source /opt/ros/jazzy/setup.bash
_openarm_workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export OPENARM_FUSION_PYTHON="$_openarm_workspace/src/openarm_thermal_fusion/.venv/bin/python"
if [ -f "$_openarm_workspace/install/local_setup.bash" ]; then
  source "$_openarm_workspace/install/local_setup.bash"
fi
unset _openarm_workspace
