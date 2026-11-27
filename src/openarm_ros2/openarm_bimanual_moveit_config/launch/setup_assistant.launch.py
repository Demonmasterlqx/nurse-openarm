from pathlib import Path
import sys

from moveit_configs_utils.launches import generate_setup_assistant_launch

sys.path.insert(0, str(Path(__file__).parent))
from openarm_moveit_launch import standalone_launch


def generate_launch_description():
    return standalone_launch(generate_setup_assistant_launch)
