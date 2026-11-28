"""Offline model for gesture design and previews."""
from ament_index_python.packages import get_package_share_path
from openarm_mit_bringup.robot_model import Model as RobotModel
import xacro


class Model(RobotModel):
    def __init__(self):
        share = get_package_share_path("openarm_description")
        super().__init__(xacro.process_file(str(share / "urdf/openarm.urdf.xacro"), mappings={
            "robot_preset": "v1/default_bimanual", "use_fake_hardware": "true"}).toxml())
