from ament_index_python.packages import get_package_share_path
import numpy as np
import yaml

from .design import AMPLITUDE, CYCLES, wave
from .model import Model
from .trajectory import ACTION_PROFILES, MIRROR, SIDED

NAMES = tuple(ACTION_PROFILES)


def load(
    name, model=None, *, side="right", amplitude=AMPLITUDE, cycles=CYCLES
):
    if name not in NAMES:
        raise ValueError(f"Unknown care motion {name!r}")
    directory = get_package_share_path("openarm_care_motions") / "config/motions"
    with (directory / f"{name}.yaml").open() as f:
        frames = yaml.safe_load(f)["frames"]
    if name == "wave" and (amplitude, cycles) != (AMPLITUDE, CYCLES):
        frames = wave(model or Model(), amplitude, cycles)
    if side == "left" and name in SIDED:
        for f in frames:
            f["left"], f["right"] = (np.multiply(MIRROR, f[k]).tolist() for k in ("right", "left"))
    return frames
