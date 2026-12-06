#!/usr/bin/python3
"""Regenerate the five checked-in joint-space definitions."""

import argparse
from pathlib import Path

from openarm_care_motions.design import design
from openarm_care_motions.model import Model

COMMENTS = {
    "raise": "Raise the open hand and the opposite fist.",
    "under": "Turn the active palm down below the supporting fist.",
    "over": "Turn the active fingers upward above the fist.",
    "hold_under": "Hold the lower pose.",
    "hold_over": "Hold the upper pose.",
    "carry": "Bring the object forward at waist height.",
    "fold": "Fold the forearm upward toward the forehead.",
    "outer_arc": "Pass between the outside and the center of the swing.",
    "inner_arc": "Pass between the center and the inside of the swing.",
    "rest": "Relax both arms, slightly forward.",
    "welcome": "Lift and open to shoulder height.",
    "elbow_out": "Through-point with the elbow outside the shoulder line.",
    "embrace": "Close slowly around the free torso space.",
    "hold": "Maintain this pose.",
    "reopen": "Open both arms before lowering.",
    "rest_holding": "At rest with the active claw closed.",
    "lift": "Pass the lift waypoint.",
    "back": "Back away horizontally with the fingers open.",
    "present": "Finish lifting, 10 cm short of the offer.",
    "offer": "Complete the slow final approach.",
    "wait": "Wait for the recipient.",
    "release": "Gradually open the active fingers.",
    "pause": "Remain open at the delivery point.",
    "withdraw": "Retract with open fingers.",
    "forehead": "Bent elbow out, fingers toward the forehead.",
    "raised": "Raise both open palms.",
    "out": "Forearm swing toward the outside.",
    "in": "Forearm swing toward the inside.",
    "center": "Cross the middle without stopping.",
}


def write(directory):
    for name, frames in design(Model()).items():
        with (directory / f"{name}.yaml").open("w") as f:
            f.write("frames:\n")
            for frame in frames:
                f.write(f"  # {COMMENTS[frame['label']]}\n")
                for i, (key, value) in enumerate(frame.items()):
                    if isinstance(value, bool):
                        value = str(value).lower()
                    f.write(f"  {'- ' if i == 0 else '  '}{key}: {value}\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    write(parser.parse_args().directory)
