"""Level 0 on the real robot: small arm moves and a hand open-close from where the robot is, with what Level 0
reports for each. Imports builder's Level 0 only.

    builder_ros/scripts/run_level.sh 0                # needs builder_level0 up: level0.launch.py
    builder_ros/scripts/run_level.sh 0 --hand-only

The motions, each slow (min-jerk, 3 s per move) and small:
1. hold where the robot is, 1 s
2. arm_1, arm_4 and arm_6 in turn: +0.1 rad and back
3. the index, middle and ring fingers curl 0.5 rad at joints 1 to 3, and open again
A motion stops on any fault; the report prints tracking error, tactile, faults and late control periods.
"""

from __future__ import annotations

import argparse

import numpy as np
from builder.common.names import ARM, FINGERS, JOINTS
from builder.common.runtime import add_runtime_args, setup
from builder.level0 import Hold, Level0, MinJerk, create_backend
from builder.models.scene import SceneDescription, build_scene

MOVE = 3.0  # s per move
STEP = 0.1  # rad, each arm joint
CURL = 0.5  # rad, each finger joint


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--hand-only", action="store_true", help="skip the arm moves")
    parser.add_argument("--arm-only", action="store_true", help="skip the hand moves (hand:=none)")
    add_runtime_args(parser)
    args = parser.parse_args()
    args.backends = args.backends or "ros"
    config, runtime = setup(args)

    scene = build_scene(SceneDescription("lab"), config)  # the twin: the robot's bodies, limits and kinematics
    backend = create_backend(runtime, scene, config)
    level0 = Level0(backend, config, runtime)
    start = level0.hold_target()
    print("Start (rad): arm " + " ".join(f"{q:+.3f}" for q in start[: len(ARM)]))

    steps = [("hold", Hold(start, 1.0))]
    if not args.hand_only:
        for joint in ("arm_1", "arm_4", "arm_6"):
            moved = start.copy()
            moved[JOINTS.index(joint)] += STEP
            steps += [(f"{joint} +{STEP}", MinJerk(start, moved, MOVE)), (f"{joint} back", MinJerk(moved, start, MOVE))]
    if not args.arm_only:
        curled = start.copy()
        for finger in ("index", "middle", "ring"):
            for j in (1, 2, 3):
                curled[JOINTS.index(f"{finger}_{j}")] += CURL
        steps += [("curl", MinJerk(start, curled, MOVE)), ("open", MinJerk(curled, start, MOVE))]
    steps.append(("hold", Hold(start, 1.0)))

    try:
        for name, motion in steps:
            report = level0.run(motion)
            arm_err = np.abs(report.tracking_error[: len(ARM)]).max()
            hand_err = np.abs(report.tracking_error[len(ARM):]).max()
            tactile = " ".join(f"{f[0]}{report.tactile[f].normal:4.1f}" for f in FINGERS if f in report.tactile)
            print(f"{name:12s} t={report.time:6.2f} s  arm err {arm_err * 1e3:6.2f} mrad  hand err {hand_err:5.3f} rad"
                  f"  tactile N {tactile}  late {backend.overruns}  faults "
                  + ("; ".join(f"{f.kind}: {f.detail}" for f in report.faults) or "-"))
            if report.stop:
                print("Stopped on a fault. Clear it (ros2 service call /builder/clear_faults std_srvs/srv/Trigger) "
                      "after seeing to its cause.")
                break
    finally:
        backend.close()


if __name__ == "__main__":
    main()
