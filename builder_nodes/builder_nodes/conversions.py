"""builder_msgs to builder's Level 0 types, without rclpy: what RosBackend reads, tested on plain objects."""

from __future__ import annotations

import numpy as np
from builder.common.names import ARM, FINGERS, JOINTS
from builder.level0.types import CameraIntrinsics, Fault, JointStates, RGBDFrame, TactileReading

N_ARM = len(ARM)


def joint_states(state, target: np.ndarray) -> JointStates:
    """A Level0State's joints. `target` is what was last commanded (builder's order)."""
    return JointStates(
        position=np.array(state.position, dtype=float),
        velocity=np.array(state.velocity, dtype=float),
        effort=np.array(state.effort, dtype=float),
        target=np.asarray(target, dtype=float).copy(),
        external_torque=np.array(state.external_torque, dtype=float),
    )


def tactile(state) -> dict[str, TactileReading]:
    """Each finger's reading. The V5's domes read a load's size, not its direction, so the force vector is zero and
    only `normal` (newtons) carries the reading; skills that need a direction use geometry or the arm's torques."""
    return {finger: TactileReading(force=np.zeros(3), normal=float(newtons), center=None)
            for finger, newtons in zip(FINGERS, state.tactile)}


def faults(state) -> list[Fault]:
    return [Fault(kind, detail) for kind, detail in zip(state.fault_kinds, state.fault_details)]


def not_ready(state) -> str:
    """Why builder_level0 can't move the robot yet, or ""."""
    return "; ".join(d for k, d in zip(state.fault_kinds, state.fault_details) if k == "not_ready")


def image(msg, dtype, channels: int) -> np.ndarray:
    item = np.dtype(dtype).itemsize * channels
    rows = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.step)[:, : msg.width * item]
    shape = (msg.height, msg.width, channels) if channels > 1 else (msg.height, msg.width)
    return np.ascontiguousarray(rows).view(dtype).reshape(shape).copy()


def rgbd_frame(frame, world_from_base: np.ndarray) -> RGBDFrame:
    """A CameraFrame (rgb8 color, 32FC1 depth, pose in the robot base frame) in builder's world."""
    if frame.color.encoding != "rgb8" or frame.depth.encoding != "32FC1":
        raise ValueError(f"camera {frame.name}: expected rgb8 and 32FC1, got {frame.color.encoding} and "
                         f"{frame.depth.encoding}")
    color = image(frame.color, np.uint8, 3)
    depth = image(frame.depth, np.float32, 1)
    fx, fy, cx, cy = frame.intrinsics
    intrinsics = CameraIntrinsics(int(frame.color.width), int(frame.color.height), fx, fy, cx, cy)
    pose = world_from_base @ np.array(frame.base_from_camera, dtype=float).reshape(4, 4)
    return RGBDFrame(color=color, depth=depth, intrinsics=intrinsics, pose=pose)


assert len(JOINTS) == 23, "builder_msgs' arrays are sized for builder's 23 joints"
