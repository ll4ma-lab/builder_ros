"""RosBackend: builder's Level 0 interface over ROS 2, a client of builder_level0 (builder_ros/builder_level0).

Level 0's loop runs here at CONTROL_DT (3 ms): each step() publishes a Level0Command and waits out the period on the
monotonic clock. A background executor keeps the latest Level0State. builder_level0 does the rest: it streams the
targets to the controllers at their 10 ms, clamped and slew-limited, and latches the robot's faults.

The robot's bodies, joint limits and forward kinematics come from a twin: builder's own MuJoCo model of the scene,
which is never stepped. Its joints are set from the measured ones when frames() is asked for.

There is no ground truth: privileged() is None, and the frames come without truth.
"""

from __future__ import annotations

import threading
import time

import mujoco
import numpy as np
import rclpy
from builder.common.config import Config
from builder.common.names import ARM, JOINTS
from builder.level0.backend import Backend
from builder.level0.cameras import NoCameras
from builder.level0.mujoco_backend import MuJoCoBackend
from builder.level0.types import Fault, JointStates, ObjectInfo, Pose, RGBDFrame, RobotDescription, TactileReading
from builder_msgs.msg import Level0Command, Level0State
from builder_msgs.srv import GetFrames
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

from builder_nodes import conversions
from builder_nodes.platform import RosSettings

RELIABLE = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
BASE_BODY = "lbr_link_0"  # the robot base frame camera calibrations are given in


class RosBackend(Backend):
    hand_command = "position"

    def __init__(self, scene, config: Config | None = None, settings: RosSettings | None = None):
        self.config = config or Config()
        self.settings = settings or RosSettings()
        self.control_dt = self.config.level0.control_dt
        self.twin = MuJoCoBackend(scene, self.config)  # structure only: bodies, limits, forward kinematics
        self._twin_qadr = np.array([scene.model.joint(n).qposadr[0] for n in JOINTS])
        self._time = 0.0
        self._seq = 0
        self.overruns = 0  # control periods that ran late by more than a period
        self._local_faults: list[Fault] = []
        self._state: Level0State | None = None
        self._state_at = 0.0
        self._lock = threading.Lock()

        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node("builder_level_node")
        self.node.create_subscription(Level0State, self.settings.state_topic, self._on_state, RELIABLE)
        self._command_pub = self.node.create_publisher(Level0Command, self.settings.command_topic, RELIABLE)
        self._frames = self.node.create_client(GetFrames, self.settings.frames_service)
        self._clear = self.node.create_client(Trigger, self.settings.clear_service)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.node)
        self._spin = threading.Thread(target=self._executor.spin, daemon=True, name="ros_backend")
        self._spin.start()

        self._wait_until_ready()
        state = self._latest()
        self._target = np.array(state.position, dtype=float)  # hold where the robot is
        self._deadline = time.monotonic()

    # --- the link to builder_level0 -----------------------------------------------------------------------------

    def _on_state(self, msg: Level0State) -> None:
        with self._lock:
            self._state, self._state_at = msg, time.monotonic()

    def _latest(self) -> Level0State:
        with self._lock:
            return self._state

    def _wait_until_ready(self) -> None:
        end = time.monotonic() + self.settings.startup_timeout
        reason = f"no state on {self.settings.state_topic}: is builder_level0 running (level0.launch.py)?"
        while time.monotonic() < end:
            state = self._latest()
            if state is not None:
                reason = conversions.not_ready(state)
                if not reason:
                    return
            time.sleep(0.05)
        self.close()
        raise RuntimeError(f"the robot isn't ready after {self.settings.startup_timeout:g} s: {reason}")

    def _call(self, client, request, what: str):
        if not client.wait_for_service(timeout_sec=self.settings.service_timeout):
            raise RuntimeError(f"{what}: no {client.srv_name} service; is builder_level0 running?")
        future = client.call_async(request)
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(self.settings.service_timeout):
            raise RuntimeError(f"{what}: {client.srv_name} didn't answer in {self.settings.service_timeout:g} s")
        return future.result()

    def close(self) -> None:
        self._executor.shutdown()
        self.node.destroy_node()

    # --- Backend ---------------------------------------------------------------------------------------------------

    def step(self, arm_targets: np.ndarray, hand: np.ndarray, arm_velocities: np.ndarray | None = None) -> None:
        self._seq += 1
        self._target = np.concatenate([arm_targets, hand]).astype(float)
        self._command_pub.publish(Level0Command(seq=self._seq, arm=self._target[: len(ARM)].tolist(),
                                                hand=self._target[len(ARM):].tolist()))
        self._deadline += self.control_dt
        now = time.monotonic()
        if now < self._deadline:
            time.sleep(self._deadline - now)
        elif now > self._deadline + self.control_dt:
            self.overruns += 1
            self._deadline = now  # don't race to catch up
        self._time += self.control_dt

    def joints(self) -> JointStates:
        return conversions.joint_states(self._latest(), self._target)

    def tactile(self) -> dict[str, TactileReading]:
        return conversions.tactile(self._latest())

    def cameras(self, names=None) -> dict[str, RGBDFrame]:
        response = self._call(self._frames, GetFrames.Request(names=list(names or [])), "camera frames")
        if not response.success:
            raise NoCameras(f"builder_level0 gave no camera frames: {response.message}")
        world_from_base = self._world_from_base()
        return {frame.name: conversions.rgbd_frame(frame, world_from_base) for frame in response.frames}

    def privileged(self) -> None:
        return None

    def faults(self) -> list[Fault]:
        with self._lock:
            state, age = self._state, time.monotonic() - self._state_at
        if age > self.settings.state_timeout and not any(f.kind == "link_lost" for f in self._local_faults):
            self._local_faults.append(Fault("link_lost", f"no state from builder_level0 for {age * 1e3:.0f} ms"))
        return conversions.faults(state) + self._local_faults

    def clear_faults(self) -> None:
        response = self._call(self._clear, Trigger.Request(), "clearing faults")
        self._local_faults = []
        if not response.success:
            raise RuntimeError(f"builder_level0 couldn't clear its faults: {response.message}")
        self._target = np.array(self._latest().position, dtype=float)
        self._deadline = time.monotonic()

    def joint_limits(self) -> tuple[np.ndarray, np.ndarray]:
        return self.twin.joint_limits()

    def robot(self) -> RobotDescription:
        return self.twin.robot()

    def objects(self) -> dict[str, ObjectInfo]:
        return self.twin.objects()

    def frames(self) -> dict[str, Pose]:
        self._pose_twin()
        return self.twin.frames()

    @property
    def time(self) -> float:
        return self._time

    def _pose_twin(self) -> None:
        model, data = self.twin.model, self.twin.data
        data.qpos[self._twin_qadr] = self._latest().position
        mujoco.mj_kinematics(model, data)

    def _world_from_base(self) -> np.ndarray:
        self._pose_twin()
        body = self.twin.data.body(BASE_BODY)
        out = np.eye(4)
        out[:3, :3] = body.xmat.reshape(3, 3)
        out[:3, 3] = body.xpos
        return out
