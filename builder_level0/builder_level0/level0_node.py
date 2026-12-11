"""The hardware Level 0 node. See the package docstring; the topics, rates and margins are config/cell.yaml's.

    ros2 run builder_level0 level0_node --ros-args -p mode:=mock -p hand:=mock

Parameters:
    mode     mock | hardware       hardware: the arm's freshness, position and torques come from FRI (/lbr/state)
    hand     driver | mock | none  none: no hand is watched or commanded; its joints read as commanded
    cell     path to cell.yaml     default: this package's config/cell.yaml
    tactile  path to tactile.yaml  default: this package's config/tactile.yaml

Publishes /builder/level0_state (builder_msgs/Level0State) on every joint_states message. Takes /builder/
level0_command (builder_msgs/Level0Command). Services: /builder/clear_faults and /builder/tare_tactile (std_srvs/
Trigger), /builder/get_frames (builder_msgs/GetFrames).

Nothing is sent to a controller until a level node has sent a target since the node started or last cleared its
faults: until then the arm's controller and the hand's driver hold as they were. While a fault is latched nothing is
sent at all, and commands are ignored. Clearing starts again from the measured joints.
"""

from __future__ import annotations

import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from builder_msgs.msg import CameraFrame, Level0Command, Level0State
from builder_msgs.srv import GetFrames
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Float64MultiArray, Int32MultiArray, String
from std_srvs.srv import Trigger

from builder_level0.cameras import CalibrationError, color_array, depth_array, load_calibration
from builder_level0.faults import FaultMonitor
from builder_level0.joints import ARM_ROS, HAND_ROS, N_ARM, JointMerger
from builder_level0.limits import limits_from_urdf
from builder_level0.streaming import Streamer
from builder_level0.tactile import Tactile

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
RELIABLE = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)


def _config_path(value: str, name: str) -> Path:
    return Path(value) if value else Path(get_package_share_directory("builder_level0")) / "config" / name


class Level0Node(Node):
    def __init__(self) -> None:
        super().__init__("builder_level0")
        self.mode = self.declare_parameter("mode", "mock").value
        self.hand_mode = self.declare_parameter("hand", "mock").value
        if self.mode not in ("mock", "hardware") or self.hand_mode not in ("driver", "mock", "none"):
            raise ValueError(f"mode must be mock or hardware and hand driver, mock or none; got {self.mode}, "
                             f"{self.hand_mode}")
        cell_path = _config_path(self.declare_parameter("cell", "").value, "cell.yaml")
        tactile_path = _config_path(self.declare_parameter("tactile", "").value, "tactile.yaml")
        cell = yaml.safe_load(cell_path.read_text())
        tactile = yaml.safe_load(tactile_path.read_text())
        self.topics, self.stream_cfg, fault_cfg = cell["topics"], cell["stream"], cell["faults"]
        self.camera_cfg = cell.get("camera") or {}

        self.has_hand = self.hand_mode != "none"
        self.hardware = self.mode == "hardware"
        arm_timeout = fault_cfg["arm_timeout"] if self.hardware else fault_cfg["mock_arm_timeout"]
        self.faults = FaultMonitor(arm_timeout, fault_cfg["hand_timeout"], hand=self.has_hand, hardware=self.hardware)
        self.builder_timeout = fault_cfg["builder_timeout"]
        self.merge = JointMerger()
        self.tactile = Tactile(tactile["gain"], tactile["tare"], tactile["full_scale"], tactile["drop_from"])
        self.fri_position: np.ndarray | None = None
        self.fri_torque = np.zeros(N_ARM)
        self.external = np.zeros(N_ARM)
        self.arm: Streamer | None = None  # once the robot description gives the limits
        self.hand: Streamer | None = None
        self.description_error = "no robot description yet"
        self.holding = False  # faulted: nothing is sent
        self.last_command: float | None = None
        self.command_seq = 0
        self.seq = 0
        self.builder_lost = False

        self.state_pub = self.create_publisher(Level0State, self.topics["state"], RELIABLE)
        self.arm_pub = self.create_publisher(Float64MultiArray, self.topics["arm_command"], RELIABLE)
        self.hand_pub = self.create_publisher(JointState, self.topics["hand_command"], RELIABLE) if self.has_hand \
            else None
        self.create_subscription(JointState, self.topics["joint_states"], self._on_joints, qos_profile_sensor_data)
        self.create_subscription(Level0Command, self.topics["command"], self._on_command, RELIABLE)
        self.create_subscription(String, self.topics["robot_description"], self._on_description, LATCHED)
        if self.hardware:
            from lbr_fri_idl.msg import LBRState

            self.create_subscription(LBRState, self.topics["fri_state"], self._on_fri, qos_profile_sensor_data)
        if self.has_hand:
            self.create_subscription(Int32MultiArray, self.topics["tactile"], self._on_tactile, qos_profile_sensor_data)
        self.create_timer(self.stream_cfg["period"], self._stream)
        self.create_service(Trigger, "/builder/clear_faults", self._clear_faults)
        self.create_service(Trigger, "/builder/tare_tactile", self._tare)

        self.frames: dict[str, object] = {}
        self.calibration_error = ""
        self.base_from_camera = None
        if self.camera_cfg:
            try:
                self.base_from_camera = load_calibration(cell_path.parent / self.camera_cfg["calibration"])
            except CalibrationError as exc:
                self.calibration_error = str(exc)
                self.get_logger().warning(f"no camera frames will be given: {exc}")
            for key, kind in (("color", Image), ("depth", Image), ("color_info", CameraInfo)):
                self.create_subscription(kind, self.camera_cfg[key], lambda msg, key=key: self.frames.__setitem__(
                    key, msg), qos_profile_sensor_data)
        self.create_service(GetFrames, "/builder/get_frames", self._get_frames)
        self.get_logger().info(f"builder Level 0 up: mode {self.mode}, hand {self.hand_mode}; waiting for the robot "
                               f"description on {self.topics['robot_description']}")

    # --- readings ---------------------------------------------------------------------------------------------

    def _on_description(self, msg) -> None:
        try:
            limits = limits_from_urdf(msg.data, ARM_ROS + HAND_ROS)
        except Exception as exc:  # a description without these joints: say so and never move
            self.description_error = f"unusable robot description: {exc}"
            self.get_logger().error(self.description_error)
            return
        period, cfg = self.stream_cfg["period"], self.stream_cfg

        def part(sl):
            return type(limits)(limits.lower[sl], limits.upper[sl], limits.velocity[sl])

        self.arm = Streamer(part(slice(0, N_ARM)), period, cfg["arm_speed_fraction"], cfg["arm_margin"])
        self.hand = Streamer(part(slice(N_ARM, None)), period, cfg["hand_speed_fraction"], cfg["hand_margin"])
        self.description_error = ""
        self._seed()
        self.get_logger().info("joint limits read from the robot description")

    def _on_fri(self, msg) -> None:
        now = time.monotonic()
        self.faults.fri_state((msg.time_stamp_sec, msg.time_stamp_nano_sec), msg.session_state, now)
        self.fri_position = np.array(msg.measured_joint_position)
        self.fri_torque = np.array(msg.measured_torque)
        self.external = np.array(msg.external_torque)

    def _on_joints(self, msg: JointState) -> None:
        now = time.monotonic()
        arm, hand = self.merge.update(msg.name, msg.position, msg.velocity, msg.effort)
        if arm and not self.hardware:
            self.faults.seen("arm", now)
        if hand:
            self.faults.seen("hand", now)
        if (arm or hand) and not self.holding:
            self._seed(only_unseeded=True)
        self._publish_state(now)

    def _on_tactile(self, msg: Int32MultiArray) -> None:
        self.faults.seen("tactile", time.monotonic())
        self.tactile.update(msg.data)

    def _measured(self) -> np.ndarray:
        """Every joint's measured position: the arm's from FRI on hardware; the hand's as last sent without a hand."""
        position = self.merge.position.copy()
        if self.hardware and self.fri_position is not None:
            position[:N_ARM] = self.fri_position
        if not self.has_hand:
            position[N_ARM:] = self.hand.sent if self.hand is not None and self.hand.seeded else 0.0
        return position

    # --- commands ---------------------------------------------------------------------------------------------

    def _seed(self, only_unseeded: bool = False) -> None:
        """Starts the streamers from the measured joints (those not started yet, with `only_unseeded`)."""
        if self.arm is None:
            return
        measured = self._measured()
        arm_ok = np.all(np.isfinite(measured[:N_ARM]))
        if arm_ok and not (only_unseeded and self.arm.seeded):
            self.arm.seed(measured[:N_ARM])
        if not (only_unseeded and self.hand.seeded):
            if not self.has_hand:
                self.hand.seed(np.zeros(len(HAND_ROS)))
            elif np.all(np.isfinite(measured[N_ARM:])):
                self.hand.seed(measured[N_ARM:])

    def _on_command(self, msg: Level0Command) -> None:
        if self.holding or self.arm is None or not self.arm.seeded or not self.hand.seeded:
            return  # faulted or not ready: the level node sees why in the state
        if not (self.arm.set_target(np.array(msg.arm)) and self.hand.set_target(np.array(msg.hand))):
            self.get_logger().error(f"command {msg.seq} has a non-finite or missing target; ignored",
                                    throttle_duration_sec=1.0)
            return
        self.last_command = time.monotonic()
        self.command_seq = msg.seq
        if self.builder_lost:
            self.get_logger().info("the level node is sending again")
            self.builder_lost = False

    def _stream(self) -> None:
        now = time.monotonic()
        faults = self.faults.check(now)
        if faults:
            if not self.holding:
                self.get_logger().error("holding: " + "; ".join(f"{f.kind}: {f.detail}" for f in faults))
                self.holding = True
                for streamer in (self.arm, self.hand):
                    if streamer is not None:
                        streamer.target = None  # a clear starts from the measured joints, not an old target
            return
        if self.holding:  # just cleared
            self.holding = False
            self._seed()
        if self.last_command is not None and now - self.last_command > self.builder_timeout and not self.builder_lost:
            self.builder_lost = True
            self.get_logger().warning(f"no command from the level node for {self.builder_timeout} s; holding the "
                                      "last target")
        if self.arm is None:
            return
        arm = self.arm.tick()
        if arm is not None:
            self.arm_pub.publish(Float64MultiArray(data=arm.tolist()))
        hand = self.hand.tick()
        if hand is not None and self.hand_pub is not None:
            command = JointState(name=list(HAND_ROS), position=hand.tolist())  # all 16, in the driver's order
            command.header.stamp = self.get_clock().now().to_msg()
            self.hand_pub.publish(command)

    # --- state and services -----------------------------------------------------------------------------------

    def _not_ready(self) -> str:
        if self.description_error:
            return self.description_error
        if not self.arm.seeded:
            return "no arm reading yet" if not self.hardware or self.fri_position is not None else \
                "no FRI state yet (/lbr/state)"
        if not self.hand.seeded:
            return "no hand reading yet"
        return ""

    def _publish_state(self, now: float) -> None:
        msg = Level0State()
        msg.stamp = self.get_clock().now().to_msg()
        self.seq += 1
        msg.seq = self.seq
        position = self._measured()
        msg.position = np.nan_to_num(position, nan=0.0).tolist()
        msg.velocity = self.merge.velocity.tolist()
        effort = self.merge.effort.copy()
        if self.hardware:
            effort[:N_ARM] = self.fri_torque
        msg.effort = effort.tolist()
        msg.external_torque = self.external.tolist()
        msg.tactile = self.tactile.newtons.tolist()
        msg.tactile_saturated = self.tactile.saturated.tolist()
        faults = [(f.kind, f.detail) for f in self.faults.faults]
        reason = self._not_ready()
        if reason:
            faults.append(("not_ready", reason))
        msg.fault_kinds = [k for k, _ in faults]
        msg.fault_details = [d for _, d in faults]
        msg.arm_age = min(self.faults.age("arm", now), 1e9)
        msg.hand_age = min(self.faults.age("hand", now), 1e9) if self.has_hand else 0.0
        msg.command_seq = self.command_seq
        self.state_pub.publish(msg)

    def _clear_faults(self, _request, response):
        self.faults.clear()
        remaining = self.faults.check(time.monotonic())
        response.success = not remaining
        response.message = "cleared" if not remaining else "still: " + "; ".join(
            f"{f.kind}: {f.detail}" for f in remaining)
        return response

    def _tare(self, _request, response):
        if not self.has_hand:
            response.success, response.message = False, "no hand"
            return response
        self.tactile.start_tare()

        def finish():
            timer.cancel()
            try:
                tare = self.tactile.finish_tare()
                self.get_logger().info(f"tactile tare: {np.round(tare, 1).tolist()} counts")
            except ValueError as exc:
                self.get_logger().error(f"tactile tare failed: {exc}")

        timer = self.create_timer(1.0, finish)
        response.success, response.message = True, "taring for 1 s: keep the hand open and touching nothing"
        return response

    def _get_frames(self, request, response):
        name = self.camera_cfg.get("name", "")
        response.success = False
        if not self.camera_cfg:
            response.message = "no camera in cell.yaml"
        elif self.base_from_camera is None:
            response.message = self.calibration_error
        elif request.names and name not in request.names:
            response.message = f"no camera named {', '.join(request.names)}; this cell's is {name}"
        elif not all(k in self.frames for k in ("color", "depth", "color_info")):
            response.message = f"no frames from {name} yet"
        else:
            color_msg, depth_msg, info = self.frames["color"], self.frames["depth"], self.frames["color_info"]
            color = color_array(color_msg.encoding, color_msg.height, color_msg.width, color_msg.step, color_msg.data)
            depth = depth_array(depth_msg.encoding, depth_msg.height, depth_msg.width, depth_msg.step, depth_msg.data,
                                self.camera_cfg.get("depth_scale", 0.001))
            frame = CameraFrame(name=name)
            frame.color = Image(height=color.shape[0], width=color.shape[1], encoding="rgb8",
                                step=3 * color.shape[1], data=color.tobytes())
            frame.color.header = color_msg.header
            frame.depth = Image(height=depth.shape[0], width=depth.shape[1], encoding="32FC1",
                                step=4 * depth.shape[1], data=depth.astype(np.float32).tobytes())
            frame.depth.header = depth_msg.header
            k = info.k
            frame.intrinsics = [k[0], k[4], k[2], k[5]]
            frame.base_from_camera = self.base_from_camera.flatten().tolist()
            response.frames = [frame]
            response.success = True
        return response


def main() -> None:
    rclpy.init()
    node = Level0Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
