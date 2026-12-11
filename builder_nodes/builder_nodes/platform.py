"""The `ros` platform, registered with builder through the builder.platforms entry point (pyproject.toml).

    --backends ros, or `platform: ros` in a profile

Loading this module imports neither rclpy nor builder_msgs: the factory does, when a run starts.
"""

from __future__ import annotations

import importlib.util
from dataclasses import dataclass
from pathlib import Path

from builder.common.backends import Impl, PlatformPlugin


@dataclass(frozen=True)
class RosSettings:
    state_topic: str = "/builder/level0_state"
    command_topic: str = "/builder/level0_command"
    frames_service: str = "/builder/get_frames"
    clear_service: str = "/builder/clear_faults"
    startup_timeout: float = 10.0  # s to wait for builder_level0 to be ready
    state_timeout: float = 0.1  # s without a state from builder_level0: link_lost
    service_timeout: float = 5.0  # s to wait for a service's answer


def missing(_runtime_config) -> list[str]:
    """What this machine lacks to reach the robot: rclpy and builder_msgs, from the builder-ros env."""
    return [f"{name} (run in the builder-ros env: builder_ros/scripts/run_level.sh)"
            for name in ("rclpy", "builder_msgs") if importlib.util.find_spec(name) is None]


def make(scene, config=None, settings: RosSettings | None = None):
    from builder_nodes.ros_backend import RosBackend

    return RosBackend(scene, config, settings)


PLATFORM = PlatformPlugin(
    name="ros",
    impl=Impl(RosSettings, missing=missing, required=True, ground_truth=False),
    base=Path(__file__).with_name("platform.yaml"),
    factory=make,
)
