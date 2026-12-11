"""What RosBackend makes of builder_level0's messages, and the ros platform's registration, without ROS. Run in
builder's environment: cd ../builder && PYTHONPATH=../builder_ros/builder_nodes uv run pytest ../builder_ros/builder_nodes"""

from types import SimpleNamespace

import numpy as np
import pytest
from builder.common import backends
from builder.common.backends import load_plugins, load_profile

from builder_nodes import conversions
from builder_nodes.platform import PLATFORM, RosSettings, missing


def state(**changes):
    base = dict(position=np.arange(23) / 10, velocity=np.ones(23), effort=np.zeros(23), external_torque=np.full(7, 2.0),
                tactile=[0.0, 1.5, 0.0, 3.0], fault_kinds=[], fault_details=[])
    return SimpleNamespace(**{**base, **changes})


def test_joints_carry_the_commanded_target():
    target = np.full(23, 0.5)
    joints = conversions.joint_states(state(), target)
    assert joints["arm_2"].position == pytest.approx(0.1) and joints["thumb_3"].position == pytest.approx(2.2)
    assert joints["arm_1"].external_torque == 2.0 and joints["index_0"].external_torque is None
    target[0] = 9.0
    assert joints.target[0] == 0.5  # a copy


def test_tactile_is_a_magnitude_without_direction():
    readings = conversions.tactile(state())
    assert list(readings) == ["index", "middle", "ring", "thumb"]
    assert readings["middle"].normal == 1.5 and readings["thumb"].normal == 3.0
    assert np.all(readings["middle"].force == 0) and readings["middle"].center is None


def test_faults_and_readiness():
    s = state(fault_kinds=["link_lost", "not_ready"], fault_details=["no hand reading for 80 ms", "no arm reading yet"])
    assert [(f.kind, f.detail) for f in conversions.faults(s)] == [("link_lost", "no hand reading for 80 ms"),
                                                                   ("not_ready", "no arm reading yet")]
    assert conversions.not_ready(s) == "no arm reading yet"
    assert conversions.not_ready(state()) == ""


def test_a_camera_frame_lands_in_builders_world():
    color = np.arange(2 * 3 * 3, dtype=np.uint8).reshape(2, 3, 3)
    depth = np.array([[0.0, 1.0, 2.0], [0.5, 0.0, 1.5]], dtype=np.float32)
    padded = np.zeros((2, 16), dtype=np.uint8)
    padded[:, :9] = color.reshape(2, 9)
    base_from_camera = np.eye(4)
    base_from_camera[:3, 3] = [0.1, 0.0, 0.0]
    world_from_base = np.eye(4)
    world_from_base[:3, 3] = [0.0, 0.0, 1.0]
    frame = SimpleNamespace(
        name="env_cam",
        color=SimpleNamespace(encoding="rgb8", height=2, width=3, step=16, data=padded.tobytes()),
        depth=SimpleNamespace(encoding="32FC1", height=2, width=3, step=12, data=depth.tobytes()),
        intrinsics=[600.0, 601.0, 1.0, 0.5], base_from_camera=base_from_camera.flatten().tolist())
    rgbd = conversions.rgbd_frame(frame, world_from_base)
    np.testing.assert_array_equal(rgbd.color, color)
    np.testing.assert_array_equal(rgbd.depth, depth)
    assert (rgbd.intrinsics.width, rgbd.intrinsics.height, rgbd.intrinsics.fy) == (3, 2, 601.0)
    np.testing.assert_allclose(rgbd.pose[:3, 3], [0.1, 0.0, 1.0])
    assert rgbd.truth is None


class Entry:
    name, value = "ros", "builder_nodes.platform:PLATFORM"

    def load(self):
        return PLATFORM


@pytest.fixture
def ros_platform(monkeypatch):
    """The ros platform declared as the entry point would, undone afterward."""
    import dataclasses

    roles = {n: dataclasses.replace(r, impls=dict(r.impls)) for n, r in backends.all_roles().items()}
    monkeypatch.setattr(backends, "_ROLES", roles)
    monkeypatch.setattr(backends, "_PLUGINS", dict(backends.platform_plugins()))
    if "ros" not in backends._PLUGINS:
        load_plugins([Entry()])


def test_the_ros_platform_base_loads_without_truth(ros_platform):
    profile = load_profile("ros")
    assert profile.platform == "ros" and profile.roles["platform"] == "ros"
    assert profile.roles["segmenter"] == "ll4ma_perception" and profile.roles["pose_estimator"] == "ll4ma_pose_estimation"
    assert profile.settings["platform"] == RosSettings()
    with pytest.raises(backends.BackendError, match="reads the simulator's ground truth"):
        load_profile("ros", ["level1.segmenter=truth"])


def test_missing_names_the_env(monkeypatch):
    import importlib.util

    monkeypatch.setattr(importlib.util, "find_spec", lambda name: None)
    assert missing(None) == [f"{n} (run in the builder-ros env: builder_ros/scripts/run_level.sh)"
                             for n in ("rclpy", "builder_msgs")]
