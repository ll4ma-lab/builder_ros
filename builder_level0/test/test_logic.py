"""builder_level0's plain-Python parts, without ROS: the joint merge, the URDF limits, the streamers' clamps and step
limits, tactile conversion and its saturation latch, the fault latches, and the camera conversions."""

from pathlib import Path

import numpy as np
import pytest

from builder_level0.cameras import CalibrationError, color_array, depth_array, load_calibration, pose_matrix
from builder_level0.faults import COMMANDING_ACTIVE, FaultMonitor
from builder_level0.joints import ARM_ROS, HAND_ROS, JOINTS, N_ARM, JointMerger
from builder_level0.limits import Limits, limits_from_urdf
from builder_level0.streaming import Streamer
from builder_level0.tactile import Tactile

LAB_URDF = Path(__file__).resolve().parents[3] / "builder" / "assets" / "robots" / "lab" / "med14_allegro.urdf"


def test_joint_order_is_builders():
    assert JOINTS[:3] == ("arm_1", "arm_2", "arm_3") and JOINTS[7:9] == ("index_0", "index_1")
    assert JOINTS[-1] == "thumb_3" and len(JOINTS) == 23


def test_the_merge_takes_partial_messages_in_any_order():
    merge = JointMerger()
    assert merge.update(list(reversed(ARM_ROS)), list(range(7, 0, -1)), [0.5] * 7) == (True, False)
    assert merge.arm_known and not merge.hand_known
    np.testing.assert_array_equal(merge.position[:N_ARM], np.arange(1, 8))
    assert merge.update(HAND_ROS + ("gripper",), list(np.arange(17) / 10)) == (False, True)  # unknown names ignored
    assert merge.hand_known and merge.position[N_ARM + 15] == pytest.approx(1.5)
    assert merge.velocity[0] == 0.5 and merge.velocity[N_ARM] == 0.0


def urdf(joints):
    body = "".join(f'<joint name="{n}" type="revolute"><limit lower="{lo}" upper="{hi}" velocity="{v}" effort="1"/>'
                   f"</joint>" for n, lo, hi, v in joints)
    return f'<robot name="r">{body}<joint name="fixed" type="fixed"/></robot>'


def test_limits_come_from_the_urdf_in_the_order_asked():
    limits = limits_from_urdf(urdf([("b", -1, 1, 2), ("a", -2, 3, 4)]), ["a", "b"])
    np.testing.assert_array_equal(limits.lower, [-2, -1])
    np.testing.assert_array_equal(limits.velocity, [4, 2])
    with pytest.raises(ValueError, match="no limits for c"):
        limits_from_urdf(urdf([("a", -1, 1, 1)]), ["a", "c"])
    with pytest.raises(ValueError, match="aren't usable"):
        limits_from_urdf(urdf([("a", 1, -1, 1)]), ["a"])


@pytest.mark.skipif(not LAB_URDF.is_file(), reason="builder's lab URDF isn't built")
def test_the_lab_urdf_bounds_every_joint():
    limits = limits_from_urdf(LAB_URDF.read_text(), ARM_ROS + HAND_ROS)
    assert np.all(limits.upper > limits.lower) and np.all(limits.velocity > 0)
    assert limits.velocity[:N_ARM].max() < 4  # rad/s: the Med 14's joints are slow


def streamer(n=2, velocity=1.0):
    return Streamer(Limits(np.full(n, -1.0), np.full(n, 1.0), np.full(n, velocity)), period=0.01,
                    speed_fraction=0.5, margin=0.1)


def test_nothing_is_sent_before_a_measurement_and_a_target():
    s = streamer()
    assert s.tick() is None
    s.seed(np.zeros(2))
    assert s.tick() is None  # seeded, but nothing asked yet: the controller holds


def test_each_tick_moves_at_most_half_the_speed_limit():
    s = streamer()
    s.seed(np.zeros(2))
    assert s.set_target(np.array([0.5, -0.002]))
    sent = s.tick()
    np.testing.assert_allclose(sent, [0.005, -0.002])  # 0.5 * 1 rad/s * 10 ms
    assert s.limited()
    for _ in range(200):
        sent = s.tick()
    np.testing.assert_allclose(sent, [0.5, -0.002])
    assert not s.limited()


def test_targets_are_clamped_inside_the_limits_and_bad_ones_refused():
    s = streamer()
    s.seed(np.array([5.0, -5.0]))  # a measurement outside the margin is pulled in
    np.testing.assert_allclose(s.sent, [0.9, -0.9])
    assert s.set_target(np.array([2.0, 0.0]))
    for _ in range(500):
        sent = s.tick()
    np.testing.assert_allclose(sent, [0.9, 0.0])
    assert not s.set_target(np.array([np.nan, 0.0]))
    assert not s.set_target(np.zeros(3))
    np.testing.assert_allclose(s.target, [2.0, 0.0])  # the last good target stays
    with pytest.raises(ValueError, match="no room"):
        Streamer(Limits(np.zeros(1), np.full(1, 0.1), np.ones(1)), 0.01, 0.5, margin=0.06)


def test_tactile_scales_tares_and_never_goes_negative():
    t = Tactile(gain=[0.003] * 4, tare=[100, 0, 0, 0])
    np.testing.assert_allclose(t.update([1100, 1000, 0, 50]), [3.0, 3.0, 0.0, 0.15])
    np.testing.assert_allclose(t.update([50, 0, 0, 0]), [0.0, 0.0, 0.0, 0.0])


def test_a_drop_to_zero_from_high_reads_as_saturated_until_a_count_returns():
    t = Tactile(gain=[0.003] * 4, tare=[0] * 4)
    t.update([4500, 3000, 0, 0])
    newtons = t.update([0, 0, 0, 0])
    assert list(t.saturated) == [True, False, False, False]
    assert newtons[0] == pytest.approx(15.0) and newtons[1] == 0.0  # index held at the top; middle really let go
    t.update([0, 0, 0, 0])
    assert t.saturated[0]
    assert t.update([3900, 0, 0, 0])[0] == pytest.approx(11.7) and not t.saturated[0]


def test_tare_is_the_mean_while_taring():
    t = Tactile(gain=[1] * 4, tare=[0] * 4)
    t.start_tare()
    t.update([10, 20, 30, 40])
    t.update([30, 20, 10, 0])
    np.testing.assert_allclose(t.finish_tare(), [20, 20, 20, 20])
    t.start_tare()
    with pytest.raises(ValueError, match="no tactile readings"):
        t.finish_tare()


def test_a_stale_source_latches_link_lost_until_cleared():
    f = FaultMonitor(arm_timeout=0.05, hand_timeout=0.05)
    assert f.check(10.0) == []  # nothing seen yet: starting up, not lost
    f.seen("arm", 0.0), f.seen("hand", 0.0), f.seen("tactile", 0.0)
    assert f.check(0.04) == []
    f.seen("arm", 0.05), f.seen("tactile", 0.05)
    faults = f.check(0.08)
    assert [(x.kind, x.detail) for x in faults] == [("link_lost", "no hand reading for 80 ms")]
    f.seen("hand", 0.09)
    assert f.check(0.09) == faults  # latched
    f.clear()
    assert f.check(0.09) == []
    assert f.age("arm", 0.09) == pytest.approx(0.04) and f.age("camera", 0.0) == float("inf")


def test_hardware_arm_freshness_is_fris_clock_and_its_session():
    f = FaultMonitor(arm_timeout=0.05, hand_timeout=0.05, hand=False, hardware=True)
    f.fri_state((1, 0), COMMANDING_ACTIVE, 0.0)
    f.fri_state((1, 0), COMMANDING_ACTIVE, 0.04)  # the same FRI sample again: not fresh
    assert [x.kind for x in f.check(0.06)] == ["link_lost"]
    f.clear()
    f.fri_state((1, 10_000_000), 2, 0.07)
    assert [x.kind for x in f.check(0.07)] == ["safety_stop"]


def test_without_a_hand_only_the_arm_is_watched():
    f = FaultMonitor(arm_timeout=0.05, hand_timeout=0.05, hand=False)
    f.seen("arm", 0.0), f.seen("hand", 0.0)
    assert f.check(0.04) == []
    f.seen("arm", 1.0)
    assert f.check(1.0) == []


def test_pose_matrix_and_calibration(tmp_path):
    m = pose_matrix([1, 2, 3], [0, 0, np.sin(np.pi / 4), np.cos(np.pi / 4)])  # 90 degrees about z
    np.testing.assert_allclose(m[:3, :3] @ [1, 0, 0], [0, 1, 0], atol=1e-12)
    np.testing.assert_allclose(m[:3, 3], [1, 2, 3])
    with pytest.raises(CalibrationError, match="no camera calibration"):
        load_calibration(tmp_path / "none.yaml")
    body = tmp_path / "body.yaml"
    body.write_text("parent: world\nchild: env_cam_base_link\nposition: [1, 1, 1]\norientation_xyzw: [0, 0, 0, 1]\n")
    with pytest.raises(CalibrationError, match="color_optical frame in lbr_link_0"):
        load_calibration(body)
    good = tmp_path / "good.yaml"
    good.write_text("parent: lbr_link_0\nchild: color_optical\nposition: [1, 0, 0.5]\norientation_xyzw: [0, 0, 0, 1]\n")
    np.testing.assert_allclose(load_calibration(good)[:3, 3], [1, 0, 0.5])


def test_images_become_builders_arrays():
    bgr = np.zeros((2, 3, 3), dtype=np.uint8)
    bgr[..., 0] = 255  # blue
    padded = np.zeros((2, 12), dtype=np.uint8)  # rows padded to 12 bytes
    padded[:, :9] = bgr.reshape(2, 9)
    rgb = color_array("bgr8", 2, 3, 12, padded.tobytes())
    assert rgb.shape == (2, 3, 3) and rgb[0, 0, 2] == 255 and rgb[0, 0, 0] == 0
    mm = np.array([[0, 1000], [250, 65535]], dtype=np.uint16)
    np.testing.assert_allclose(depth_array("16UC1", 2, 2, 4, mm.tobytes()), [[0, 1.0], [0.25, 65.535]], rtol=1e-6)
    meters = np.array([[np.nan, 1.5]], dtype=np.float32)
    np.testing.assert_array_equal(depth_array("32FC1", 1, 2, 8, meters.tobytes()), [[0.0, 1.5]])
    with pytest.raises(ValueError, match="rgb8 or bgr8"):
        color_array("mono8", 1, 1, 1, b"\x00")
