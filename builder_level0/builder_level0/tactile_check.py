"""Checks the tactile gain with a known weight on one fingertip.

    ros2 run builder_level0 tactile_check --finger index --grams 200

Reads /allegroHand/tactile_sensors for 2 s with nothing touching (the tare), asks for the weight to be rested on the
fingertip, reads 3 s more, and prints the gain that weight implies: m g / (counts - tare). The hand should hold still
with the fingertip pointing up, so the weight presses straight on the dome. Put the gain in config/tactile.yaml.
"""

from __future__ import annotations

import argparse
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Int32MultiArray

FINGERS = ("index", "middle", "ring", "thumb")
G = 9.81


def mean_counts(node, seconds: float) -> np.ndarray:
    readings = []
    sub = node.create_subscription(Int32MultiArray, "/allegroHand/tactile_sensors",
                                   lambda msg: readings.append(list(msg.data)[:4]), qos_profile_sensor_data)
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_subscription(sub)
    if not readings:
        raise SystemExit("no readings on /allegroHand/tactile_sensors: is the hand's driver up?")
    return np.mean(readings, axis=0)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--finger", choices=FINGERS, required=True)
    parser.add_argument("--grams", type=float, required=True, help="the weight's mass")
    args, _ = parser.parse_known_args()
    rclpy.init()
    node = rclpy.create_node("tactile_check")
    k = FINGERS.index(args.finger)
    tare = mean_counts(node, 2.0)
    input(f"Tare {np.round(tare, 1).tolist()} counts. Rest the {args.grams:g} g weight on the {args.finger} "
          "fingertip, then press Enter")
    loaded = mean_counts(node, 3.0)
    delta = loaded[k] - tare[k]
    force = args.grams / 1000 * G
    print(f"{args.finger}: {tare[k]:.1f} -> {loaded[k]:.1f} counts for {force:.3f} N")
    if delta <= 0:
        print("no rise: is the weight on the dome?")
    else:
        print(f"gain = {force / delta:.5f} N per count (the sheet's estimate is 0.003)")
    node.destroy_node()
    rclpy.try_shutdown()
