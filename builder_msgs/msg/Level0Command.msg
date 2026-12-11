# Level 0's targets, from the level node, one per builder control period (3 ms). builder_level0 streams the latest
# to the arm and hand controllers at their own rate, clamped to the joint limits and slew-limited.

uint64 seq
float64[7] arm                  # rad, arm_1 ... arm_7
float64[16] hand                # rad, index_0 ... thumb_3: positions for the hand's own PD
