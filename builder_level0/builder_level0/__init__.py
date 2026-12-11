"""builder's Level 0 on the real Med 14 and Allegro hand: the only process that commands the robot.

It reads the arm (lbr_fri_ros2_stack), the hand and its fingertip sensors (allegro_hand_ros2_v5) and the scene camera,
publishes them as one builder_msgs/Level0State in builder's joint order and units, and streams the level node's
targets to the arm's forward_position_controller and the hand's joint_cmd, clamped and slew-limited. It never
imports builder, so it runs on the system's Python 3.10 with the lab's ROS 2 stack.

The modules other than level0_node are plain Python (numpy), tested without ROS.
"""
