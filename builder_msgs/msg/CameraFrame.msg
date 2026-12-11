# One RGB-D frame, depth aligned to color.

string name
sensor_msgs/Image color         # rgb8
sensor_msgs/Image depth         # 32FC1, meters along the optical axis; 0 where there is no depth
float64[4] intrinsics           # fx, fy, cx, cy in pixels; the size is the images'
float64[16] base_from_camera    # row-major 4x4: the camera's optical frame (x right, y down, z forward) in the
                                # robot base frame (lbr_link_0), from the cell's calibration
