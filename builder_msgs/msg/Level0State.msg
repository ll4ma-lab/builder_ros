# Level 0's readings from the real robot. builder_level0 publishes one on every hand update (about 333 Hz).
# Joints are in builder's JOINTS order (builder.common.names): arm_1 ... arm_7, then index_0 ... thumb_3.

builtin_interfaces/Time stamp   # when the node assembled this state (its clock)
uint64 seq

float64[23] position            # rad. The arm's is FRI's measured position on hardware (/lbr/state), else joint_states
float64[23] velocity            # rad/s
float64[23] effort              # N m. The arm's measured torque; the hand's commanded torque
float64[7] external_torque      # N m, FRI's estimate; zeros on mock hardware

float64[4] tactile              # N per finger (index, middle, ring, thumb), tared and scaled (config/tactile.yaml)
bool[4] tactile_saturated       # past the sensor's range; the value is the range's top

string[] fault_kinds            # latched until /builder/clear_faults: link_lost, safety_stop
string[] fault_details

float64 arm_age                 # s since the last arm reading
float64 hand_age                # s since the last hand reading
uint64 command_seq              # seq of the last Level0Command the node took
