# Manipulability of the space Jacobian J at one joint configuration.
# J mixes m and rad, so sigma_min and condition_number are comparable
# only for the same robot and frame.
std_msgs/Header header       # stamp of the joint state or IK solve; frame = base link
float64 w                    # sqrt(det(J J^T))
float64 sigma_min            # smallest singular value of J
float64 condition_number     # sigma_max / sigma_min; inf when singular
bool near_singular           # condition_number above the node's threshold
