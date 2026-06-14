# STUB — final schema pending design Section 3.
std_msgs/Header header
float64 w                # manipulability sqrt(det(J J^T))
float64 sigma_min        # smallest singular value
float64 condition_number # kappa
bool near_singular
