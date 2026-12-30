# One atomic model target and its quality; never a direct actuator command.
# Header retains the original skeleton timestamp/frame (r_wrist for this implementation).
std_msgs/Header header
string model_id
# Invalid events carry no positions and must disarm downstream controllers.
bool valid
bool solver_success
string state
string detail
# Named independent model joints, radians. Names/order must be checked by consumers.
string[] joint_names
float64[] positions
# Model fitting metrics, NOT measured hardware tracking errors or safety certificates.
float64 tip_position_rms_m
float64 tip_direction_rms_rad
float64 pinch_rms_m
float64 solve_ms
