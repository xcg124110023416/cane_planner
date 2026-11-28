# Input to one LFPC plan at a support boundary. Model/config parameters are saved by the recorder.
std_msgs/Header header
float64 observation_age
geometry_msgs/Point com
geometry_msgs/Vector3 velocity_yaw
uint8 support_leg
int32 step
geometry_msgs/Point goal
geometry_msgs/Point final_goal
float64 final_radius
geometry_msgs/Point[] reference
MppiReplayRegion[] regions
MppiReplayPedestrian[] pedestrians
float64[] proposal
string sampling_state
# Live first-iteration results for auditing replay.
int32 positive
int32 negative
float64 weighted_cost
