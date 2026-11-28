# Per-joint command for TRON1, in limxsdk motor order:
#   0 abad_L, 1 hip_L, 2 knee_L, 3 wheel_L, 4 abad_R, 5 hip_R, 6 knee_R, 7 wheel_R
# The motor drive (or the simulator) applies, at its own rate:
#   tau_out = kp * (q - q_meas) + kd * (dq - dq_meas) + tau
std_msgs/Header header
string[] name
float64[] q     # desired position [rad]
float64[] dq    # desired velocity [rad/s]
float64[] tau   # feed-forward torque [Nm]
float64[] kp    # position gain [Nm/rad]
float64[] kd    # velocity gain [Nm*s/rad]
