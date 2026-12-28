# Health of the LiDAR-inertial estimator. The supervisor derives motion permission from this,
# not from agreement with an external fix.
uint8 INITIALIZING=0
uint8 TRACKING=1
uint8 DEGENERATE=2
uint8 LOST=3
std_msgs/Header header
uint64 epoch
uint8 state
# Number of weakly observed directions in the last scan update (0 = fully constrained).
uint8 degenerate_directions
# Observability of each body direction in the last update, 0 (none) .. 1 (well constrained):
# x y z roll pitch yaw.
float32[6] observability
# 1-sigma uncertainty of the pose in the map: x y z (m), roll pitch yaw (rad).
float32[6] sigma
# RMS point-to-plane residual (m) and number of matched points of the last update.
float32 residual_rms
uint32 matched_points
# Distance (m) and time (s) since the last accepted loop closure or landmark re-observation.
float32 distance_since_anchor
float32 time_since_anchor
uint32 keyframes
uint32 landmarks
uint32 closures_accepted
uint32 closures_rejected
# Duration of the last update, ms.
float32 update_ms
string reason
