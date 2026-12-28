# One deskewed LiDAR sweep and the pose it was registered at. Published by the LIO front end;
# the terrain builds its patches from these, so it needs no pose timeline of its own.
uint32 MAX_POINTS=131072
# stamp: end of the sweep. frame_id: the odometry frame.
std_msgs/Header header
# Odometry epoch: changes when the odometry restarts. The odometry frame of one epoch is
# unrelated to that of another; keyframe ids and the map go on.
uint64 epoch
# Strictly increasing within an epoch.
uint64 sweep_id
# Keyframe this sweep is attached to. A keyframe's pose in the map can be corrected later
# (KeyframeCorrection); the sweep's pose relative to its keyframe never changes.
uint64 keyframe_id
bool is_keyframe
geometry_msgs/Pose odom_from_body
geometry_msgs/Pose keyframe_from_body
# Gravity direction in the body frame (unit vector), for tilt-aware terrain tests.
geometry_msgs/Vector3 gravity_in_body
# Points in the body frame at header.stamp, motion-compensated: x0 y0 z0 x1 y1 z1 ...
float32[<=393216] points
