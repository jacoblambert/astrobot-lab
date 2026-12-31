# Keyframes whose pose in the map changed since the previous revision: new keyframes and the
# ones a pose-graph update moved. Never the whole trajectory. A large update is split into
# parts that share one revision; a receiver applies a revision once all its parts arrived.
uint16 MAX_KEYFRAMES=256
# frame_id: the map frame.
std_msgs/Header header
uint64 epoch
# revision = parent_revision + 1; the first revision of a map is 1. Revisions, keyframe ids and
# the map frame go on across epochs: an epoch is one run of the odometry, and only the odometry
# frame changes with it.
uint64 revision
uint64 parent_revision
uint16 part
uint16 parts
# True when a loop closure or a landmark caused this revision (not only a new keyframe).
bool correction
KeyframePose[<=256] keyframes
# map <- odom after this revision.
geometry_msgs/Pose map_from_odom
