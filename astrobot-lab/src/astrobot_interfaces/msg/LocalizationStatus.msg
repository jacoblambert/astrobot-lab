uint8 STARTING=0
uint8 HEALTHY=1
uint8 DEGRADED=2
uint8 STOPPING=3
uint8 REINITIALIZING=4
uint8 REBUILDING=5
uint8 FAULTED=6
std_msgs/Header header
uint64 epoch
uint8 state
bool motion_permitted
builtin_interfaces/Time last_pose_stamp
string reason
# What the supervisor asks of the mission, and its estimate of the horizontal position error in
# the map (m; 0 while not tracking). Set by the 0.2 supervisor.
uint8 RECOVERY_NONE=0
uint8 RECOVERY_STOP=1
uint8 RECOVERY_LOOK_AROUND=2
uint8 RECOVERY_RETURN_TO_ANCHOR=3
uint8 recovery
float32 position_error
