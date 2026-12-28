# One observation of a landmark, from any sensor. The pose graph associates observations to
# landmarks; a sensor front end only reports what it saw.
uint8 KIND_ROCK=0
uint8 KIND_STRUCTURE=1
uint8 KIND_VISUAL=2
# stamp: time of the observation. frame_id: the body frame.
std_msgs/Header header
uint64 epoch
uint8 kind
# Track assigned by the observing front end (same object across sweeps); 0 when untracked.
uint64 track_id
# Identity of a surveyed landmark when the front end knows it; 0 otherwise.
uint64 landmark_id
geometry_msgs/Point position
# Row-major 3x3 covariance of position, m^2.
float64[9] covariance
# Characteristic radius, m; 0 when unknown.
float32 size
float32[<=32] descriptor
