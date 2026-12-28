# Resources and health of the ground map (astrobot_groundmap), once per tile tick.
std_msgs/Header header
uint64 epoch
# Last KeyframeCorrection revision applied, and revisions that were skipped or incomplete.
uint64 revision
uint32 revisions_missed
# Patches held, and the cells behind them (bytes); the ceiling is the node's max_blocks.
uint32 patches
uint64 bytes
uint64 returns_used
uint64 returns_dropped
# Patches let go at the memory ceiling, farthest first.
uint64 patches_dropped
# Map tiles waiting to be recomposed.
uint32 tiles_pending
# Time spent, ms: adding a sweep (mean since the last status), the last local window, the tiles
# of the last tick.
float32 add_ms
float32 local_ms
float32 tiles_ms
