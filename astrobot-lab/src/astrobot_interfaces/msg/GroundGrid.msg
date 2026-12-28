# The ground estimate on a grid: either the window around the rover in the odometry frame (what
# the controller works in: it does not move when the map is corrected), or one tile of the map
# (what the planner works in: republished when a correction moved it).
uint32 MAX_CELLS=65536
uint8 LOCAL=0
uint8 TILE=1

# stamp: the sweep the grid is current to. frame_id: the odometry frame (LOCAL) or the map
# frame (TILE).
std_msgs/Header header
uint8 kind
# Odometry epoch of the sweep (RegisteredSweep.epoch).
uint64 epoch
# Last KeyframeCorrection revision applied to the map behind this grid.
uint64 revision
# TILE: index of the tile; its origin is index * width * resolution. LOCAL: zero.
int32 tile_x
int32 tile_y
# Corner of cell (0, 0), m. Cells are row-major, rows along y: index = row * width + column.
float64 origin_x
float64 origin_y
float32 resolution
uint32 width
uint32 height
# Ground height, m, in the frame of the grid (the cell's own height where it lies thin on the
# fitted plane, the plane elsewhere). NaN: unknown.
float32[<=65536] ground
# What stands above the ground plane fitted around the cell, m: the mean of its returns plus
# twice their spread, capped by its highest return. 0 where the cell itself was not seen.
float32[<=65536] relief
# Slope of the ground around the cell: dz/dx and dz/dy.
float32[<=65536] slope_x
float32[<=65536] slope_y
# Spread of the ground around the cell about its plane, m.
float32[<=65536] roughness
# Thickness of the cell's own returns about the surface, m.
float32[<=65536] spread
