-- Diagnostic: the stack's mapping_2d.lua with the dataset's frames and use_imu_data = false
-- (no odometry either): constant-velocity extrapolation from poses only.
include "mapping_2d.lua"
options.tracking_frame = "base_link"
options.published_frame = "base_link"
TRAJECTORY_BUILDER_2D.use_imu_data = false
return options
