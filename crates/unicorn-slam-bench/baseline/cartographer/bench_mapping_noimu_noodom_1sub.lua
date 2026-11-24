-- Diagnostic (RESULTS §6): stack mapping_2d.lua, dataset frames, no IMU, NO odometry, one
-- subdivision / one scan per match (CARMEN logs).
include "mapping_2d.lua"
options.tracking_frame = "base_link"
options.published_frame = "base_link"
options.use_odometry = false
options.num_subdivisions_per_laser_scan = 1
TRAJECTORY_BUILDER_2D.use_imu_data = false
TRAJECTORY_BUILDER_2D.num_accumulated_range_data = 1
return options
