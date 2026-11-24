-- Benchmark wrapper for CARMEN logs: the stack's mapping_2d.lua with the dataset's frames and
-- the input adaptations these logs need (both documented in docs/slam/RESULTS.md):
--  * no IMU: use_imu_data = false, wheel odometry feeds the extrapolator (graph odometry
--    weights stay 0 as in the stack);
--  * no per-beam timing and scans closer than a sweep: one subdivision per scan and one scan
--    per match (num_subdivisions_per_laser_scan = 1, num_accumulated_range_data = 1), which is
--    also what unicorn-slam does.
include "mapping_2d.lua"
options.tracking_frame = "base_link"
options.published_frame = "base_link"
options.use_odometry = true
options.num_subdivisions_per_laser_scan = 1
TRAJECTORY_BUILDER_2D.use_imu_data = false
TRAJECTORY_BUILDER_2D.num_accumulated_range_data = 1
return options
