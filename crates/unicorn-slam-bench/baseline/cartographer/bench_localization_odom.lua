-- Benchmark wrapper: the stack's localization_2d.lua with the dataset's frames and wheel
-- odometry fed to the extrapolator (use_odometry = true; graph odometry weights stay 0).
include "localization_2d.lua"
options.tracking_frame = "base_link"
options.published_frame = "base_link"
options.use_odometry = true
return options
