-- Benchmark wrapper: the stack's localization_2d.lua (+ mapping_2d.lua) with only the frame
-- names changed to the dataset's frames.
include "localization_2d.lua"
options.tracking_frame = "base_link"
options.published_frame = "base_link"
return options
