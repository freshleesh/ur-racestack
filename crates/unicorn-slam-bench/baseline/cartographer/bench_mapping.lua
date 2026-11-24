-- Benchmark wrapper: the stack's mapping_2d.lua (copied unchanged next to this file at run
-- time) with only the frame names changed to the dataset's frames.
include "mapping_2d.lua"
options.tracking_frame = "base_link"
options.published_frame = "base_link"
return options
