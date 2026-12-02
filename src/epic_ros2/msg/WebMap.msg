std_msgs/Header header
float64 cell
float64 origin_x
float64 origin_y
uint32 width
uint32 height
uint32 cells
# Consecutive min X, min Y, max X, max Y values for each boundary box.
float32[] bounds_xyxy
# Rows run from max Y to min Y. The leftmost cell uses the most significant
# bit. Each row is padded to a byte boundary.
uint8[] bitmap
# Consecutive X, Y pairs in order from the beginning of exploration.
float32[] path_xy
float32 pose_x
float32 pose_y
