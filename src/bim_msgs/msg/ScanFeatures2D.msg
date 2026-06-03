std_msgs/Header header        # frame_id = "livox_frame"

# Wall lines (L_lidar)
geometry_msgs/Point[] wall_p1   # p1.z 强制为 0
geometry_msgs/Point[] wall_p2
float32[] wall_angle            # [0, π)
float32[] wall_length

# Corners (C_lidar)
geometry_msgs/Point[] corner_xy
uint8[] corner_type             # 简化版统一为 2 = corner
int32[] incident_walls_offsets  # CSR 偏移，长度 = num_corners + 1
int32[] incident_walls          # CSR 内容，长度 = K
float32[] incident_angles       # 同上

# Window quality
uint32 num_frames
uint32 num_points
uint32 num_wall_points
uint32 num_lines
uint32 num_corners
