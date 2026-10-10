# 一帧内的障碍物集合

std_msgs/Header header

# 聚类总数（含被 min_points / max_points / confidence 过滤掉的）
uint32 total_clusters

# 通过过滤的障碍物列表
obstacle_perception_interfaces/Obstacle[] obstacles
