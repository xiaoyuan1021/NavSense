# 单个障碍物（在 output_frame 下表达）
# 生成后 C++ 类型：obstacle_perception_interfaces::msg::Obstacle

std_msgs/Header header

# 本帧内唯一序号（从 0 开始）；跨帧稳定 ID 由可选跟踪模块维护
uint32 id

# 质心（output_frame 下）
geometry_msgs/Point centroid

# 轴对齐包围盒尺寸 (dx, dy, dz)，单位 m
geometry_msgs/Vector3 dimensions

# 包围盒最小 / 最大角点
geometry_msgs/Point min_pt
geometry_msgs/Point max_pt

# 质心到参考原点的水平距离 (m)
float32 distance

# 相对地面高度 (m) —— 可用于区分地面杂物与真障碍
float32 height

# 簇内点数
uint32 point_count

# 0~1 启发式置信度（定义见 docs/SPEC.md §5.3）
float32 confidence
