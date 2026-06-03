std_msgs/Header header

# 状态枚举（uint8 常量，ROS2 msg 没原生 enum）
uint8 STATUS_SUCCESS = 1
uint8 STATUS_AMBIGUOUS = 2
uint8 STATUS_FAILURE = 3
uint8 status

string failure_reason            # 见 m2_verifier.md §4.5

geometry_msgs/PoseWithCovariance best_pose  # T_refined (ICP 后)
float32 confidence               # = S_best
uint32 num_candidates_passed     # 通过硬门关的数量

# 可选：每个候选的全部 metric（调试用）
# 第一版可以先空着，TODO 字段或单独 debug topic
