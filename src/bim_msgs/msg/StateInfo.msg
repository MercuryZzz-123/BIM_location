std_msgs/Header header

# 通用状态字段（M2 与 M3 共用此 msg）
uint8 STATE_IDLE = 0
uint8 STATE_ACCUMULATING = 1
uint8 STATE_DONE = 2
uint8 STATE_FAILED = 3
uint8 STATE_WAITING_INIT = 10
uint8 STATE_TRACKING = 11
uint8 STATE_LOST = 12
uint8 state

builtin_interfaces/Duration uptime
builtin_interfaces/Time last_transition_time
string current_state_name        # 字符串形式，方便 RViz overlay 看
float32 tracking_confidence      # M3 用；M2 阶段填 0
