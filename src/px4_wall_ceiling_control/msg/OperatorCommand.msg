# 操作入口发布的模式选择、控制启用和接管意图，供决策、mux 及飞行模式管理器使用。
# 默认话题：/operator/command。
std_msgs/Header header

# 操作模式枚举：手动、待命、吸顶、贴墙、中止、斜面。
uint8 MODE_MANUAL=0
uint8 MODE_STANDBY=1
uint8 MODE_CEILING=2
uint8 MODE_WALL=3
uint8 MODE_ABORT=4
uint8 MODE_INCLINE=5

# 请求的操作模式。
uint8 mode
# 操作者是否请求启用控制。
bool enable_control
# 请求来源。
string source
# 产生此操作请求的原因。
string reason

# Ceiling-only CH12 confirmation after recovery; wall handback remains automatic.
# 吸顶恢复后驾驶员通过 CH12 确认接管的请求时间。
time pilot_handover_request_time
