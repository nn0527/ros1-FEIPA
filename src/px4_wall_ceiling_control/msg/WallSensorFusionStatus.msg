# Parameter transaction state, NOT evidence of actual EKF measurement fusion.
# 贴墙传感器融合管理节点发布的 PX4 光流和测距融合参数操作状态。
# 默认话题：/wall_perch/sensor_fusion_status。
std_msgs/Header header
# 参数管理是否启用，以及当前操作阶段和轮次。
bool enabled
string phase
string episode_id
# 原参数快照是否有效、是否需要恢复，以及参数是否已恢复。
bool snapshot_valid
bool restore_required
bool parameters_restored
# Original parameters acknowledged, application buffer elapsed, no unresolved transaction.
# Consumers must additionally require fresh post-ready sensor/estimator samples.
# 原参数已获确认、应用等待已结束且操作已清理。控制侧还需检查就绪后的新样本。
bool control_ready
# 光流和测距融合参数的原值和本轮目标值。
int32 original_flow
int32 original_range
int32 target_flow
int32 target_range
# -1 means unknown; values are only confirmed PARAM_SET/PARAM_PULL results.
# 通过参数操作确认的光流和测距融合参数值，-1 表示未知。
int32 confirmed_flow
int32 confirmed_range
# 请求时间、确认时间和可判定就绪的最早时间。
time request_stamp
time confirmed_stamp
time ready_after
# 实测倾角（度）、重试次数和当前原因。
float32 measured_tilt_deg
uint32 retry_count
string reason
