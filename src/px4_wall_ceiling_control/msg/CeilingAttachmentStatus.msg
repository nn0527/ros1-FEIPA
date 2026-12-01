# 吸顶决策节点发布的任务状态和控制诊断，供飞行模式管理器、控制台等读取。
# 默认话题：/ceiling_attachment/status。
std_msgs/Header header

# 吸顶状态机阶段：正常飞行、吸顶待命、接近、接触控制、保持、脱离、恢复、中止。
uint8 STATE_NORMAL_FLIGHT=0
uint8 STATE_CEILING_ARMED=1
uint8 STATE_APPROACH=2
uint8 STATE_ATTACH_CONTROL=3
uint8 STATE_SURFACE_HOLD=4
uint8 STATE_DETACH=5
uint8 STATE_RECOVERY_HOVER=6
uint8 STATE_ABORT=7

# 当前阶段编号及名称，以及吸顶控制是否启用。
uint8 state
string state_name
bool enabled
# 控制权申请、续持和候选有效性。
bool acquire_request
bool keep_ownership
bool candidate_valid
# 测距、里程计和飞行状态是否仍在时效范围内。
bool range_fresh
bool odom_fresh
bool flight_state_fresh
# 接触确认、距离稳定性和故障标志。
bool attach_confirmed
bool distance_stable
bool fault_detected
bool detach_failed
# Latched APPROACH timeout: keep FAULT output until actual POSCTL handover.
bool approach_timed_out
# 积分复位和轮子停止请求。
bool integral_reset_request
bool wheel_stop_request
# 旧机构接口的兼容字段，当前流程保留默认值 false。
bool mechanism_release_requested
bool mechanism_release_confirmed
# 原始、滤波和目标测距，以及实际和目标压缩量，单位 m。
float32 ceiling_distance_raw_m
float32 ceiling_distance_filtered_m
float32 target_distance_m
float32 compression_m
float32 target_compression_m
# ROS/MAVROS ENU convention: positive z means upward/toward a horizontal ceiling.
float32 approach_velocity_z_enu_mps
# PX4 body FRD convention retained from the reference: negative z is upward thrust.
float32 thrust_body_z_normalized
# 姿态目标及其有效性，以及累计故障次数和当前原因。
bool attitude_setpoint_valid
geometry_msgs/Quaternion attitude_setpoint
uint32 fault_count
string reason

# Console test gates and ENU height-difference feedback.
# 控制台启动条件，以及脱离后的下降高度和就绪状态。
bool activation_ready
float32 detach_start_height_m
float32 descended_height_m
bool detach_height_ready

# Barometer source and frozen ceiling-HOLD pressure baseline (Pa).
# 高度来源、气压计时效以及保持阶段冻结的气压参考。
string height_source
bool baro_fresh
bool baro_reference_ready
float32 baro_pressure_pa
float32 hold_pressure_pa

# Ceiling POSCTL capture, free-flight motion envelope and recovery diagnostics.
# 吸顶运动控制就绪、暂停、恢复，以及漂移、倾角和参考量。
bool motion_control_enabled
bool motion_ready
bool baseline_ready
bool motion_paused
bool recovery_ready
float32 horizontal_drift_m
float32 horizontal_speed_mps
float32 actual_tilt_deg
float32 actual_body_rate_deg_s
float32 yaw_reference_rad
float32 recovery_target_height_m
float32 target_vertical_speed_mps
string motion_reason

# HOLD watchdog: explicit abort requests PX4 AUTO.LAND through the mode manager.
# 接触保持计时和超时后的降落请求，附带动作标识。
bool abort_land_requested
bool hold_timed_out
string abort_maneuver_id
float32 hold_elapsed_s
float32 hold_timeout_s

# Ceiling manual/automatic horizontal coordination.
# 遥控修正和自动水平控制的协调状态，以及位置回拉权重。
bool rc_manual_coordination_enabled
bool rc_manual_feedback_ready
bool rc_manual_active
float32 rc_position_weight

# Stable recovery attitude is held until a later CH12 handover confirmation.
# Legacy field name: recovery readiness/CH12 epoch latched, NOT a frozen attitude.
# Height reference stays fixed; XY feedback and bounded RC trim remain active.
# 恢复就绪和 CH12 交接确认窗口的锁存状态，以及锁存时间。
bool recovery_attitude_locked
time recovery_lock_time

# Selected fused height feedback and independent pressure comparison.
# 融合高度反馈、保持参考、垂直速度与独立气压下降量。
bool height_feedback_valid
bool height_reference_ready
float32 fused_height_m
float32 hold_fused_height_m
float32 fused_vertical_speed_mps
float32 baro_descended_height_m

# Current-entry descent reference, DETACH-only boundary and PI diagnostics.
# 本次脱离的目标下降量、下降边界和垂直 PI 推力诊断。
float32 detach_target_drop_m
float32 detach_max_drop_m
float32 detach_target_height_m
float32 vertical_integral_thrust
float32 vertical_support_thrust
float32 vertical_proportional_thrust
