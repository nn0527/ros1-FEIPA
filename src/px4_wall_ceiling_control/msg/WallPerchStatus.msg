# 贴墙决策节点发布的任务状态和控制诊断，供飞行模式管理器、融合管理节点和控制台等读取。
# 默认话题：/wall_perch/status。
std_msgs/Header header

# 贴墙状态机阶段，涵盖探墙、悬停、慢速接近、翻转、接触、保持、脱离、恢复、退出和中止。
uint8 STATE_IDLE=0
uint8 STATE_FRONT_WALL_DETECT=1
uint8 STATE_STABILIZE_HOVER=2
uint8 STATE_SLOW_APPROACH=3
uint8 STATE_FLIP_TO_WALL=4
uint8 STATE_WALL_CAPTURE=5
uint8 STATE_WALL_HOLD=6
uint8 STATE_WALL_PIN=7
uint8 STATE_DETACH_ROTATE=8
uint8 STATE_RECOVER=9
uint8 STATE_EXIT=10
uint8 STATE_ABORT=11

# 当前阶段、控制启用状态、控制权请求和控制候选有效性。
uint8 state
string state_name
bool enabled
bool acquire_request
bool keep_ownership
bool candidate_valid
# 前向和顶部测距、传感器健康、里程计及飞行状态的时效和预检条件。
bool front_range_fresh
bool top_range_fresh
bool sensor_health_fresh
bool top_preflight_ready
bool odom_fresh
bool flight_state_fresh
# 走到下一阶段所需的探墙、翻转、顶向接触和净空条件。
bool front_ready
bool flip_ready
bool top_contact_ready
bool top_clear_ready
# 故障、中性设定值请求及姿态目标有效性。
bool fault_detected
bool neutral_setpoint_requested
bool attitude_setpoint_valid
# 前向和顶部测距的原始值与滤波值，单位 m。
float32 front_distance_raw_m
float32 front_distance_filtered_m
float32 top_distance_raw_m
float32 top_distance_filtered_m
# 动作进度和当前姿态目标。
float32 progress
geometry_msgs/Quaternion attitude_setpoint
# MAVROS AttitudeTarget convention: positive normalized collective thrust.
# 归一化总推力目标，以及故障次数和当前原因。
float32 thrust_normalized
uint32 fault_count
string reason
# Entry height uses the frozen ground reference from before arming (ENU up).
# 相对起飞参考的高度、最低进入高度和进入条件。
bool altitude_reference_valid
float32 height_above_takeoff_m
float32 min_entry_height_m
bool entry_height_ready
# Per-maneuver milestones survive abort/release; reset on the next wall acquire.
# 本轮动作已达到的阶段，以及脱离、恢复的完成情况与阻塞原因。
bool hold_achieved
string reached_state_name
bool detach_ready
bool detach_completed
bool recovery_completed
bool detach_pending
string detach_block_reason

# Automatic pre-flip approach mode and live sensor pause state.
# 自动接近是否启用，以及接近是否暂停。
bool auto_approach_enabled
bool approach_paused

# Optional optical-flow-aided horizontal speed loop, using PX4 fused ENU velocity.
# 水平速度回路就绪、运行和稳定状态，及估计速度、目标、加速度和光流质量。
bool horizontal_velocity_enabled
bool horizontal_velocity_ready
bool horizontal_velocity_active
bool horizontal_velocity_stable
string horizontal_velocity_reason
float32 horizontal_velocity_x_enu_mps
float32 horizontal_velocity_y_enu_mps
float32 horizontal_target_x_enu_mps
float32 horizontal_target_y_enu_mps
float32 horizontal_accel_x_enu_mps2
float32 horizontal_accel_y_enu_mps2
uint8 optical_flow_quality

# Vertical recovery/approach loop diagnostics; local ENU height, not AGL.
# 垂直控制状态、局部 ENU 高度参考、垂直速度目标和推力修正。
bool vertical_control_active
bool vertical_reference_valid
float32 vertical_reference_m
string vertical_reference_source
float32 vertical_target_enu_mps
float32 vertical_thrust_correction

# Stable POSCTL feedforward and horizontal feedback through the handshake.
# 在 POSCTL 捕获的平衡姿态，以及切换前预发送的姿态目标。
bool horizontal_equilibrium_enabled
bool horizontal_equilibrium_valid
bool horizontal_equilibrium_frozen
string horizontal_equilibrium_reason
geometry_msgs/Quaternion horizontal_equilibrium_attitude
bool horizontal_prestream_valid
geometry_msgs/Quaternion horizontal_prestream_attitude

# Approach-only PI diagnostics in the frozen takeover heading / ENU frame.
# 接近阶段的前向目标和实测速度、水平 PI 积分以及饱和状态。
float32 horizontal_forward_target_mps
float32 horizontal_forward_measured_mps
float32 horizontal_integral_x_enu_mps2
float32 horizontal_integral_y_enu_mps2
bool horizontal_integral_active
string horizontal_integral_reason
bool horizontal_control_saturated

# Actual POSCTL thrust captured once on entry to OFFBOARD; approach only.
# 接管进入 OFFBOARD 时捕获的推力及接近阶段的垂直基准推力。
float32 approach_takeover_thrust
float32 approach_base_vertical_thrust

# Bumpless early flip support; collective targets, not measured motor force.
# 翻转初段垂直支撑状态、权重和各项推力目标。
bool flip_vertical_support_enabled
float32 flip_vertical_support_weight
float32 flip_entry_thrust
float32 flip_base_vertical_thrust
float32 flip_support_thrust
float32 flip_pressure_thrust

# Normal and fault recovery outcomes are distinct.
# 故障恢复是否完成。
bool fault_recovery_completed
# Continuous support referenced to the accepted departure height.
# 脱离和恢复期间的推力支撑、限幅、积分及高度误差。
bool recovery_support_valid
float32 recovery_thrust_limit
bool detach_vertical_active
string detach_vertical_reason
string detach_vertical_base_source
float32 detach_vertical_base_thrust
float32 detach_vertical_integral
bool detach_vertical_integral_active
bool detach_vertical_saturated
bool detach_vertical_slew_limited
float32 detach_vertical_requested_thrust
float32 detach_vertical_support_weight
float32 detach_height_error_m
# Clearance is evaluated with the front sensor after actual return to level.
# 回正后的离面净空检查和恢复阶段水平积分。
bool departure_clearance_ready
float32 departure_clearance_distance_m
string departure_clearance_reason
float32 recovery_horizontal_integral_x
float32 recovery_horizontal_integral_y
bool recovery_horizontal_integral_active

# Independent departure task phases. Existing STATE_* numbers stay unchanged.
# 独立的脱离任务阶段：转入测距姿态、测距定高、交接就绪、故障和完成。
uint8 DETACH_TASK_NONE=0
uint8 DETACH_TASK_ROTATING_TO_RANGE_ENTRY=1
uint8 DETACH_TASK_RANGE_HEIGHT_CONTROL=2
uint8 DETACH_TASK_HANDOVER_READY=3
uint8 DETACH_TASK_FAULT=4
uint8 DETACH_TASK_COMPLETED=5
# 本轮脱离任务的阶段、是否启用测距定高、轮次和动作时间。
uint8 detach_task_phase
string detach_task_phase_name
bool detach_range_height_enabled
uint32 detach_range_episode
string detach_range_maneuver_id
time detach_request_time
time detach_rotation_start_time
# 脱离测距参考是否已锁定，以及目标、原始和投影高度数据。
bool detach_range_target_locked
string detach_range_source
float32 detach_range_target_m
float32 detach_range_height_m
float32 detach_range_raw_m
float32 detach_range_projected_m
# 常规和快速测距速度估计，以及反馈有效性、时效和失效原因。
float32 detach_range_velocity_mps
bool detach_range_velocity_valid
bool detach_range_valid
float32 detach_range_height_invalid_since_s
float32 detach_range_velocity_age_s
float32 detach_range_velocity_invalid_since_s
string detach_range_velocity_reason
float32 detach_range_fast_velocity_mps
bool detach_range_fast_velocity_valid
float32 detach_range_fast_velocity_age_s
string detach_range_fast_velocity_reason
# 脱离测距采样对应的倾角、姿态匹配误差和等待时间。
float32 detach_range_current_tilt_deg
float32 detach_range_sample_tilt_deg
float32 detach_range_pose_match_dt_s
float32 detach_range_pose_before_dt_s
float32 detach_range_pose_after_dt_s
float32 detach_range_pose_span_s
float32 detach_range_pose_wait_s
float32 detach_range_entry_tilt_deg
# 当前测距和首次锁定样本的来源时间、接收时间及锁定证据。
time detach_range_source_time
time detach_range_received_time
time detach_range_lock_source_time
time detach_range_lock_received_time
float32 detach_range_lock_raw_m
float32 detach_range_lock_height_m
float32 detach_range_lock_tilt_deg
# 速度采样数量、稳定时长、交接就绪条件，以及配置和拒绝原因。
uint32 detach_range_velocity_samples
float32 detach_range_age_s
float32 detach_range_stable_elapsed_s
uint32 detach_range_stable_samples
bool detach_range_handover_ready
string detach_range_block_reason
string detach_range_config_json
string detach_range_rejections_json
# 请求和确认切回 POSCTL 的时间。
time detach_posctl_request_time
time detach_posctl_confirmed_time
# Recovery target revision; original first-range evidence above is immutable.
# 恢复目标的修订号、来源和动作启动时间。
uint32 detach_range_target_revision
string detach_range_target_source
time detach_range_action_started_time

# Captured-attitude demo recovery profile (10 degree output envelope).
# 捕获姿态的演示恢复状态、入场姿态、恢复稳定和降落请求。
bool recover_attitude_locked
geometry_msgs/Quaternion recover_entry_attitude
float32 detach_final_pitch_deg
bool recover_stable
bool abort_land_requested

# Independent incline profile; legacy fields retain meaning.
# 斜面模式的启用、就绪、阶段、故障原因和推力上限。
bool incline_active
bool incline_ready
string incline_phase
string incline_fault_reason
float32 incline_thrust_limit
