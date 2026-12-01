# 飞行控制候选，由吸顶和贴墙决策节点发给输出仲裁节点（mux）。
# 默认话题：/ceiling_attachment/control_candidate、/wall_perch/control_candidate。
# header.stamp 是候选生成时间，供接收方检查时效。
std_msgs/Header header

# 候选来源：无、吸顶、贴墙。
uint8 SOURCE_NONE=0
uint8 SOURCE_CEILING=1
uint8 SOURCE_WALL=2

# 控制类型：无输出、目标竖直速度、目标姿态加总推力。
uint8 KIND_NONE=0
uint8 KIND_VERTICAL_VELOCITY=1
uint8 KIND_ATTITUDE_THRUST=2

# 本帧的控制来源和类型。acquire_request 申请控制权，keep_ownership 请求续持。
# valid 表示本帧包含有效的控制候选，最终输出由 mux 仲裁。
uint8 source
uint8 kind
bool acquire_request
bool keep_ownership
bool valid

# ROS-side ENU world convention.
# ROS ENU 世界坐标系中的竖直速度，向上为正，单位 m/s。
float32 velocity_z_enu_mps
# ROS-side ENU/FLU attitude convention; MAVROS performs PX4 conversion.
# 目标姿态四元数，采用 ROS ENU/FLU 约定，由 MAVROS 转换到 PX4 约定。
geometry_msgs/Quaternion attitude_setpoint
# Positive normalized collective thrust expected by mavros_msgs/AttitudeTarget.
# MAVROS 期望的正向归一化总推力。
float32 thrust_normalized
# 记录生成此候选或当前无法输出的原因。
string reason

# Control metadata travels atomically with attitude/thrust. Header.stamp
# is the generation time in the ROS clock. The mux retains it in diagnostics
# while the MAVROS output header carries the actual transport publication time.
# Motion-enabled ceiling candidates also set phase, maneuver ID and sequence.
# 控制阶段、动作标识、序号以及水平速度控制和接近暂停状态，与本帧控制值同步。
bool phase_valid
uint8 control_phase
string maneuver_id
uint64 control_sequence
bool horizontal_velocity_enabled
bool horizontal_velocity_active
bool approach_paused

# Departure support remains continuous through recovery/handover. Limit is
# bounded by the mux global cap; it is not a request to bypass hard limits.
# 离面恢复阶段是否提供推力支撑，以及该阶段的推力上限。
bool recovery_support_valid
float32 recovery_thrust_limit

# Atomic with this candidate's phase, attitude and collective. A range outage
# may retain bounded support; range_feedback_valid then remains false.
# 脱离任务阶段、测距控制轮次，以及测距高度控制和反馈有效性。
uint8 detach_task_phase
uint32 detach_range_episode
bool range_height_control
bool range_feedback_valid

# Range departure before first lock: attitude/feedforward support, no Z/vz loop.
# 首次锁定测距前仅提供姿态和前馈支撑。
bool departure_support_only

# Captured-attitude demo recovery profile (10 degree output envelope).
# 是否启用以捕获姿态为参考的演示恢复配置。
bool recover_attitude_locked

# Ceiling final-envelope reference, atomic with this candidate's phase/attitude.
# 吸顶输出限幅使用的参考航向，单位 rad。
float32 ceiling_yaw_reference_rad

# Ceiling ABORT subtype, atomic with phase and control output.
# 吸顶中止时是否请求降落。
bool ceiling_abort_land_requested

# Atomic ceiling phase/feedback gate; leaves wall assistance unchanged.
# 当前吸顶阶段和反馈条件是否阻止遥控姿态修正。
bool ceiling_rc_assist_blocked

# Atomic near-ceiling contact envelope (5 deg cone + contact RC trim limit) before clearance.
# 当前是否使用近顶接触阶段的姿态和遥控修正限制。
bool ceiling_contact_envelope

# Independent incline profile; legacy fields retain meaning.
# 当前候选是否采用斜面控制配置。
bool incline_active
