# 数据模型与字段字典

## 1. 数据关系与 ER 图适用性

本项目通过 ROS 话题交换实时数据，通过 JSON 保存配置，通过 CSV、JSON 和 ROS bag 保存飞行记录。网页会话由服务进程在内存中管理。关系数据库 ER 图不适用，以下是实际数据关系。

```mermaid
flowchart LR
    CONFIG["网页启动配置 settings.json"] --> START["后台启动 ROS 节点"]
    RC["网页、终端或遥控器"] --> CMD["操作指令"]
    SENSOR["顶部和前向雷达、飞控反馈"] --> DECIDE["任务决策"]
    CMD --> DECIDE
    DECIDE --> CAND["控制候选"]
    CAND --> MUX["输出仲裁"]
    MUX --> PX4["PX4 飞控"]
    SENSOR --> LOG["本轮记录目录"]
    DECIDE --> LOG
    MUX --> LOG
    LOG --> BAG["flight_*.bag 原始消息"]
    LOG --> CSV["signals.csv 摘要"]
    LOG --> META["session.json 会话元数据"]
```

日志由同一个会话目录归档，可用 ROS 时间和消息时间戳对照。话题发布方和使用方见[架构说明](01architecture.md)。

## 2. 网页启动配置

配置文件通常位于网页服务宿主机的 `~/.config/ceiling_wall_console/settings.json`。省略的字段使用默认值，未知字段会被拒绝。三个串口必须互不相同，设备路径可用 `/dev/ttyUSB*`、`/dev/ttyACM*`、`/dev/ttyAMA*` 或 `/dev/serial/by-id/`、`/dev/serial/by-path/` 下的稳定设备路径。[配置校验实现](../src/px4_wall_ceiling_control/wall_console.py)

| 字段 | 类型 | 默认值 | 含义 |
| --- | --- | --- | --- |
| `fcu_port` | 字符串 | `/dev/serial/by-path/wall-fcu` | PX4 通信串口 |
| `ceiling_port` | 字符串 | `/dev/serial/by-path/wall-top` | 顶部测距串口 |
| `front_port` | 字符串 | `/dev/serial/by-path/wall-front` | 前向测距串口 |
| `baud` | 整数 | `230400` | 飞控波特率，可选 57600、115200、230400、460800、921600 |
| `hover_thrust` | 数值 | `0.49` | 标定后的归一化悬停推力，允许范围为 `(0, 0.85]` |
| `test_profile` | 字符串 | `flight` | `flight` 为普通实飞配置，`restrained_bench` 为有约束台架配置 |

节点参数按[配置目录](../config/)中的 YAML 分组，入口可通过启动参数覆盖。传感器参数见[传感器说明](06sensors.md)，动作参数见[吸顶](02ceiling.md)、[侧吸](03wall.md)和[斜面](04incline.md)。复盘时优先用本轮记录的 `ros_parameters.json` 核对实际加载值。

## 3. 飞行日志字段

记录目录的默认位置为 `~/wall_test_records`。每次启动生成一个会话目录，名称由 UTC 时间和短随机后缀组成。以下字段以[记录脚本](../scripts/05flight_logs/attachment_flight_logger.py)为准。

### signals.csv

每行是约 10 Hz 的最新反馈快照。缺失值和非有限浮点数写为空列。布尔值表示记录当时的判断，空列表示无可用值。按表头读取，原始样本与完整时间顺序应查同轮 ROS bag。

| 列或前缀 | 类型与单位 | 来源和含义 |
| --- | --- | --- |
| `utc`、`ros_time_s` | UTC 时间字符串、ROS 秒 | 当前摘要记录时刻，两套时钟分别保存 |
| `*_age_s`、`*_header_s` | 秒 | 自记录器收到消息以来的时间、消息自己的头时间。无消息头时后者为空 |
| `wall_*`、`ceiling_*`、`wall_sensor_fusion_*` | 由对应消息字段决定 | 侧吸状态、吸顶状态、融合参数状态。复制的 ROS 时间字段转换为秒，四元数按列拆分 |
| `position_{x,y,z}_m`、`measured_q_{x,y,z,w}` | 米、四元数分量 | PX4 里程计位置和实测姿态 |
| `angular_{x,y,z}_rad_s`、`vertical_speed_world_mps` | 弧度/秒、米/秒 | 里程计角速度和世界坐标竖直速度，竖直向上为正 |
| `odom_frame`、`odom_child_frame` | 字符串 | 里程计父和子坐标系名称 |
| `candidate_*`、`sent_*`、`fcu_target_*` | 数值、布尔值或位掩码 | 依次为侧吸姿态候选、实际发送的 MAVROS 目标、飞控回报的目标。可对照归一化推力、四元数和姿态夹角 |
| `wall_candidate_*`、`ceiling_candidate_*` | 由候选消息字段决定 | 两路候选的来源、类型、原始有效标志、竖直速度、姿态和推力。候选有效、姿态有效、数据新鲜分别记录 |
| `*_error_deg` | 度 | 有效且新鲜的姿态目标与实测姿态之间的最小旋转夹角。目标年龄超过 0.25 s、里程计年龄超过 0.5 s 或姿态无效时为空 |
| `output_owner`、`output_mode` | 整数 | 控制权为 0 无、1 吸顶、2 侧吸或斜面。输出模式 0 表示无输出，2 表示姿态与推力。核实某条目标是否发出时结合 `sent_*` 和原始话题 |
| `output_health_json`、`departure_trace_json` | JSON 文本 | 记录输出健康诊断及侧吸离墙过程，保留原始消息载荷 |
| `pressure_reported`、`pressure_pa` | 原始数值、帕 | 气压消息原值及记录器换算后的值 |
| `px4_connected`、`px4_armed`、`px4_mode` | 布尔、布尔、字符串 | MAVROS 上报的飞控连接、解锁和实际模式 |
| `estimator_*` | 布尔标志或数值 | MAVROS 估计器状态，包括姿态、位置、速度的有效标志及相应比值 |

### session.json 和其他文件

| 字段 | 类型 | 含义 |
| --- | --- | --- |
| `schema_version`、`status` | 整数、字符串 | 当前结构版本 1。状态为 `starting`、`recording`、`stopped`、`incomplete` 或 `failed` |
| `started_utc`、`last_capture_check_utc`、`stopped_utc` | UTC 时间字符串 | 记录开始、最近检查和停止时刻，后两项在对应阶段出现 |
| `run_id`、`ros_distro`、`roslaunch_log_directory` | 字符串或空值 | ROS 运行标识、发行版、启动日志目录 |
| `topics`、`recorder_command` | 字符串数组 | 录制的话题清单和实际录制命令 |
| `odom_twist_in_child_frame` | 布尔值 | 里程计速度是否用子坐标系表达，供记录器计算世界竖直速度 |
| `received_messages` | 话题到整数的映射 | 记录器摘要订阅收到的消息数 |
| `recorder_exit_code` | 整数 | 录制子进程的退出码，获得退出结果时写入 |
| `files`、`unclosed_bags` | 文件条目数组、字符串数组 | 收尾时的录制文件名和字节数，以及仍未关闭的文件 |
| `alias_directory`、`package_snapshot_path`、`note` | 字符串 | 会话别名、源码快照使用的源码目录及记录备注 |
| `error`、`alias_error`、`parameter_snapshot_error`、`code_snapshot_error`、`close_error`、`summary_close_error`、`last_log_copy_errors` | 字符串或字符串数组 | 对应阶段的错误和复制日志时的错误清单，按实际阶段写入 |

`ros_parameters.json` 是本轮 ROS 参数树的快照。 `source_sha256.json` 将包内相对路径映射到源码快照文件的 SHA-256。 `events.log` 保留状态变化，`flight_*.bag` 保留原始话题。

## 4. ROS 自定义消息字段

以下清单从包内的 `.msg` 声明整理。ROS 类型按源码保留。字段名中的 `_m`、`_mps`、`_s`、`_deg`、`_rad` 分别表示米、米/秒、秒、度和弧度。填写有效数据前需结合各消息的有效标志。状态、控制来源、输出模式分别使用各自的枚举。

### 操作指令

`/operator/command`。[消息定义](../msg/OperatorCommand.msg)

| 字段或常量 | ROS 类型 | 用途或取值 |
| --- | --- | --- |
| `header` | `std_msgs/Header` | ROS 消息头，包含时间戳及适用时的坐标系标识。 |
| `MODE_MANUAL` | `uint8` | 固定值 `0`。操作模式枚举：手动、待命、吸顶、贴墙、中止、斜面。 |
| `MODE_STANDBY` | `uint8` | 固定值 `1`。操作模式枚举：手动、待命、吸顶、贴墙、中止、斜面。 |
| `MODE_CEILING` | `uint8` | 固定值 `2`。操作模式枚举：手动、待命、吸顶、贴墙、中止、斜面。 |
| `MODE_WALL` | `uint8` | 固定值 `3`。操作模式枚举：手动、待命、吸顶、贴墙、中止、斜面。 |
| `MODE_ABORT` | `uint8` | 固定值 `4`。操作模式枚举：手动、待命、吸顶、贴墙、中止、斜面。 |
| `MODE_INCLINE` | `uint8` | 固定值 `5`。操作模式枚举：手动、待命、吸顶、贴墙、中止、斜面。 |
| `mode` | `uint8` | 请求的操作模式。 |
| `enable_control` | `bool` | 操作者是否请求启用控制。 |
| `source` | `string` | 请求来源。 |
| `reason` | `string` | 产生此操作请求的原因。 |
| `pilot_handover_request_time` | `time` | 吸顶恢复后驾驶员通过 CH12 确认接管的请求时间。 |

### 测距健康状态

`/sensor/health`。[消息定义](../msg/SensorHealth.msg)

| 字段或常量 | ROS 类型 | 用途或取值 |
| --- | --- | --- |
| `header` | `std_msgs/Header` | ROS 消息头，包含时间戳及适用时的坐标系标识。 |
| `ceiling_valid` | `bool` | 顶部和前向测距当前是否有效。 |
| `front_valid` | `bool` | 顶部和前向测距当前是否有效。 |
| `ceiling_age_s` | `float32` | 两路最近有效样本距今的时间，单位 s。收到首个有效样本前为无穷大。 |
| `front_age_s` | `float32` | 两路最近有效样本距今的时间，单位 s。收到首个有效样本前为无穷大。 |
| `ceiling_sequence` | `uint32` | 有效样本序号和无效样本计数，用来区分新采样与重复发布的状态。 |
| `front_sequence` | `uint32` | 有效样本序号和无效样本计数，用来区分新采样与重复发布的状态。 |
| `ceiling_invalid_count` | `uint32` | 有效样本序号和无效样本计数，用来区分新采样与重复发布的状态。 |
| `front_invalid_count` | `uint32` | 有效样本序号和无效样本计数，用来区分新采样与重复发布的状态。 |
| `ceiling_error_code` | `int32` | 两路错误码和错误说明：0 为正常，正值为 L1 设备错误，负值为本地输入错误。 |
| `front_error_code` | `int32` | 两路错误码和错误说明：0 为正常，正值为 L1 设备错误，负值为本地输入错误。 |
| `ceiling_error_type` | `string` | 两路错误码和错误说明：0 为正常，正值为 L1 设备错误，负值为本地输入错误。 |
| `front_error_type` | `string` | 两路错误码和错误说明：0 为正常，正值为 L1 设备错误，负值为本地输入错误。 |
| `ceiling_error_reason` | `string` | 两路错误码和错误说明：0 为正常，正值为 L1 设备错误，负值为本地输入错误。 |
| `front_error_reason` | `string` | 两路错误码和错误说明：0 为正常，正值为 L1 设备错误，负值为本地输入错误。 |

### 动作控制候选

`/ceiling_attachment/control_candidate`、`/wall_perch/control_candidate`。[消息定义](../msg/AttachmentControlCandidate.msg)

| 字段或常量 | ROS 类型 | 用途或取值 |
| --- | --- | --- |
| `header` | `std_msgs/Header` | ROS 消息头，包含时间戳及适用时的坐标系标识。 |
| `SOURCE_NONE` | `uint8` | 固定值 `0`。候选来源：无、吸顶、贴墙。 |
| `SOURCE_CEILING` | `uint8` | 固定值 `1`。候选来源：无、吸顶、贴墙。 |
| `SOURCE_WALL` | `uint8` | 固定值 `2`。候选来源：无、吸顶、贴墙。 |
| `KIND_NONE` | `uint8` | 固定值 `0`。控制类型：无输出、目标竖直速度、目标姿态加总推力。 |
| `KIND_VERTICAL_VELOCITY` | `uint8` | 固定值 `1`。控制类型：无输出、目标竖直速度、目标姿态加总推力。 |
| `KIND_ATTITUDE_THRUST` | `uint8` | 固定值 `2`。控制类型：无输出、目标竖直速度、目标姿态加总推力。 |
| `source` | `uint8` | 本帧的控制来源和类型。acquire_request 申请控制权，keep_ownership 请求续持。 valid 表示本帧包含有效的控制候选，最终输出由 mux 仲裁。 |
| `kind` | `uint8` | 本帧的控制来源和类型。acquire_request 申请控制权，keep_ownership 请求续持。 valid 表示本帧包含有效的控制候选，最终输出由 mux 仲裁。 |
| `acquire_request` | `bool` | 本帧的控制来源和类型。acquire_request 申请控制权，keep_ownership 请求续持。 valid 表示本帧包含有效的控制候选，最终输出由 mux 仲裁。 |
| `keep_ownership` | `bool` | 本帧的控制来源和类型。acquire_request 申请控制权，keep_ownership 请求续持。 valid 表示本帧包含有效的控制候选，最终输出由 mux 仲裁。 |
| `valid` | `bool` | 本帧的控制来源和类型。acquire_request 申请控制权，keep_ownership 请求续持。 valid 表示本帧包含有效的控制候选，最终输出由 mux 仲裁。 |
| `velocity_z_enu_mps` | `float32` | ROS ENU 世界坐标系中的竖直速度，向上为正，单位 m/s。 |
| `attitude_setpoint` | `geometry_msgs/Quaternion` | 目标姿态四元数，采用 ROS ENU/FLU 约定，由 MAVROS 转换到 PX4 约定。 |
| `thrust_normalized` | `float32` | MAVROS 期望的正向归一化总推力。 |
| `reason` | `string` | 记录生成此候选或当前无法输出的原因。 |
| `phase_valid` | `bool` | 控制阶段、动作标识、序号以及水平速度控制和接近暂停状态，与本帧控制值同步。 |
| `control_phase` | `uint8` | 控制阶段、动作标识、序号以及水平速度控制和接近暂停状态，与本帧控制值同步。 |
| `maneuver_id` | `string` | 控制阶段、动作标识、序号以及水平速度控制和接近暂停状态，与本帧控制值同步。 |
| `control_sequence` | `uint64` | 控制阶段、动作标识、序号以及水平速度控制和接近暂停状态，与本帧控制值同步。 |
| `horizontal_velocity_enabled` | `bool` | 控制阶段、动作标识、序号以及水平速度控制和接近暂停状态，与本帧控制值同步。 |
| `horizontal_velocity_active` | `bool` | 控制阶段、动作标识、序号以及水平速度控制和接近暂停状态，与本帧控制值同步。 |
| `approach_paused` | `bool` | 控制阶段、动作标识、序号以及水平速度控制和接近暂停状态，与本帧控制值同步。 |
| `recovery_support_valid` | `bool` | 离面恢复阶段是否提供推力支撑，以及该阶段的推力上限。 |
| `recovery_thrust_limit` | `float32` | 离面恢复阶段是否提供推力支撑，以及该阶段的推力上限。 |
| `detach_task_phase` | `uint8` | 脱离任务阶段、测距控制轮次，以及测距高度控制和反馈有效性。 |
| `detach_range_episode` | `uint32` | 脱离任务阶段、测距控制轮次，以及测距高度控制和反馈有效性。 |
| `range_height_control` | `bool` | 脱离任务阶段、测距控制轮次，以及测距高度控制和反馈有效性。 |
| `range_feedback_valid` | `bool` | 脱离任务阶段、测距控制轮次，以及测距高度控制和反馈有效性。 |
| `departure_support_only` | `bool` | 首次锁定测距前仅提供姿态和前馈支撑。 |
| `recover_attitude_locked` | `bool` | 是否启用以捕获姿态为参考的演示恢复配置。 |
| `ceiling_yaw_reference_rad` | `float32` | 吸顶输出限幅使用的参考航向，单位 rad。 |
| `ceiling_abort_land_requested` | `bool` | 吸顶中止时是否请求降落。 |
| `ceiling_rc_assist_blocked` | `bool` | 当前吸顶阶段和反馈条件是否阻止遥控姿态修正。 |
| `ceiling_contact_envelope` | `bool` | 当前是否使用近顶接触阶段的姿态和遥控修正限制。 |
| `incline_active` | `bool` | 当前候选是否采用斜面控制配置。 |

### 吸顶任务状态

`/ceiling_attachment/status`。[消息定义](../msg/CeilingAttachmentStatus.msg)

| 字段或常量 | ROS 类型 | 用途或取值 |
| --- | --- | --- |
| `header` | `std_msgs/Header` | ROS 消息头，包含时间戳及适用时的坐标系标识。 |
| `STATE_NORMAL_FLIGHT` | `uint8` | 固定值 `0`。吸顶状态机阶段：正常飞行、吸顶待命、接近、接触控制、保持、脱离、恢复、中止。 |
| `STATE_CEILING_ARMED` | `uint8` | 固定值 `1`。吸顶状态机阶段：正常飞行、吸顶待命、接近、接触控制、保持、脱离、恢复、中止。 |
| `STATE_APPROACH` | `uint8` | 固定值 `2`。吸顶状态机阶段：正常飞行、吸顶待命、接近、接触控制、保持、脱离、恢复、中止。 |
| `STATE_ATTACH_CONTROL` | `uint8` | 固定值 `3`。吸顶状态机阶段：正常飞行、吸顶待命、接近、接触控制、保持、脱离、恢复、中止。 |
| `STATE_SURFACE_HOLD` | `uint8` | 固定值 `4`。吸顶状态机阶段：正常飞行、吸顶待命、接近、接触控制、保持、脱离、恢复、中止。 |
| `STATE_DETACH` | `uint8` | 固定值 `5`。吸顶状态机阶段：正常飞行、吸顶待命、接近、接触控制、保持、脱离、恢复、中止。 |
| `STATE_RECOVERY_HOVER` | `uint8` | 固定值 `6`。吸顶状态机阶段：正常飞行、吸顶待命、接近、接触控制、保持、脱离、恢复、中止。 |
| `STATE_ABORT` | `uint8` | 固定值 `7`。吸顶状态机阶段：正常飞行、吸顶待命、接近、接触控制、保持、脱离、恢复、中止。 |
| `state` | `uint8` | 当前阶段编号及名称，以及吸顶控制是否启用。 |
| `state_name` | `string` | 当前阶段编号及名称，以及吸顶控制是否启用。 |
| `enabled` | `bool` | 当前阶段编号及名称，以及吸顶控制是否启用。 |
| `acquire_request` | `bool` | 控制权申请、续持和候选有效性。 |
| `keep_ownership` | `bool` | 控制权申请、续持和候选有效性。 |
| `candidate_valid` | `bool` | 控制权申请、续持和候选有效性。 |
| `range_fresh` | `bool` | 测距、里程计和飞行状态是否仍在时效范围内。 |
| `odom_fresh` | `bool` | 测距、里程计和飞行状态是否仍在时效范围内。 |
| `flight_state_fresh` | `bool` | 测距、里程计和飞行状态是否仍在时效范围内。 |
| `attach_confirmed` | `bool` | 接触确认、距离稳定性和故障标志。 |
| `distance_stable` | `bool` | 接触确认、距离稳定性和故障标志。 |
| `fault_detected` | `bool` | 接触确认、距离稳定性和故障标志。 |
| `detach_failed` | `bool` | 接触确认、距离稳定性和故障标志。 |
| `approach_timed_out` | `bool` | 接近阶段是否触发时间预算超限。 |
| `integral_reset_request` | `bool` | 积分复位和轮子停止请求。 |
| `wheel_stop_request` | `bool` | 积分复位和轮子停止请求。 |
| `mechanism_release_requested` | `bool` | 旧机构接口的兼容字段，当前流程保留默认值 false。 |
| `mechanism_release_confirmed` | `bool` | 旧机构接口的兼容字段，当前流程保留默认值 false。 |
| `ceiling_distance_raw_m` | `float32` | 原始、滤波和目标测距，以及实际和目标压缩量，单位 m。 |
| `ceiling_distance_filtered_m` | `float32` | 原始、滤波和目标测距，以及实际和目标压缩量，单位 m。 |
| `target_distance_m` | `float32` | 原始、滤波和目标测距，以及实际和目标压缩量，单位 m。 |
| `compression_m` | `float32` | 原始、滤波和目标测距，以及实际和目标压缩量，单位 m。 |
| `target_compression_m` | `float32` | 原始、滤波和目标测距，以及实际和目标压缩量，单位 m。 |
| `approach_velocity_z_enu_mps` | `float32` | 接近阶段的世界坐标竖直速度目标，向上为正，单位米/秒。未设置时为 NaN。 |
| `thrust_body_z_normalized` | `float32` | 沿飞控机体 Z 轴表示的归一化推力，向上支撑写为负值。转换为 MAVROS 姿态候选时取反。未设置时为 NaN。 |
| `attitude_setpoint_valid` | `bool` | 姿态目标及其有效性，以及累计故障次数和当前原因。 |
| `attitude_setpoint` | `geometry_msgs/Quaternion` | 姿态目标及其有效性，以及累计故障次数和当前原因。 |
| `fault_count` | `uint32` | 姿态目标及其有效性，以及累计故障次数和当前原因。 |
| `reason` | `string` | 姿态目标及其有效性，以及累计故障次数和当前原因。 |
| `activation_ready` | `bool` | 控制台启动条件，以及脱离后的下降高度和就绪状态。 |
| `detach_start_height_m` | `float32` | 控制台启动条件，以及脱离后的下降高度和就绪状态。 |
| `descended_height_m` | `float32` | 控制台启动条件，以及脱离后的下降高度和就绪状态。 |
| `detach_height_ready` | `bool` | 控制台启动条件，以及脱离后的下降高度和就绪状态。 |
| `height_source` | `string` | 高度来源、气压计时效以及保持阶段冻结的气压参考。 |
| `baro_fresh` | `bool` | 高度来源、气压计时效以及保持阶段冻结的气压参考。 |
| `baro_reference_ready` | `bool` | 高度来源、气压计时效以及保持阶段冻结的气压参考。 |
| `baro_pressure_pa` | `float32` | 高度来源、气压计时效以及保持阶段冻结的气压参考。 |
| `hold_pressure_pa` | `float32` | 高度来源、气压计时效以及保持阶段冻结的气压参考。 |
| `motion_control_enabled` | `bool` | 吸顶运动控制就绪、暂停、恢复，以及漂移、倾角和参考量。 |
| `motion_ready` | `bool` | 吸顶运动控制就绪、暂停、恢复，以及漂移、倾角和参考量。 |
| `baseline_ready` | `bool` | 吸顶运动控制就绪、暂停、恢复，以及漂移、倾角和参考量。 |
| `motion_paused` | `bool` | 吸顶运动控制就绪、暂停、恢复，以及漂移、倾角和参考量。 |
| `recovery_ready` | `bool` | 吸顶运动控制就绪、暂停、恢复，以及漂移、倾角和参考量。 |
| `horizontal_drift_m` | `float32` | 吸顶运动控制就绪、暂停、恢复，以及漂移、倾角和参考量。 |
| `horizontal_speed_mps` | `float32` | 吸顶运动控制就绪、暂停、恢复，以及漂移、倾角和参考量。 |
| `actual_tilt_deg` | `float32` | 吸顶运动控制就绪、暂停、恢复，以及漂移、倾角和参考量。 |
| `actual_body_rate_deg_s` | `float32` | 吸顶运动控制就绪、暂停、恢复，以及漂移、倾角和参考量。 |
| `yaw_reference_rad` | `float32` | 吸顶运动控制就绪、暂停、恢复，以及漂移、倾角和参考量。 |
| `recovery_target_height_m` | `float32` | 吸顶运动控制就绪、暂停、恢复，以及漂移、倾角和参考量。 |
| `target_vertical_speed_mps` | `float32` | 吸顶运动控制就绪、暂停、恢复，以及漂移、倾角和参考量。 |
| `motion_reason` | `string` | 吸顶运动控制就绪、暂停、恢复，以及漂移、倾角和参考量。 |
| `abort_land_requested` | `bool` | 接触保持计时和超时后的降落请求，附带动作标识。 |
| `hold_timed_out` | `bool` | 接触保持计时和超时后的降落请求，附带动作标识。 |
| `abort_maneuver_id` | `string` | 接触保持计时和超时后的降落请求，附带动作标识。 |
| `hold_elapsed_s` | `float32` | 接触保持计时和超时后的降落请求，附带动作标识。 |
| `hold_timeout_s` | `float32` | 接触保持计时和超时后的降落请求，附带动作标识。 |
| `rc_manual_coordination_enabled` | `bool` | 遥控修正和自动水平控制的协调状态，以及位置回拉权重。 |
| `rc_manual_feedback_ready` | `bool` | 遥控修正和自动水平控制的协调状态，以及位置回拉权重。 |
| `rc_manual_active` | `bool` | 遥控修正和自动水平控制的协调状态，以及位置回拉权重。 |
| `rc_position_weight` | `float32` | 遥控修正和自动水平控制的协调状态，以及位置回拉权重。 |
| `recovery_attitude_locked` | `bool` | 恢复就绪和 CH12 交接确认窗口的锁存状态，以及锁存时间。 |
| `recovery_lock_time` | `time` | 恢复就绪和 CH12 交接确认窗口的锁存状态，以及锁存时间。 |
| `height_feedback_valid` | `bool` | 融合高度反馈、保持参考、垂直速度与独立气压下降量。 |
| `height_reference_ready` | `bool` | 融合高度反馈、保持参考、垂直速度与独立气压下降量。 |
| `fused_height_m` | `float32` | 融合高度反馈、保持参考、垂直速度与独立气压下降量。 |
| `hold_fused_height_m` | `float32` | 融合高度反馈、保持参考、垂直速度与独立气压下降量。 |
| `fused_vertical_speed_mps` | `float32` | 融合高度反馈、保持参考、垂直速度与独立气压下降量。 |
| `baro_descended_height_m` | `float32` | 融合高度反馈、保持参考、垂直速度与独立气压下降量。 |
| `detach_target_drop_m` | `float32` | 本次脱离的目标下降量、下降边界和垂直 PI 推力诊断。 |
| `detach_max_drop_m` | `float32` | 本次脱离的目标下降量、下降边界和垂直 PI 推力诊断。 |
| `detach_target_height_m` | `float32` | 本次脱离的目标下降量、下降边界和垂直 PI 推力诊断。 |
| `vertical_integral_thrust` | `float32` | 本次脱离的目标下降量、下降边界和垂直 PI 推力诊断。 |
| `vertical_support_thrust` | `float32` | 本次脱离的目标下降量、下降边界和垂直 PI 推力诊断。 |
| `vertical_proportional_thrust` | `float32` | 本次脱离的目标下降量、下降边界和垂直 PI 推力诊断。 |

### 侧吸与斜面任务状态

`/wall_perch/status`。[消息定义](../msg/WallPerchStatus.msg)

| 字段或常量 | ROS 类型 | 用途或取值 |
| --- | --- | --- |
| `header` | `std_msgs/Header` | ROS 消息头，包含时间戳及适用时的坐标系标识。 |
| `STATE_IDLE` | `uint8` | 固定值 `0`。贴墙状态机阶段，涵盖探墙、悬停、慢速接近、翻转、接触、保持、脱离、恢复、退出和中止。 |
| `STATE_FRONT_WALL_DETECT` | `uint8` | 固定值 `1`。贴墙状态机阶段，涵盖探墙、悬停、慢速接近、翻转、接触、保持、脱离、恢复、退出和中止。 |
| `STATE_STABILIZE_HOVER` | `uint8` | 固定值 `2`。贴墙状态机阶段，涵盖探墙、悬停、慢速接近、翻转、接触、保持、脱离、恢复、退出和中止。 |
| `STATE_SLOW_APPROACH` | `uint8` | 固定值 `3`。贴墙状态机阶段，涵盖探墙、悬停、慢速接近、翻转、接触、保持、脱离、恢复、退出和中止。 |
| `STATE_FLIP_TO_WALL` | `uint8` | 固定值 `4`。贴墙状态机阶段，涵盖探墙、悬停、慢速接近、翻转、接触、保持、脱离、恢复、退出和中止。 |
| `STATE_WALL_CAPTURE` | `uint8` | 固定值 `5`。贴墙状态机阶段，涵盖探墙、悬停、慢速接近、翻转、接触、保持、脱离、恢复、退出和中止。 |
| `STATE_WALL_HOLD` | `uint8` | 固定值 `6`。贴墙状态机阶段，涵盖探墙、悬停、慢速接近、翻转、接触、保持、脱离、恢复、退出和中止。 |
| `STATE_WALL_PIN` | `uint8` | 固定值 `7`。贴墙状态机阶段，涵盖探墙、悬停、慢速接近、翻转、接触、保持、脱离、恢复、退出和中止。 |
| `STATE_DETACH_ROTATE` | `uint8` | 固定值 `8`。贴墙状态机阶段，涵盖探墙、悬停、慢速接近、翻转、接触、保持、脱离、恢复、退出和中止。 |
| `STATE_RECOVER` | `uint8` | 固定值 `9`。贴墙状态机阶段，涵盖探墙、悬停、慢速接近、翻转、接触、保持、脱离、恢复、退出和中止。 |
| `STATE_EXIT` | `uint8` | 固定值 `10`。贴墙状态机阶段，涵盖探墙、悬停、慢速接近、翻转、接触、保持、脱离、恢复、退出和中止。 |
| `STATE_ABORT` | `uint8` | 固定值 `11`。贴墙状态机阶段，涵盖探墙、悬停、慢速接近、翻转、接触、保持、脱离、恢复、退出和中止。 |
| `state` | `uint8` | 当前阶段、控制启用状态、控制权请求和控制候选有效性。 |
| `state_name` | `string` | 当前阶段、控制启用状态、控制权请求和控制候选有效性。 |
| `enabled` | `bool` | 当前阶段、控制启用状态、控制权请求和控制候选有效性。 |
| `acquire_request` | `bool` | 当前阶段、控制启用状态、控制权请求和控制候选有效性。 |
| `keep_ownership` | `bool` | 当前阶段、控制启用状态、控制权请求和控制候选有效性。 |
| `candidate_valid` | `bool` | 当前阶段、控制启用状态、控制权请求和控制候选有效性。 |
| `front_range_fresh` | `bool` | 前向和顶部测距、传感器健康、里程计及飞行状态的时效和预检条件。 |
| `top_range_fresh` | `bool` | 前向和顶部测距、传感器健康、里程计及飞行状态的时效和预检条件。 |
| `sensor_health_fresh` | `bool` | 前向和顶部测距、传感器健康、里程计及飞行状态的时效和预检条件。 |
| `top_preflight_ready` | `bool` | 前向和顶部测距、传感器健康、里程计及飞行状态的时效和预检条件。 |
| `odom_fresh` | `bool` | 前向和顶部测距、传感器健康、里程计及飞行状态的时效和预检条件。 |
| `flight_state_fresh` | `bool` | 前向和顶部测距、传感器健康、里程计及飞行状态的时效和预检条件。 |
| `front_ready` | `bool` | 走到下一阶段所需的探墙、翻转、顶向接触和净空条件。 |
| `flip_ready` | `bool` | 走到下一阶段所需的探墙、翻转、顶向接触和净空条件。 |
| `top_contact_ready` | `bool` | 走到下一阶段所需的探墙、翻转、顶向接触和净空条件。 |
| `top_clear_ready` | `bool` | 走到下一阶段所需的探墙、翻转、顶向接触和净空条件。 |
| `fault_detected` | `bool` | 故障、中性设定值请求及姿态目标有效性。 |
| `neutral_setpoint_requested` | `bool` | 故障、中性设定值请求及姿态目标有效性。 |
| `attitude_setpoint_valid` | `bool` | 故障、中性设定值请求及姿态目标有效性。 |
| `front_distance_raw_m` | `float32` | 前向和顶部测距的原始值与滤波值，单位 m。 |
| `front_distance_filtered_m` | `float32` | 前向和顶部测距的原始值与滤波值，单位 m。 |
| `top_distance_raw_m` | `float32` | 前向和顶部测距的原始值与滤波值，单位 m。 |
| `top_distance_filtered_m` | `float32` | 前向和顶部测距的原始值与滤波值，单位 m。 |
| `progress` | `float32` | 动作进度和当前姿态目标。 |
| `attitude_setpoint` | `geometry_msgs/Quaternion` | 动作进度和当前姿态目标。 |
| `thrust_normalized` | `float32` | 归一化总推力目标，以及故障次数和当前原因。 |
| `fault_count` | `uint32` | 归一化总推力目标，以及故障次数和当前原因。 |
| `reason` | `string` | 归一化总推力目标，以及故障次数和当前原因。 |
| `altitude_reference_valid` | `bool` | 相对起飞参考的高度、最低进入高度和进入条件。 |
| `height_above_takeoff_m` | `float32` | 相对起飞参考的高度、最低进入高度和进入条件。 |
| `min_entry_height_m` | `float32` | 相对起飞参考的高度、最低进入高度和进入条件。 |
| `entry_height_ready` | `bool` | 相对起飞参考的高度、最低进入高度和进入条件。 |
| `hold_achieved` | `bool` | 本轮动作已达到的阶段，以及脱离、恢复的完成情况与阻塞原因。 |
| `reached_state_name` | `string` | 本轮动作已达到的阶段，以及脱离、恢复的完成情况与阻塞原因。 |
| `detach_ready` | `bool` | 本轮动作已达到的阶段，以及脱离、恢复的完成情况与阻塞原因。 |
| `detach_completed` | `bool` | 本轮动作已达到的阶段，以及脱离、恢复的完成情况与阻塞原因。 |
| `recovery_completed` | `bool` | 本轮动作已达到的阶段，以及脱离、恢复的完成情况与阻塞原因。 |
| `detach_pending` | `bool` | 本轮动作已达到的阶段，以及脱离、恢复的完成情况与阻塞原因。 |
| `detach_block_reason` | `string` | 本轮动作已达到的阶段，以及脱离、恢复的完成情况与阻塞原因。 |
| `auto_approach_enabled` | `bool` | 自动接近是否启用，以及接近是否暂停。 |
| `approach_paused` | `bool` | 自动接近是否启用，以及接近是否暂停。 |
| `horizontal_velocity_enabled` | `bool` | 水平速度回路就绪、运行和稳定状态，及估计速度、目标、加速度和光流质量。 |
| `horizontal_velocity_ready` | `bool` | 水平速度回路就绪、运行和稳定状态，及估计速度、目标、加速度和光流质量。 |
| `horizontal_velocity_active` | `bool` | 水平速度回路就绪、运行和稳定状态，及估计速度、目标、加速度和光流质量。 |
| `horizontal_velocity_stable` | `bool` | 水平速度回路就绪、运行和稳定状态，及估计速度、目标、加速度和光流质量。 |
| `horizontal_velocity_reason` | `string` | 水平速度回路就绪、运行和稳定状态，及估计速度、目标、加速度和光流质量。 |
| `horizontal_velocity_x_enu_mps` | `float32` | 水平速度回路就绪、运行和稳定状态，及估计速度、目标、加速度和光流质量。 |
| `horizontal_velocity_y_enu_mps` | `float32` | 水平速度回路就绪、运行和稳定状态，及估计速度、目标、加速度和光流质量。 |
| `horizontal_target_x_enu_mps` | `float32` | 水平速度回路就绪、运行和稳定状态，及估计速度、目标、加速度和光流质量。 |
| `horizontal_target_y_enu_mps` | `float32` | 水平速度回路就绪、运行和稳定状态，及估计速度、目标、加速度和光流质量。 |
| `horizontal_accel_x_enu_mps2` | `float32` | 水平速度回路就绪、运行和稳定状态，及估计速度、目标、加速度和光流质量。 |
| `horizontal_accel_y_enu_mps2` | `float32` | 水平速度回路就绪、运行和稳定状态，及估计速度、目标、加速度和光流质量。 |
| `optical_flow_quality` | `uint8` | 水平速度回路就绪、运行和稳定状态，及估计速度、目标、加速度和光流质量。 |
| `vertical_control_active` | `bool` | 垂直控制状态、局部 ENU 高度参考、垂直速度目标和推力修正。 |
| `vertical_reference_valid` | `bool` | 垂直控制状态、局部 ENU 高度参考、垂直速度目标和推力修正。 |
| `vertical_reference_m` | `float32` | 垂直控制状态、局部 ENU 高度参考、垂直速度目标和推力修正。 |
| `vertical_reference_source` | `string` | 垂直控制状态、局部 ENU 高度参考、垂直速度目标和推力修正。 |
| `vertical_target_enu_mps` | `float32` | 垂直控制状态、局部 ENU 高度参考、垂直速度目标和推力修正。 |
| `vertical_thrust_correction` | `float32` | 垂直控制状态、局部 ENU 高度参考、垂直速度目标和推力修正。 |
| `horizontal_equilibrium_enabled` | `bool` | 在 POSCTL 捕获的平衡姿态，以及切换前预发送的姿态目标。 |
| `horizontal_equilibrium_valid` | `bool` | 在 POSCTL 捕获的平衡姿态，以及切换前预发送的姿态目标。 |
| `horizontal_equilibrium_frozen` | `bool` | 在 POSCTL 捕获的平衡姿态，以及切换前预发送的姿态目标。 |
| `horizontal_equilibrium_reason` | `string` | 在 POSCTL 捕获的平衡姿态，以及切换前预发送的姿态目标。 |
| `horizontal_equilibrium_attitude` | `geometry_msgs/Quaternion` | 在 POSCTL 捕获的平衡姿态，以及切换前预发送的姿态目标。 |
| `horizontal_prestream_valid` | `bool` | 在 POSCTL 捕获的平衡姿态，以及切换前预发送的姿态目标。 |
| `horizontal_prestream_attitude` | `geometry_msgs/Quaternion` | 在 POSCTL 捕获的平衡姿态，以及切换前预发送的姿态目标。 |
| `horizontal_forward_target_mps` | `float32` | 接近阶段的前向目标和实测速度、水平 PI 积分以及饱和状态。 |
| `horizontal_forward_measured_mps` | `float32` | 接近阶段的前向目标和实测速度、水平 PI 积分以及饱和状态。 |
| `horizontal_integral_x_enu_mps2` | `float32` | 接近阶段的前向目标和实测速度、水平 PI 积分以及饱和状态。 |
| `horizontal_integral_y_enu_mps2` | `float32` | 接近阶段的前向目标和实测速度、水平 PI 积分以及饱和状态。 |
| `horizontal_integral_active` | `bool` | 接近阶段的前向目标和实测速度、水平 PI 积分以及饱和状态。 |
| `horizontal_integral_reason` | `string` | 接近阶段的前向目标和实测速度、水平 PI 积分以及饱和状态。 |
| `horizontal_control_saturated` | `bool` | 接近阶段的前向目标和实测速度、水平 PI 积分以及饱和状态。 |
| `approach_takeover_thrust` | `float32` | 接管进入 OFFBOARD 时捕获的推力及接近阶段的垂直基准推力。 |
| `approach_base_vertical_thrust` | `float32` | 接管进入 OFFBOARD 时捕获的推力及接近阶段的垂直基准推力。 |
| `flip_vertical_support_enabled` | `bool` | 翻转初段垂直支撑状态、权重和各项推力目标。 |
| `flip_vertical_support_weight` | `float32` | 翻转初段垂直支撑状态、权重和各项推力目标。 |
| `flip_entry_thrust` | `float32` | 翻转初段垂直支撑状态、权重和各项推力目标。 |
| `flip_base_vertical_thrust` | `float32` | 翻转初段垂直支撑状态、权重和各项推力目标。 |
| `flip_support_thrust` | `float32` | 翻转初段垂直支撑状态、权重和各项推力目标。 |
| `flip_pressure_thrust` | `float32` | 翻转初段垂直支撑状态、权重和各项推力目标。 |
| `fault_recovery_completed` | `bool` | 故障恢复是否完成。 |
| `recovery_support_valid` | `bool` | 脱离和恢复期间的推力支撑、限幅、积分及高度误差。 |
| `recovery_thrust_limit` | `float32` | 脱离和恢复期间的推力支撑、限幅、积分及高度误差。 |
| `detach_vertical_active` | `bool` | 脱离和恢复期间的推力支撑、限幅、积分及高度误差。 |
| `detach_vertical_reason` | `string` | 脱离和恢复期间的推力支撑、限幅、积分及高度误差。 |
| `detach_vertical_base_source` | `string` | 脱离和恢复期间的推力支撑、限幅、积分及高度误差。 |
| `detach_vertical_base_thrust` | `float32` | 脱离和恢复期间的推力支撑、限幅、积分及高度误差。 |
| `detach_vertical_integral` | `float32` | 脱离和恢复期间的推力支撑、限幅、积分及高度误差。 |
| `detach_vertical_integral_active` | `bool` | 脱离和恢复期间的推力支撑、限幅、积分及高度误差。 |
| `detach_vertical_saturated` | `bool` | 脱离和恢复期间的推力支撑、限幅、积分及高度误差。 |
| `detach_vertical_slew_limited` | `bool` | 脱离和恢复期间的推力支撑、限幅、积分及高度误差。 |
| `detach_vertical_requested_thrust` | `float32` | 脱离和恢复期间的推力支撑、限幅、积分及高度误差。 |
| `detach_vertical_support_weight` | `float32` | 脱离和恢复期间的推力支撑、限幅、积分及高度误差。 |
| `detach_height_error_m` | `float32` | 脱离和恢复期间的推力支撑、限幅、积分及高度误差。 |
| `departure_clearance_ready` | `bool` | 回正后的离面净空检查和恢复阶段水平积分。 |
| `departure_clearance_distance_m` | `float32` | 回正后的离面净空检查和恢复阶段水平积分。 |
| `departure_clearance_reason` | `string` | 回正后的离面净空检查和恢复阶段水平积分。 |
| `recovery_horizontal_integral_x` | `float32` | 回正后的离面净空检查和恢复阶段水平积分。 |
| `recovery_horizontal_integral_y` | `float32` | 回正后的离面净空检查和恢复阶段水平积分。 |
| `recovery_horizontal_integral_active` | `bool` | 回正后的离面净空检查和恢复阶段水平积分。 |
| `DETACH_TASK_NONE` | `uint8` | 固定值 `0`。独立的脱离任务阶段：转入测距姿态、测距定高、交接就绪、故障和完成。 |
| `DETACH_TASK_ROTATING_TO_RANGE_ENTRY` | `uint8` | 固定值 `1`。独立的脱离任务阶段：转入测距姿态、测距定高、交接就绪、故障和完成。 |
| `DETACH_TASK_RANGE_HEIGHT_CONTROL` | `uint8` | 固定值 `2`。独立的脱离任务阶段：转入测距姿态、测距定高、交接就绪、故障和完成。 |
| `DETACH_TASK_HANDOVER_READY` | `uint8` | 固定值 `3`。独立的脱离任务阶段：转入测距姿态、测距定高、交接就绪、故障和完成。 |
| `DETACH_TASK_FAULT` | `uint8` | 固定值 `4`。独立的脱离任务阶段：转入测距姿态、测距定高、交接就绪、故障和完成。 |
| `DETACH_TASK_COMPLETED` | `uint8` | 固定值 `5`。独立的脱离任务阶段：转入测距姿态、测距定高、交接就绪、故障和完成。 |
| `detach_task_phase` | `uint8` | 本轮脱离任务的阶段、是否启用测距定高、轮次和动作时间。 |
| `detach_task_phase_name` | `string` | 本轮脱离任务的阶段、是否启用测距定高、轮次和动作时间。 |
| `detach_range_height_enabled` | `bool` | 本轮脱离任务的阶段、是否启用测距定高、轮次和动作时间。 |
| `detach_range_episode` | `uint32` | 本轮脱离任务的阶段、是否启用测距定高、轮次和动作时间。 |
| `detach_range_maneuver_id` | `string` | 本轮脱离任务的阶段、是否启用测距定高、轮次和动作时间。 |
| `detach_request_time` | `time` | 本轮脱离任务的阶段、是否启用测距定高、轮次和动作时间。 |
| `detach_rotation_start_time` | `time` | 本轮脱离任务的阶段、是否启用测距定高、轮次和动作时间。 |
| `detach_range_target_locked` | `bool` | 脱离测距参考是否已锁定，以及目标、原始和投影高度数据。 |
| `detach_range_source` | `string` | 脱离测距参考是否已锁定，以及目标、原始和投影高度数据。 |
| `detach_range_target_m` | `float32` | 脱离测距参考是否已锁定，以及目标、原始和投影高度数据。 |
| `detach_range_height_m` | `float32` | 脱离测距参考是否已锁定，以及目标、原始和投影高度数据。 |
| `detach_range_raw_m` | `float32` | 脱离测距参考是否已锁定，以及目标、原始和投影高度数据。 |
| `detach_range_projected_m` | `float32` | 脱离测距参考是否已锁定，以及目标、原始和投影高度数据。 |
| `detach_range_velocity_mps` | `float32` | 常规和快速测距速度估计，以及反馈有效性、时效和失效原因。 |
| `detach_range_velocity_valid` | `bool` | 常规和快速测距速度估计，以及反馈有效性、时效和失效原因。 |
| `detach_range_valid` | `bool` | 常规和快速测距速度估计，以及反馈有效性、时效和失效原因。 |
| `detach_range_height_invalid_since_s` | `float32` | 常规和快速测距速度估计，以及反馈有效性、时效和失效原因。 |
| `detach_range_velocity_age_s` | `float32` | 常规和快速测距速度估计，以及反馈有效性、时效和失效原因。 |
| `detach_range_velocity_invalid_since_s` | `float32` | 常规和快速测距速度估计，以及反馈有效性、时效和失效原因。 |
| `detach_range_velocity_reason` | `string` | 常规和快速测距速度估计，以及反馈有效性、时效和失效原因。 |
| `detach_range_fast_velocity_mps` | `float32` | 常规和快速测距速度估计，以及反馈有效性、时效和失效原因。 |
| `detach_range_fast_velocity_valid` | `bool` | 常规和快速测距速度估计，以及反馈有效性、时效和失效原因。 |
| `detach_range_fast_velocity_age_s` | `float32` | 常规和快速测距速度估计，以及反馈有效性、时效和失效原因。 |
| `detach_range_fast_velocity_reason` | `string` | 常规和快速测距速度估计，以及反馈有效性、时效和失效原因。 |
| `detach_range_current_tilt_deg` | `float32` | 脱离测距采样对应的倾角、姿态匹配误差和等待时间。 |
| `detach_range_sample_tilt_deg` | `float32` | 脱离测距采样对应的倾角、姿态匹配误差和等待时间。 |
| `detach_range_pose_match_dt_s` | `float32` | 脱离测距采样对应的倾角、姿态匹配误差和等待时间。 |
| `detach_range_pose_before_dt_s` | `float32` | 脱离测距采样对应的倾角、姿态匹配误差和等待时间。 |
| `detach_range_pose_after_dt_s` | `float32` | 脱离测距采样对应的倾角、姿态匹配误差和等待时间。 |
| `detach_range_pose_span_s` | `float32` | 脱离测距采样对应的倾角、姿态匹配误差和等待时间。 |
| `detach_range_pose_wait_s` | `float32` | 脱离测距采样对应的倾角、姿态匹配误差和等待时间。 |
| `detach_range_entry_tilt_deg` | `float32` | 脱离测距采样对应的倾角、姿态匹配误差和等待时间。 |
| `detach_range_source_time` | `time` | 当前测距和首次锁定样本的来源时间、接收时间及锁定证据。 |
| `detach_range_received_time` | `time` | 当前测距和首次锁定样本的来源时间、接收时间及锁定证据。 |
| `detach_range_lock_source_time` | `time` | 当前测距和首次锁定样本的来源时间、接收时间及锁定证据。 |
| `detach_range_lock_received_time` | `time` | 当前测距和首次锁定样本的来源时间、接收时间及锁定证据。 |
| `detach_range_lock_raw_m` | `float32` | 当前测距和首次锁定样本的来源时间、接收时间及锁定证据。 |
| `detach_range_lock_height_m` | `float32` | 当前测距和首次锁定样本的来源时间、接收时间及锁定证据。 |
| `detach_range_lock_tilt_deg` | `float32` | 当前测距和首次锁定样本的来源时间、接收时间及锁定证据。 |
| `detach_range_velocity_samples` | `uint32` | 速度采样数量、稳定时长、交接就绪条件，以及配置和拒绝原因。 |
| `detach_range_age_s` | `float32` | 速度采样数量、稳定时长、交接就绪条件，以及配置和拒绝原因。 |
| `detach_range_stable_elapsed_s` | `float32` | 速度采样数量、稳定时长、交接就绪条件，以及配置和拒绝原因。 |
| `detach_range_stable_samples` | `uint32` | 速度采样数量、稳定时长、交接就绪条件，以及配置和拒绝原因。 |
| `detach_range_handover_ready` | `bool` | 速度采样数量、稳定时长、交接就绪条件，以及配置和拒绝原因。 |
| `detach_range_block_reason` | `string` | 速度采样数量、稳定时长、交接就绪条件，以及配置和拒绝原因。 |
| `detach_range_config_json` | `string` | 速度采样数量、稳定时长、交接就绪条件，以及配置和拒绝原因。 |
| `detach_range_rejections_json` | `string` | 速度采样数量、稳定时长、交接就绪条件，以及配置和拒绝原因。 |
| `detach_posctl_request_time` | `time` | 请求和确认切回 POSCTL 的时间。 |
| `detach_posctl_confirmed_time` | `time` | 请求和确认切回 POSCTL 的时间。 |
| `detach_range_target_revision` | `uint32` | 恢复目标的修订号、来源和动作启动时间。 |
| `detach_range_target_source` | `string` | 恢复目标的修订号、来源和动作启动时间。 |
| `detach_range_action_started_time` | `time` | 恢复目标的修订号、来源和动作启动时间。 |
| `recover_attitude_locked` | `bool` | 捕获姿态的演示恢复状态、入场姿态、恢复稳定和降落请求。 |
| `recover_entry_attitude` | `geometry_msgs/Quaternion` | 捕获姿态的演示恢复状态、入场姿态、恢复稳定和降落请求。 |
| `detach_final_pitch_deg` | `float32` | 捕获姿态的演示恢复状态、入场姿态、恢复稳定和降落请求。 |
| `recover_stable` | `bool` | 捕获姿态的演示恢复状态、入场姿态、恢复稳定和降落请求。 |
| `abort_land_requested` | `bool` | 捕获姿态的演示恢复状态、入场姿态、恢复稳定和降落请求。 |
| `incline_active` | `bool` | 斜面模式的启用、就绪、阶段、故障原因和推力上限。 |
| `incline_ready` | `bool` | 斜面模式的启用、就绪、阶段、故障原因和推力上限。 |
| `incline_phase` | `string` | 斜面模式的启用、就绪、阶段、故障原因和推力上限。 |
| `incline_fault_reason` | `string` | 斜面模式的启用、就绪、阶段、故障原因和推力上限。 |
| `incline_thrust_limit` | `float32` | 斜面模式的启用、就绪、阶段、故障原因和推力上限。 |

### 吸顶遥控修正反馈

`/attachment/ceiling_rc_assist`。[消息定义](../msg/CeilingRcAssist.msg)

| 字段或常量 | ROS 类型 | 用途或取值 |
| --- | --- | --- |
| `header` | `std_msgs/Header` | ROS 消息头，包含时间戳及适用时的坐标系标识。 |
| `candidate_stamp` | `time` | 对应候选的生成时间、动作标识、控制序号和阶段，用于匹配这一帧。 |
| `maneuver_id` | `string` | 对应候选的生成时间、动作标识、控制序号和阶段，用于匹配这一帧。 |
| `control_sequence` | `uint64` | 对应候选的生成时间、动作标识、控制序号和阶段，用于匹配这一帧。 |
| `control_phase` | `uint8` | 对应候选的生成时间、动作标识、控制序号和阶段，用于匹配这一帧。 |
| `input_valid` | `bool` | 遥控输入是否有效，以及拨杆是否处于活动状态。 |
| `stick_active` | `bool` | 遥控输入是否有效，以及拨杆是否处于活动状态。 |
| `roll_trim_rad` | `float32` | 最终姿态限幅前的机体滚转和俯仰修正量，单位 rad。 |
| `pitch_trim_rad` | `float32` | 最终姿态限幅前的机体滚转和俯仰修正量，单位 rad。 |

### 侧吸融合参数状态

`/wall_perch/sensor_fusion_status`。[消息定义](../msg/WallSensorFusionStatus.msg)

| 字段或常量 | ROS 类型 | 用途或取值 |
| --- | --- | --- |
| `header` | `std_msgs/Header` | ROS 消息头，包含时间戳及适用时的坐标系标识。 |
| `enabled` | `bool` | 参数管理是否启用，以及当前操作阶段和轮次。 |
| `phase` | `string` | 参数管理是否启用，以及当前操作阶段和轮次。 |
| `episode_id` | `string` | 参数管理是否启用，以及当前操作阶段和轮次。 |
| `snapshot_valid` | `bool` | 原参数快照是否有效、是否需要恢复，以及参数是否已恢复。 |
| `restore_required` | `bool` | 原参数快照是否有效、是否需要恢复，以及参数是否已恢复。 |
| `parameters_restored` | `bool` | 原参数快照是否有效、是否需要恢复，以及参数是否已恢复。 |
| `control_ready` | `bool` | 原参数已获确认、应用等待已结束且操作已清理。控制侧还需检查就绪后的新样本。 |
| `original_flow` | `int32` | 光流和测距融合参数的原值和本轮目标值。 |
| `original_range` | `int32` | 光流和测距融合参数的原值和本轮目标值。 |
| `target_flow` | `int32` | 光流和测距融合参数的原值和本轮目标值。 |
| `target_range` | `int32` | 光流和测距融合参数的原值和本轮目标值。 |
| `confirmed_flow` | `int32` | 通过参数操作确认的光流和测距融合参数值，-1 表示未知。 |
| `confirmed_range` | `int32` | 通过参数操作确认的光流和测距融合参数值，-1 表示未知。 |
| `request_stamp` | `time` | 请求时间、确认时间和可判定就绪的最早时间。 |
| `confirmed_stamp` | `time` | 请求时间、确认时间和可判定就绪的最早时间。 |
| `ready_after` | `time` | 请求时间、确认时间和可判定就绪的最早时间。 |
| `measured_tilt_deg` | `float32` | 实测倾角（度）、重试次数和当前原因。 |
| `retry_count` | `uint32` | 实测倾角（度）、重试次数和当前原因。 |
| `reason` | `string` | 实测倾角（度）、重试次数和当前原因。 |
