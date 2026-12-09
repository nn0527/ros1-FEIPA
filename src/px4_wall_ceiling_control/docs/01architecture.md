# 系统架构与实现边界

## 1. 当前主链路

```mermaid
flowchart LR
    TOP[顶部 L1] --> TD[lidar_distance_node]
    FRONT[前向 L1] --> FD[lidar_distance_node]
    TD -->|顶部原始测距| MANAGER[sensor_range_manager_node]
    FD -->|前向原始测距| MANAGER

    RC[遥控器] --> PX4[PX4]
    PX4 <-->|MAVLink| MAVROS[MAVROS]
    MAVROS --> GATE[terminal_operator_node]
    MAVROS --> CD[ceiling_attachment_decision_node]
    MAVROS --> WD[wall_perch_decision_node]
    MANAGER --> CD
    MANAGER --> WD
    GATE --> CD
    GATE --> WD

    CD -->|AttachmentControlCandidate| MUX[attachment_output_mux_node]
    WD -->|AttachmentControlCandidate| MUX
    GATE --> MUX
    MAVROS --> MUX
    MUX -->|唯一飞控输出| MAVROS
```

当前生产方向是接触式吸顶与侧吸统一链路。旧的通用
FSM/controller/setpoint-mux 链路已从本包移除，仅保留在 git 历史中查询。

## 2. 分层职责

| 层级 | 目录 | 职责 |
|---|---|---|
| 领域逻辑 | `src/.../domain` | 负责几何运算、有效样本持续时间判定、飞行条件检查和控制权切换，独立于 ROS 通信 |
| 接口适配 | `src/.../adapters` | 转换里程计坐标系并构造经过限幅的 MAVROS 消息 |
| 传感器接入 | `scripts/01sensors` | 分别解析每台 L1 的数据并发布原始距离 |
| 传感器管理 | `scripts/01sensors` | 独立校验两路读数、判断时效并转发 |
| 操作输入 | `scripts/02operator` | 按配置处理 CH9 任务选择、CH12 操作、终端和网页请求 |
| 任务决策 | `scripts/03decisions` | 运行吸顶、侧吸和斜面状态机，生成符合边界要求的候选指令 |
| 飞行输出 | `scripts/04outputs` | 确定唯一控制方，检查数据时效、飞控状态和里程计，发布 MAVROS 设定值 |

## 3. 话题接口

| 话题 | 消息类型 | 发布方 | 使用方 |
|---|---|---|---|
| `/sensor/ceiling/raw` | `sensor_msgs/Range` | 顶部雷达 | 测距管理节点 |
| `/sensor/front/raw` | `sensor_msgs/Range` | 前向雷达 | 测距管理节点 |
| `/sensor/ceiling/range` | `sensor_msgs/Range` | 测距管理节点 | 吸顶与侧吸决策节点 |
| `/sensor/front/range` | `sensor_msgs/Range` | 测距管理节点 | 侧吸决策节点 |
| `/sensor/health` | `SensorHealth` | 测距管理节点 | 侧吸决策节点, 诊断模块 |
| `/operator/command` | `OperatorCommand` | 终端操作节点 | 决策节点, 输出仲裁节点 |
| `/ceiling_attachment/status` | `CeilingAttachmentStatus` | 吸顶决策节点 | 诊断模块 |
| `/wall_perch/status` | `WallPerchStatus` | 侧吸决策节点 | 诊断模块 |
| `/ceiling_attachment/control_candidate` | `AttachmentControlCandidate` | 吸顶决策节点 | 输出仲裁节点 |
| `/wall_perch/control_candidate` | `AttachmentControlCandidate` | 侧吸决策节点 | 输出仲裁节点 |
| `/attachment/output_owner` | `std_msgs/UInt8` | 输出仲裁节点 | 决策节点, 诊断模块 |
| `/attachment/output_mode` | `std_msgs/UInt8` | 输出仲裁节点 | 诊断模块 |
| `/mavros/rc/in` | `mavros_msgs/RCIn` | MAVROS | 输出仲裁节点, 启用时的模式管理节点 |
| `/mavros/setpoint_raw/attitude` | `mavros_msgs/AttitudeTarget` | 输出仲裁节点 | MAVROS/PX4 |
| `/attachment/rc_input_age_ms` | `std_msgs/Float32` | 输出仲裁节点 | 诊断模块 |

`/sensor/wall/range`、`/sensor/wall/top_range` 和 `/sensor/selected_source` 均为已废弃的话题别名。

字段类型、枚举和存储关系见[数据字典](08data_dictionary.md)。

## 4. 安全约束

1. 统一运行时由 `attachment_output_mux_node` 独立发布 MAVROS 设定值。
2. 控制权只可在 `NONE` 状态下申请。当前控制方结束任务或超时后，操作须回到中立并保持一段时间，另一任务才可取得控制权。
3. 同一时间只执行一个操作请求。任务执行期间拒绝新的启动请求，过期的操作意图也无法获得控制权。
4. 根据本地接收时间检查测距、飞控状态、里程计、操作指令和候选消息的时效。过期数据会被判为无效。
5. `candidate_valid=false` 会停止发布新的设定值，当前决策节点仍负责完成恢复流程。
6. 总开关控制飞行输出，默认关闭。
7. 飞控由飞手解锁。终端飞行入口确认已连续预发送中立设定值后请求 `OFFBOARD`，待受控脱离和恢复完成后才请求 `ALTCTL`。
8. 输出仲裁节点按通用候选消息接口工作，对各任务采用同一接口。

## 5. 坐标系边界

- MAVROS 里程计使用 ROS 的东－北－天（ENU）世界坐标系和前－左－上（FLU）机体坐标系。
- 本地设定值和姿态设定值按 ROS 坐标约定填充，MAVROS 负责转换为 PX4 的北－东－地（NED）和前－右－下（FRD）坐标系。
- `nav_msgs/Odometry.pose` 使用 `header.frame_id`，`twist` 使用 `child_frame_id`。任务检查升降速度前，`adapters/odometry.py` 会把子坐标系中的线速度转到里程计父坐标系。仅当数据源已在世界坐标系发布速度时，才设 `odom_twist_in_child_frame=false`。
- 测距消息的 `frame_id` 用于标识坐标系。传感器外参、安装方向和倾斜补偿仍需显式核验并由坐标变换逻辑处理。

## 6. 启动入口

- 终端飞行 `launch/system/attachment_terminal_flight.launch`
- 网页测试台 `launch/system/wall_console_flight.launch`
- 共用运行节点 `launch/system/attachment_system_mavros.launch`
- 传感器调试 `launch/sensors/lidar_dual.launch`

启用实体输出前，请阅读 [人员操作手册](07operation.md)。

