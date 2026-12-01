# 文档索引

本目录按主题组织：1 篇索引（本文件）、1 篇架构说明、7 篇主题文档和 `records/` 历史记录。
参数数值以 `config/*.yaml`、launch 覆盖与运行时配置为准，文档中的数值是编写时的快照。

| 文档 | 内容 |
|---|---|
| [architecture.md](architecture.md) | 分层职责、话题契约、安全不变量、坐标边界 |
| [ceiling.md](ceiling.md) | 吸顶：入口、状态阶段、顶距估算、保持/脱离/恢复、CH12 交回、ceiling + behaviors 合并逻辑流程图 |
| [wall.md](wall.md) | 侧吸：接近与翻转门限、压墙保持、水平速度环、融合参数切换、wall + behaviors 合并逻辑流程图 |
| [behaviors.md](behaviors.md) | 分支行为：两段垂直控制、离墙 demo、动态制动、异常续接、手动回正、自动降落分支 |
| [sensors.md](sensors.md) | 两路 L1、校验与健康话题、错误码、自动飞行记录与解释规则 |
| [rc.md](rc.md) | 通道分配、CH8/CH12、急停、遥控修正、未解锁启动手势、一键接管 |
| [terminal.md](terminal.md) | 终端入口、模式交接契约、上机前校准、实飞顺序、代码责任划分与评估 |
| [console.md](console.md) | 测试台：页面/端口/登录、离线模拟、真机部署、地面恢复 |
| [records/](records/) | 日期型实飞/台架验证记录与未实现的设计稿，只作历史依据 |

## ROS 消息接口总览

- [OperatorCommand.msg]（`/operator/command`）：传递模式选择、控制启用和接管请求。
- [SensorHealth.msg]（`/sensor/health`）：报告顶部和前向测距的有效性、时效和错误。
- [AttachmentControlCandidate.msg]（`/ceiling_attachment/control_candidate`、`/wall_perch/control_candidate`）：提交控制权请求及竖直速度或姿态与推力目标。
- [CeilingAttachmentStatus.msg]（`/ceiling_attachment/status`）：报告吸顶任务阶段、测距和故障状态。
- [WallPerchStatus.msg]（`/wall_perch/status`）：报告侧吸和斜面任务阶段、脱离及恢复状态。
- [CeilingRcAssist.msg]（`/attachment/ceiling_rc_assist`）：回传吸顶时的遥控滚转和俯仰修正。
- [WallSensorFusionStatus.msg]（`/wall_perch/sensor_fusion_status`）：报告 PX4 光流和测距融合参数的切换、恢复及就绪状态。

## 阅读顺序

1. 先读 [architecture.md](architecture.md) 了解唯一输出节点与 owner 约束。
2. 按任务读 [ceiling.md](ceiling.md) 或 [wall.md](wall.md)。
3. 涉及脱离、恢复、异常处理时读 [behaviors.md](behaviors.md)。
4. 上机前读 [sensors.md](sensors.md)、[rc.md](rc.md) 与 [terminal.md](terminal.md)。
5. 使用网页测试台时读 [console.md](console.md)。

## 运行入口

[lidar_dual.launch](../launch/sensors/lidar_dual.launch)：启动顶部和前方测距仪，读取并校验距离，用于单独调试传感器。

[wall_console_mavros.launch](../launch/system/wall_console_mavros.launch)：启动 MAVROS，建立 ROS 与 PX4 飞控之间的通信。

[attachment_system_mavros.launch](../launch/system/attachment_system_mavros.launch)：启动测距、任务控制和日志等底层节点，供两个飞行入口调用。

[attachment_terminal_flight.launch](../launch/system/attachment_terminal_flight.launch)：通过终端命令或 CH12 操作吸顶、侧吸和脱离，默认观察，开启实飞开关后允许控制飞控。

[wall_console_flight.launch](../launch/system/wall_console_flight.launch)：提供网页测试台使用的吸顶、侧吸和脱离配置，启动时开启飞控控制功能。

## 自动化测试

[`test/`](../test/) 用于在修改代码后做自动化回归。测试通过模拟传感器、飞控和操作输入，检查三种模式的状态切换、控制输出与安全保护。测试脚本由测试命令执行，网页测试台日常运行时无需加载。

- 吸顶测试覆盖接近、触顶保持、脱离、恢复和控制权交回。见 [`test_ceiling.py`](../test/test_ceiling.py)。
- 侧吸测试覆盖接近、翻转、压墙、脱离回平和恢复，也负责三种模式共用的安全检查及日志回放。见 [`test_wall.py`](../test/test_wall.py)。
- 斜面测试覆盖准入、慢速翻转、接触保持、脱离和恢复。见 [`test_incline.py`](../test/test_incline.py)。
- 历史日志样本用于离线复现脱离制动、推力交接等场景，集中存放在 [`test/replay_logs/`](../test/replay_logs/)。

在已构建并加载环境的 ROS Noetic 工作空间中，
通过 `catkin_make run_tests_px4_wall_ceiling_control` 运行三组 Python 测试，
再用 `catkin_test_results` 查看结果。
MAVROS 地面恢复页面的前端检查通过 Node.js 单独运行。见 [`test_mavros_ground_recovery.cjs`](../test/test_mavros_ground_recovery.cjs)。

## 系统配置

[ceiling_wall_console.service](../config/systemd/ceiling_wall_console.service)：配置网页测试台的后台服务，安装并启用后自动启动，异常退出时自动重启。

[99-wall-robot-fixed-serial-names.rules](../config/udev/99-wall-robot-fixed-serial-names.rules)：按固定 USB 插口给飞控、前方和顶部测距仪设置串口名称，避免插拔或重启后串口编号变化导致连错设备。

## 安全边界（所有文档通用）

- 统一运行时只有一个 MAVROS 设定值发布者：`attachment_output_mux_node`。
- owner 只能从 NONE 获取，结束或超时后需经过中性切换驻留才能被另一行为获取。
- 飞行输出由独立开关控制。本包不解锁、不起飞。
- 只有新的实际模式反馈才算完成模式交接；服务返回成功不等于已切换。
- 故障、`cancel` 与状态机退出都不等于物理脱离成功，飞手必须保留已验证的遥控接管路径。

## 维护约定

- 新结论直接改对应主题文档，不再新增日期型说明；验证过程与一次性记录放 `records/`。
- `records/` 中的文件是历史快照，不随代码更新，其中的旧接口与旧路径不代表现状。
- 引用代码时使用仓库相对路径；引用外部脚本或厂家数据时注明来源，避免出现仓库中不存在的程序名。
