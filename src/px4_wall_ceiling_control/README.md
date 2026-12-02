# 文档索引

本包文档按主题组织：1 篇包根索引（本文件）、1 篇架构说明、6 篇主题文档和 `docs/records/` 历史记录。
参数数值以 `config/*.yaml`、launch 覆盖与运行时配置为准，文档中的数值是编写时的快照。

| 文档 | 内容 |
|---|---|
| [01architecture.md](docs/01architecture.md) | 分层职责、话题契约、安全不变量、坐标边界 |
| [02ceiling.md](docs/02ceiling.md) | 吸顶：入口、状态阶段、顶距估算、保持/脱离/恢复、CH12 交回、ceiling + behaviors 合并逻辑流程图 |
| [03wall.md](docs/03wall.md) | 侧吸：接近与翻转门限、压墙保持、水平速度环、融合参数切换、wall + behaviors 合并逻辑流程图 |
| [04incline.md](docs/04incline.md) | 斜面吸附全过程、离开斜面与验证记录 |
| [05behaviors.md](docs/05behaviors.md) | 分支行为：两段垂直控制、离墙演示、动态制动、异常续接、手动回正、自动降落分支 |
| [06sensors.md](docs/06sensors.md) | 两路 L1、校验与健康话题、错误码、自动飞行记录与解释规则 |
| [人员操作手册](docs/07operation.md) | 遥控器、终端与网页测试台操作，含启动、脱离、交接和地面恢复 |
| [records/](docs/records/) | 日期型实飞/台架验证记录与未实现的设计稿，只作历史依据 |

## ROS 消息接口总览

- [OperatorCommand.msg]（`/operator/command`）：传递模式选择、控制启用和接管请求。
- [SensorHealth.msg]（`/sensor/health`）：报告顶部和前向测距的有效性、时效和错误。
- [AttachmentControlCandidate.msg]（`/ceiling_attachment/control_candidate`、`/wall_perch/control_candidate`）：提交控制权请求及竖直速度或姿态与推力目标。
- [CeilingAttachmentStatus.msg]（`/ceiling_attachment/status`）：报告吸顶任务阶段、测距和故障状态。
- [WallPerchStatus.msg]（`/wall_perch/status`）：报告侧吸和斜面任务阶段、脱离及恢复状态。
- [CeilingRcAssist.msg]（`/attachment/ceiling_rc_assist`）：回传吸顶时的遥控滚转和俯仰修正。
- [WallSensorFusionStatus.msg]（`/wall_perch/sensor_fusion_status`）：报告 PX4 光流和测距融合参数的切换、恢复及就绪状态。

## 阅读顺序

1. 先读 [01architecture.md](docs/01architecture.md) 了解唯一输出节点与 控制权约束。
2. 按任务读 [02ceiling.md](docs/02ceiling.md) 、[03wall.md](docs/03wall.md)或[斜面吸附全过程](docs/04incline.md)。
3. 涉及脱离、恢复、异常处理时读 [05behaviors.md](docs/05behaviors.md)。
4. 上机前阅读[传感器与自动记录](docs/06sensors.md)和[人员操作手册](docs/07operation.md)。

## 运行入口

[lidar_dual.launch](launch/sensors/lidar_dual.launch)：启动顶部和前方测距仪，读取并校验距离，用于单独调试传感器。

[wall_console_mavros.launch](launch/system/wall_console_mavros.launch)：启动 MAVROS，建立 ROS 与 PX4 飞控之间的通信。

[attachment_system_mavros.launch](launch/system/attachment_system_mavros.launch)：启动测距、任务控制和日志等底层节点，供两个飞行入口调用。

[attachment_terminal_flight.launch](launch/system/attachment_terminal_flight.launch)：通过终端命令或 CH12 操作吸顶、侧吸和脱离，默认观察，开启实飞开关后允许控制飞控。

[wall_console_flight.launch](launch/system/wall_console_flight.launch)：提供网页测试台使用的吸顶、侧吸和脱离配置，启动时开启飞控控制功能。

## 自动化测试

[`test/`](test/) 用于在修改代码后做自动化回归。测试通过模拟传感器、飞控和操作输入，检查三种模式的状态切换、控制输出与安全保护。测试脚本由测试命令执行，网页测试台日常运行时无需加载。

- 吸顶测试覆盖接近、触顶保持、脱离、恢复和控制权交回。见 [`test_ceiling.py`](test/test_ceiling.py)。
- 侧吸测试覆盖接近、翻转、压墙、脱离回平和恢复，也负责三种模式共用的安全检查及日志回放。见 [`test_wall.py`](test/test_wall.py)。
- 斜面测试覆盖准入、慢速翻转、接触保持、脱离和恢复。见 [`test_incline.py`](test/test_incline.py)。
- 历史日志样本用于离线复现脱离制动、推力交接等场景，集中存放在 [`test/replay_logs/`](test/replay_logs/)。

在已构建并加载环境的 ROS Noetic 工作空间中，
通过 `catkin_make run_tests_px4_wall_ceiling_control` 运行三组 Python 测试，
再用 `catkin_test_results` 查看结果。
MAVROS 地面恢复页面的前端检查通过 Node.js 单独运行。见 [`test_mavros_ground_recovery.cjs`](test/test_mavros_ground_recovery.cjs)。

## 系统配置

[ceiling_wall_console.service](config/systemd/ceiling_wall_console.service)：配置网页测试台的后台服务，安装并启用后自动启动，异常退出时自动重启。

[99-wall-robot-fixed-serial-names.rules](config/udev/99-wall-robot-fixed-serial-names.rules)：按固定 USB 插口给飞控、前方和顶部测距仪设置串口名称，避免插拔或重启后串口编号变化导致连错设备。

## 安全边界（所有文档通用）

- 统一运行时只有一个 MAVROS 设定值发布者：`attachment_output_mux_node`。
- 控制权 只能从 NONE 获取，结束或超时后需经过中性切换驻留才能被另一行为获取。
- 飞行输出由独立开关控制。本包不解锁、不起飞。
- 只有新的实际模式反馈才算完成模式交接；服务返回成功不等于已切换。
- 故障、`cancel` 与状态机退出都不等于物理脱离成功，飞手必须保留已验证的遥控接管路径。

## 维护约定

- 新结论直接改对应主题文档，不再新增日期型说明；验证过程与一次性记录放 `docs/records/`。
- `docs/records/` 中的文件是历史快照，不随代码更新，其中的旧接口与旧路径不代表现状。
- 引用代码时使用仓库相对路径；引用外部脚本或厂家数据时注明来源，避免出现仓库中不存在的程序名。

## 网页测试台前端

[网页目录](web/ceiling_wall_console/)：测试台前端页面。Python 后台把这些文件发给浏览器，并向页面提供机器人状态、接收操作请求。

| 文件 | 作用 |
| --- | --- |
| `connect.html`、`connect.js` | 连接页：填写树莓派的 IP 和端口，进入对应测试台的登录页。 |
| `login.html`、`login.js` | 登录页：提交设备名称和访问码。登录后先观察，申请控制权后才能操作。 |
| `index.html` | 测试主界面：定义吸顶、贴墙和斜面任务的按钮、状态栏和参数输入框。修改按钮文字或查找某个按钮时看这里。 |
| `app.js` | 页面操作：根据后台反馈刷新状态、启用或禁用按钮，并在点击时向后台发送对应请求。 |
| `style.css` | 页面样式：设置布局、颜色、字体和按钮外观。 |
| `manifest.webmanifest` | 网页应用配置：告诉浏览器添加到主屏幕时使用什么名称和图标。 |
| `icon.svg`、`icon-192.png`、`icon-512.png` | 测试台图标：供浏览器标签页和主屏幕快捷方式显示。 |

**“确认交回 POSCTL”按钮**：`index.html` 定义按钮，`app.js` 根据离顶恢复状态决定何时允许点击。点击后，页面向后台发送 `ceiling_handover` 请求，飞行模式管理节点检查交回条件，最终以飞控反馈的模式确认是否完成交接。

## 一键遥控器接管

支持 ABORT 中从实测姿态平滑跟随遥控器，再交回原 ALTCTL / POSCTL。
[rc_takeover.py](scripts/02operator/rc_takeover.py) 是可选的终端工具。运行以下命令会向 `/attachment/rc_takeover` 申请接管，实际交接由后台节点完成。

```bash
rosrun px4_wall_ceiling_control rc_takeover.py
```

当前测试台没有独立的“遥控器接管”按钮。吸顶页面的“确认交回 POSCTL”用于离顶并恢复稳定后确认交回定点模式，发送的是 `ceiling_handover` 请求。详见[测试台说明](docs/07operation.md)。
