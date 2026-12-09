# 飞爬控制包使用指南

本程序通过 ROS1 和 MAVROS 连接 PX4，支持吸顶、侧吸和斜面吸附。网页、终端和遥控器都能提交任务请求。飞手负责解锁、起飞和降落。

## 1. 运行依赖

- **实机和控制测试**需要 ROS1 Noetic、Catkin、MAVROS 和 Python 3。串口雷达需要 `python3-serial`，后台配置和飞控参数通信使用 `python3-yaml`、`python3-pymavlink`。完整 ROS 依赖见 [package.xml](package.xml)。
- **设备**包括 PX4 飞控、接收机与遥控器、顶部和前方 L1 雷达。树莓派部署使用现有 `ros1_noetic` 容器运行 ROS，网页服务可以在宿主机运行。
- **本机离线预览**只需要 Python 3 和浏览器。运行前端地面恢复测试时另需 Node.js。

## 2. 从终端配置

先核对飞控及两颗雷达的串口，替换示例中的设备路径和飞控波特率。在已构建的 ROS 工作空间根目录打开两个终端，分别加载 ROS 和工作空间环境。先在第一个终端启动 MAVROS：

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch px4_wall_ceiling_control wall_console_mavros.launch \
  fcu_url:=/dev/serial/by-id/FCU_DEVICE:230400
```

在第二个终端先启动观察模式：

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch px4_wall_ceiling_control attachment_terminal_flight.launch \
  ceiling_serial_port:=/dev/serial/by-id/TOP_L1_DEVICE \
  front_serial_port:=/dev/serial/by-id/FRONT_L1_DEVICE \
  flight_enabled:=false
```

检查 `/mavros/state`、`/sensor/health` 和 `/mavros/local_position/odom`。需要启用飞行输出时，按实测配置横滚、俯仰和油门通道索引及悬停推力，再用 `flight_enabled:=true` 启动。通道索引从 0 开始。完整设置和任务命令见 [人员操作手册](docs/07operation.md)。

## 3. 从网页测试台配置

- **实机**。访问树莓派的 `http://<树莓派IP>:8790/login`，用设备名和访问码登录，申请控制权。在启动配置中核对飞控、顶部雷达、前方雷达串口、波特率和悬停推力，点击「一键配置并启动」。等反馈就绪，再选吸顶、侧吸或斜面面板并提交对应动作。树莓派服务入口见 [systemd 配置](config/systemd/ceiling_wall_console.service)。
- **离线**。在仓库根目录双击 Windows 的 `Start-CeilingWallConsole.cmd` 或 macOS 的 `Start-CeilingWallConsole.command`。打开 `http://127.0.0.1:8791/login`，使用访问码 `offline`。登录并申请控制权后，选择模拟场景。
- **网页前端**。连接和登录页分别在 `connect.html`、`login.html`，测试主界面在 `index.html`，按钮与状态刷新由 `app.js` 处理，外观由 `style.css` 定义。[前端目录](web/ceiling_wall_console/)

## 4. 遥控器使用规范

| 通道 | 用法 |
| --- | --- |
| `CH1`–`CH4` | 摇杆。上机前核对通道、正反方向、中位及端点。 |
| `CH6`、`CH7` | 分别用于解锁和飞控急停。操作前按目标机配置逐项核对。 |
| `CH9` | 启用遥控任务选择时，默认低、中、高档分别选择吸顶、侧吸和斜面。网页与终端的启动请求须与稳定档位一致。 |
| `CH12` | 已解锁时，首次触发提交启动，保持阶段再次触发请求脱离。吸顶离顶恢复稳定后，可第三次触发以确认交回。每次触发后先释放开关。满足地面停止条件时，也可用它停止基础链路。 |

吸顶和斜面从 `POSCTL` 发起。侧吸的终端入口默认用 `ALTCTL`，网页入口用 `POSCTL`。交接完成以 PX4 实际模式反馈和输出释放为准。遥控地面启动、急停和交回细节见 [人员操作手册](docs/07operation.md)。

### 一键遥控器接管

可选终端工具通过下列命令申请平滑接管，交接由后台完成：

```bash
rosrun px4_wall_ceiling_control rc_takeover.py
```

测试台的「确认交回 POSCTL」用于正常离顶恢复后的交回确认。独立的接管请求从终端发起。[接管脚本](scripts/02operator/rc_takeover.py)

## 5. 修改后如何测试

1. **检查网页**。先用离线测试台核对按钮、状态显示和交回提示。从仓库根目录运行下面的前端和网页后台测试。
2. **检查控制程序**。在现有 `ros1_noetic` 容器里重新构建，再运行吸顶、侧吸和斜面的 ROS 回归。测试使用模拟输入检查状态切换、输出和保护条件。
3. **现场验证**。网页离线场景用来核对界面与操作流程，ROS 模拟用来核对控制逻辑。实机动作还需要对应的台架和现场验证。

```bash
node src/px4_wall_ceiling_control/test/test_mavros_ground_recovery.cjs
python3 -B src/px4_wall_ceiling_control/test/test_ceiling.py --console-only -v
```

```bash
docker exec ros1_noetic bash -lc 'source /opt/ros/noetic/setup.bash && cd /root/ros_ws && catkin_make && source devel/setup.bash && catkin_make run_tests_px4_wall_ceiling_control && catkin_test_results'
```

## 6. docs 下的文档怎么读

第一次使用从人员操作手册开始，再看传感器和对应任务。查代码分工或排查状态切换时，再看架构和分支说明。

| 文档 | 用途 |
| --- | --- |
| [07operation.md](docs/07operation.md) | 人员操作手册，查如何启动、用遥控器或网页提交任务、脱离和交回。 |
| [06sensors.md](docs/06sensors.md) | 传感器与日志，查两颗雷达、有效性、错误码和自动记录。 |
| [02ceiling.md](docs/02ceiling.md) | 吸顶全过程，查接近、贴顶保持、离顶和恢复。 |
| [03wall.md](docs/03wall.md) | 侧吸全过程，查接近墙面、翻转、压墙保持和离墙。 |
| [04incline.md](docs/04incline.md) | 斜面吸附全过程，查低速接近、接触、保持、回平和交回。 |
| [05behaviors.md](docs/05behaviors.md) | 分支行为，深入查脱离制动、恢复和异常处理。 |
| [01architecture.md](docs/01architecture.md) | 系统架构，查节点、话题、坐标系和控制权的关系。 |
| [08data_dictionary.md](docs/08data_dictionary.md) | 数据关系与字段字典，查 ROS 消息、网页配置和飞行日志字段。 |
| [records/](docs/records/) | 历史验证，查当时的试验结果和待验证事项。 |
