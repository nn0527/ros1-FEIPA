# 人员操作手册

本手册用于操作 PX4、ROS1 Noetic 和 MAVROS 组成的吸顶、侧吸与斜面测试系统。飞手负责解锁、起飞与降落。测试台、遥控器和终端都可提交任务请求，接管和交回以 PX4 实际模式反馈为准。

## 1. 开始前检查

- 确认飞控和两颗雷达的串口对应实物。启动后检查 `/mavros/state`、`/sensor/health` 和 `/mavros/local_position/odom`，确认连接、所需距离、姿态和速度反馈有效。
- 在目标机核对摇杆通道、正反方向与中位，并验证飞行模式开关、急停和 PX4 的 OFFBOARD 失联保护。悬停推力、接触距离和雷达安装方向按实测标定。
- 首次先做网页离线预览或终端观察。离线预览只模拟界面和反馈，台架与实飞结论仍需对应测试。

| 遥控通道 | 作用 |
| --- | --- |
| `CH1`–`CH4` | 摇杆，用于手动飞行、姿态修正和地面启动手势 |
| `CH6` | 解锁开关 |
| `CH7` | 飞控急停 |
| `CH9` | 启用遥控任务选择时使用。默认低、中、高档分别选吸顶、侧吸、斜面，按发射机核对档位方向 |
| `CH12` | 已解锁时触发任务、脱离或吸顶交回确认。未解锁且反馈有效时可停止基础链路 |

## 2. 选择启动入口

### 网页测试台

- **离线预览**。在仓库根目录运行 `Start-CeilingWallConsole.cmd`（Windows）或 `Start-CeilingWallConsole.command`（macOS），打开 `http://127.0.0.1:8791/login`，使用访问码 `offline`。登录、申请控制权后，选择一个模拟场景。
- **树莓派测试**。网页默认运行在宿主机的 `8790` 端口，ROS 运行在 `ros1_noetic` 容器中。打开对应 IP 的登录页，填写设备名与访问码。登录后先观察，要操作时再申请控制权，同一时间仅一个设备能操作。核对串口和悬停推力后，点击「一键配置并启动」。浏览器断线时机载任务和日志继续运行，重连后需重新查看反馈。部署入口见[系统服务配置](../config/systemd/ceiling_wall_console.service)。

### 终端观察与实飞入口

先在另一个终端启动 MAVROS，串口和波特率以目标机配置为准。以下为观察启动示例：

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch px4_wall_ceiling_control attachment_terminal_flight.launch \
  ceiling_serial_port:=/dev/serial/by-id/TOP_L1_DEVICE \
  front_serial_port:=/dev/serial/by-id/FRONT_L1_DEVICE \
  flight_enabled:=false
```

观察模式用于检查传感器、飞控和遥控反馈。启用终端实飞入口时改用 `flight_enabled:=true`，并按实测传入 `rc_roll_channel_index`、`rc_pitch_channel_index`、`rc_throttle_channel_index` 和 `hover_thrust`。通道索引从零开始。模式管理器确认连续预发送后才请求 `OFFBOARD`。

### 遥控地面启动手势

启用地面手势时，保持飞控已连接且未解锁、CH6 低位、急停未触发、油门最低。在普通手动模式先回中一次，再将左杆拨到右下、右杆拨到左下，保持约 2 秒。实际杆位要按发射机校准。短响一声表示受理，两声表示就绪，长响表示失败。

## 3. 启动动作、脱离和交回

启用遥控任务选择时，先用 CH9 选定下一轮任务，网页或终端的启动请求也须与稳定档位一致。执行中切换档位只影响下一轮。使用 CH12 时，每次触发后先释放开关。

| 任务 | 启动 | 脱离 | 正常交回 |
| --- | --- | --- | --- |
| 吸顶 | 从 `POSCTL` 发起 | 贴顶保持后请求离顶 | 离顶并恢复稳定后，点击「确认交回 POSCTL」或第三次触发 CH12 |
| 侧吸 | 终端默认从 `ALTCTL` 发起，网页测试台从 `POSCTL` 发起 | 贴墙保持后请求离墙 | 回平与恢复条件满足后，自动交回入口规定的飞手模式 |
| 斜面 | 从 `POSCTL` 发起 | 斜面保持后请求脱离 | 回平、恢复稳定后按条件交回 `POSCTL` |

网页用对应任务按钮提交请求。遥控第一次触发 CH12 提交启动，保持阶段第二次触发请求脱离。终端可发布下列命令，把示例中的 `ceiling` 按需替换为 `wall`、`incline`、`detach` 或 `cancel`：

```bash
rostopic pub -1 /attachment/terminal_command std_msgs/String "data: 'ceiling'"
```

`cancel` 释放任务请求，由当前流程处理恢复。任务期间观察 `/attachment/flight_phase`、`/attachment/output_owner` 和 `/mavros/state`。等待 PX4 实际切回目标模式并确认任务输出已释放，再按正常交接继续操纵。[吸顶流程](02ceiling.md) · [侧吸流程](03wall.md) · [斜面流程](04incline.md)

## 4. 急停与人工接管

CH7 由飞控处理。启用程序急停守卫后，操作、模式及输出节点还会检查 `/attachment/kill_switch` 的有效性。急停触发或反馈过期时，按保护流程处理。启用遥控姿态修正时，以 `/attachment/rc_preview_deg` 核对修正方向和回中情况。摇杆修正受当前任务与限幅约束。

独立的平滑遥控接管通过终端请求，适用于仍已解锁且处于 `OFFBOARD` 的吸顶或侧吸任务，包括符合条件的故障状态。输出节点检查遥控和姿态等反馈后，从当前实测姿态和最近输出平滑过渡到飞手输入。网页的「确认交回 POSCTL」专用于正常离顶后的确认。

```bash
rosrun px4_wall_ceiling_control rc_takeover.py
```

请求受理后，查看 `/attachment/rc_takeover/status` 和 PX4 实际模式。飞手主动用遥控模式开关接管时，按现场已验证的模式切换路径操作。机械脱离由任务或飞手另行确认。

## 5. 地面停止与通信恢复

- **正常停止**。确认落地、未解锁并且电机已停，再使用网页「停止基础链路」。飞控与遥控反馈有效时也可按一次 CH12。正常停止结束控制、雷达与记录，保留健康的 MAVROS 和遥控监听。
- **通信恢复**。飞控反馈断流或 MAVROS 无响应时，现场确认落地、未解锁和电机停止，再按网页权限提示执行「重启 MAVROS（地面恢复）」。等待新的未解锁心跳，恢复后手动重新启动基础链路。程序不会重放旧任务。
- **复盘**。按时间对照自动记录的任务阶段、飞控模式、输出归属和传感器读数，定位请求、接管、动作或交回停在哪一步。[传感器与自动记录](06sensors.md)
