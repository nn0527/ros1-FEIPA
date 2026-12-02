# 飞爬工作区

## 诊断脚本

- `analyze_feedback_gap.py` 找出飞行日志中 ROS 话题的断流时段。
- `analyze_recover_drift.py` 分析侧吸离墙后恢复阶段的漂移。
- `check_live_feedback.py` 查看测试台后台的实时反馈，统计消息间隔和过期情况。
- `check_mavros_log_stall.py` 对比 MAVROS 日志和飞行记录，排查日志延迟。

## 离线测试台

双击 `Start-CeilingWallConsole.cmd`（Windows）或 `Start-CeilingWallConsole.command`（macOS），在本机启动离线测试台。默认端口为 `8791`，访问码为 `offline`。

项目结构、构建方法和操作流程见 [控制包 README](src/px4_wall_ceiling_control/README.md)。
