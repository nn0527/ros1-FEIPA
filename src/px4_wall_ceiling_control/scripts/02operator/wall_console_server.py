#!/usr/bin/env python3
# 机器人端后台：管理测试进程，并在网页控制台与 ROS 之间传递命令和状态。
import argparse
import json
import math
import os
from pathlib import Path
import secrets
import signal
import shlex
import socket
import subprocess
import sys
import threading
import time
import xmlrpc.client
from urllib.parse import urlsplit

PACKAGE = Path(__file__).resolve().parents[2]
sys.path.append(str(PACKAGE / "src"))
from px4_wall_ceiling_control.wall_console import ConsoleState, DEFAULT_CONFIG, STABLE_PORTS, finite_json, launch_arguments, validate_config, migrate_legacy_ports


# 主节点查询连接：给控制台查询 ROS 主节点的网络请求设置超时。
class MasterTransport(xmlrpc.client.Transport):
    # 连接超时：创建查询连接并限制等待时间。
    def make_connection(self, host):
        connection = super().make_connection(host)
        connection.timeout = 1.0
        return connection


# ROS 注册表：查询当前有哪些发布者、订阅者和服务。
def master_system_state():
    try:
        with xmlrpc.client.ServerProxy(os.environ.get("ROS_MASTER_URI", "http://localhost:11311"),
                                      transport=MasterTransport()) as master:
            code, _, state = master.getSystemState("/wall_console_master_probe")
        if code == 1 and isinstance(state, (list, tuple)) and len(state) == 3:
            return state
    except (OSError, ValueError, xmlrpc.client.Error):
        pass
    return None


# 机器人端后台：启动和停止测试程序，读取飞控反馈，并转发操作者的请求。
class RemoteRuntime:
    # 后台设置：准备进程记录、状态缓存和后台监视任务。
    def __init__(self):
        self.state = ConsoleState()
        self.command_ack_lock = threading.Lock()
        self.command_acks = {}
        self.children = {}
        self.process_logs = {}
        self.stop_requested = False
        self.stopping = False
        self.ros = None
        self.init_lock = threading.Lock()
        self.telemetry_lock = threading.Lock()
        self.telemetry_attempt_at = -math.inf
        self.telemetry_connected = False
        self.publisher = None
        self.subscriptions = []
        self.log_dir = Path.home() / ".ros" / "wall_console"
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.state.event("SSH 已连接；等待启动基础程序")
        threading.Thread(target=self.observe_existing, daemon=True).start()

    # 节点清单：查询当前已在 ROS 中注册的节点。
    @staticmethod
    def nodes():
        state = master_system_state()
        return {node for group in state for _, nodes in group for node in nodes} if state is not None else set()

    # 主节点响应检查：确认 ROS 主节点能否回答查询。
    @staticmethod
    def master_alive():
        return master_system_state() is not None

    # 主节点端口检查：查看配置的 ROS 主节点地址是否能建立连接。
    @staticmethod
    def master_listening():
        target = urlsplit(os.environ.get("ROS_MASTER_URI", "http://localhost:11311"))
        try:
            with socket.create_connection((target.hostname, target.port or 11311), timeout=.4):
                return True
        except OSError:
            return False

    # 主节点准备：优先使用现有主节点，需要时启动并等待它就绪。
    def ensure_ros_master(self, timeout=10):
        if self.master_alive():
            return
        import fcntl
        deadline = time.monotonic() + timeout
        with (self.log_dir / "master-start.lock").open("a") as lock:
            while True:
                if self.stop_requested:
                    raise ValueError("启动已取消：已请求终止现有进程")
                try:
                    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    break
                except BlockingIOError:
                    if time.monotonic() >= deadline:
                        raise ValueError("等待其他控制台启动 ROS master 超时；未重复启动")
                    time.sleep(.1)
            spawned = False
            while True:
                if self.stop_requested:
                    raise ValueError("启动已取消：已请求终止现有进程")
                if self.master_alive():
                    child = self.children.get("roscore")
                    if child is not None and child.poll() is not None:
                        self.children.pop("roscore", None)
                        self.state.event("复用已运行的 ROS master；忽略重复启动实例的退出")
                    if self.state.launch_error == "roscore 已退出，请查看启动日志":
                        self.state.launch_error = ""
                    return
                if time.monotonic() >= deadline:
                    raise ValueError("ROS master 启动超时或已有 master 无响应；未强杀其他实例，请查看启动日志")
                child = self.children.get("roscore")
                if not spawned and (child is None or child.poll() is not None) and not self.master_listening():
                    self.spawn("roscore", ["roscore"])
                    spawned = True
                time.sleep(.2)

    # 子进程启动：运行指定命令并记下进程，供检查和停止时使用。
    def spawn(self, name, args):
        if getattr(self, "stop_requested", False):
            raise ValueError("启动已取消：已请求终止现有进程")
        log = self.log_dir / (name + ".log")
        with log.open("ab") as out:
            self.children[name] = subprocess.Popen(args, stdout=out, stderr=out, start_new_session=True)
        self.state.event("启动 " + name + "；日志 " + str(log))

    # 串口占用检查：找出当前正在使用指定设备的进程。
    @staticmethod
    def port_owners(port):
        owners = set()
        port = str(Path(port).resolve())
        for fd in Path("/proc").glob("[0-9]*/fd/*"):
            try:
                if os.readlink(str(fd)) == port:
                    owners.add(int(fd.parts[2]))
            except OSError:
                continue
        return sorted(owners)

    # 雷达启动准备：检查串口占用和飞控状态，在允许时复位雷达读数。
    def prepare_lidars(self):
        ports = [("ceiling_port", "ceiling_lidar_node"), ("front_port", "front_lidar_node")]
        for key, _ in ports:
            owners = self.port_owners(self.state.config[key])
            if owners:
                raise ValueError("雷达串口仍被旧进程占用，请结束整个旧 roslaunch: "
                                 + self.state.config[key] + " PID " + str(owners))
        import yaml
        import serial
        sensors = yaml.safe_load((PACKAGE / "config/sensors.yaml").read_text(encoding="utf-8"))
        for key, node in ports:
            flight = self.state.snapshot()["status"]["state"]
            if not flight["fresh"] or not flight["value"].get("connected") or flight["value"].get("armed"):
                raise ValueError("雷达启动复位要求新鲜、已连接且未解锁的飞控状态")
            settings = sensors[node]
            if settings.get("input_format", "l1_ascii") != "l1_ascii":
                continue
            try:
                with serial.Serial(self.state.config[key], int(settings.get("baudrate", 38400)),
                                   timeout=0.2, exclusive=True) as device:
                    device.write(b"iHALT")
                    device.flush()
                    time.sleep(0.2)
                    device.reset_input_buffer()
            except OSError as error:
                if key != "front_port":
                    raise
                self.state.event("前部雷达启动故障：" + str(error) + "；贴顶可继续，侧吸需等待前距恢复", "warning")
                continue
            self.state.event("已复位雷达测量: " + self.state.config[key] + "；新节点将重新启动测距")

    # 已有程序检查：查看正在运行的 ROS 程序并更新后台记录。
    def observe_existing(self):
        while self.ros is None:
            try:
                if self.nodes():
                    self.init_ros()
                    return
            except Exception:
                pass
            time.sleep(1)

    # 遥测配置入口：安排设置飞控反馈频率。
    def configure_telemetry(self):
        with self.telemetry_lock:
            self.telemetry_attempt_at = time.monotonic()
            self._configure_telemetry()

    # 飞控反馈频率：向飞控请求测试台需要的遥测消息。
    def _configure_telemetry(self):
        # 地面操作检查：每次设置前确认飞控仍已连接且未解锁。
        def require_disarmed():
            flight = self.state.snapshot()["status"]["state"]
            if not flight["fresh"] or not flight["value"].get("connected") or flight["value"].get("armed"):
                raise ValueError("遥测配置要求新鲜、已连接且未解锁的飞控状态")
        require_disarmed()
        from mavros_msgs.srv import MessageInterval
        self.ros.wait_for_service("/mavros/set_message_interval", timeout=3)
        require_disarmed()
        request = self.ros.ServiceProxy("/mavros/set_message_interval", MessageInterval)
        if not request(message_id=230, message_rate=5.0).success:
            raise ValueError("飞控未确认估计器遥测频率，请查看 MAVROS 日志后重试")
        require_disarmed()
        if not request(message_id=83, message_rate=10.0).success:
            raise ValueError("飞控未确认推力目标遥测频率，无法确认平滑接管所需反馈")
        require_disarmed()
        if request(message_id=105, message_rate=10.0).success:
            self.state.event("已请求 HIGHRES_IMU 10 Hz，获取气压计原始压力；以实际新鲜气压反馈判断离顶")
        else:
            self.state.event("气压遥测频率请求未确认；气压缺失时离顶按钮禁用")
        self.state.event("已请求 ESTIMATOR_STATUS 5 Hz；实际频率仍由飞控链路带宽决定")
        self.state.event("已请求 ATTITUDE_TARGET 10 Hz，用于匹配 ALTCTL 接管推力")

    # 遥测维护：飞控重连后，在未解锁时重新申请需要的反馈。
    def maintain_telemetry(self):
        status = self.state.snapshot()["status"]
        flight = status["state"]
        connected = bool(flight["fresh"] and flight["value"].get("connected"))
        reconnected = connected and not self.telemetry_connected
        self.telemetry_connected = connected
        if not connected or flight["value"].get("armed"):
            return
        if time.monotonic() - self.telemetry_attempt_at < 10.0:
            return
        if reconnected or not status["estimator"]["fresh"]:
            try:
                self.configure_telemetry()
            except Exception as error:
                self.state.event("估计器遥测频率恢复失败，将在未解锁时重试: " + str(error)[:200])

    # 后台 ROS 连接：建立指令和状态的话题连接，让网页能发送请求并查看反馈。
    def init_ros(self):
        with self.init_lock:
            if self.ros is not None:
                return
            import rospy
            from mavros_msgs.msg import State, RCIn, EstimatorStatus, AttitudeTarget, OpticalFlowRad
            from nav_msgs.msg import Odometry
            from sensor_msgs.msg import Range, BatteryState
            from std_msgs.msg import String, UInt8, Bool
            from rosgraph_msgs.msg import Log
            from px4_wall_ceiling_control.msg import SensorHealth, WallPerchStatus, WallSensorFusionStatus, CeilingAttachmentStatus, OperatorCommand
            rospy.init_node("wall_console_bridge", anonymous=True, disable_signals=True)
            self.publisher = rospy.Publisher("/attachment/terminal_command", String, queue_size=1)
            self.subscriptions_ack = rospy.Subscriber("/attachment/terminal_ack", String, self._on_terminal_ack, queue_size=10)
            self.wait_cancel_publisher = rospy.Publisher("/wall_perch/cancel_wait", Bool, queue_size=1)
            topics = {"state": ("/mavros/state", State), "rc": ("/mavros/rc/in", RCIn),
                      "estimator": ("/mavros/estimator_status", EstimatorStatus),
                      "optical_flow": ("/mavros/px4flow/raw/optical_flow_rad", OpticalFlowRad),
                      "odom": ("/mavros/local_position/odom", Odometry),
                      "health": ("/sensor/health", SensorHealth), "wall": ("/wall_perch/status", WallPerchStatus),
                      "ceiling_status": ("/ceiling_attachment/status", CeilingAttachmentStatus),
                      "wall_sensor_fusion": ("/wall_perch/sensor_fusion_status", WallSensorFusionStatus),
                      "rc_takeover": ("/attachment/rc_takeover/status", String),
                      "phase": ("/attachment/flight_phase", String), "reason": ("/attachment/flight_phase_reason", String),
                      "owner": ("/attachment/output_owner", UInt8), "operator": ("/operator/command", OperatorCommand),
                      "front": ("/sensor/front/range", Range), "ceiling": ("/sensor/ceiling/range", Range),
                      "front_diagnostic": ("/sensor/front/diagnostic", String),
                      "ceiling_diagnostic": ("/sensor/ceiling/diagnostic", String),
                      "rc_selected_mode": ("/attachment/rc_selected_mode", String),
                      "ceiling_failsafe": ("/attachment/ceiling_failsafe_status", String),
                      "kill": ("/attachment/kill_switch", String),
                      "setpoint": ("/mavros/setpoint_raw/attitude", AttitudeTarget), "battery": ("/mavros/battery", BatteryState)}
            self.subscriptions = [rospy.Subscriber(topic, kind, self.callback, callback_args=name,
                                    queue_size=1, tcp_nodelay=True) for name, (topic, kind) in topics.items()]
            self.subscriptions.append(rospy.Subscriber("/rosout_agg", Log, self.roslog, queue_size=20))
            self.ros = rospy
            threading.Thread(target=self.monitor, daemon=True).start()

    # 状态消息分发：按话题整理飞控、雷达和任务反馈，更新网页能看到的状态。
    def callback(self, msg, name):
        if name == "state":
            value = {"connected": msg.connected, "armed": msg.armed, "mode": msg.mode}
        elif name == "rc":
            value = {"channels": list(msg.channels), "rssi": msg.rssi}
        elif name == "optical_flow":
            value = {"quality": int(msg.quality)}
        elif name == "estimator":
            value = {"attitude": msg.attitude_status_flag, "vertical_velocity": msg.velocity_vert_status_flag, "horizontal_velocity": msg.velocity_horiz_status_flag}
        elif name == "health":
            value = {"ceiling_valid": msg.ceiling_valid, "front_valid": msg.front_valid,
                     "ceiling_age_s": msg.ceiling_age_s, "front_age_s": msg.front_age_s}
        elif name == "ceiling_status":
            value = {key: getattr(msg, key) for key in ("state_name", "reason", "fault_detected", "attach_confirmed", "distance_stable", "range_fresh", "odom_fresh", "candidate_valid", "ceiling_distance_filtered_m", "compression_m", "target_distance_m", "detach_failed", "activation_ready", "detach_start_height_m", "descended_height_m", "detach_height_ready", "height_source", "baro_fresh", "baro_reference_ready", "baro_pressure_pa", "hold_pressure_pa", "motion_control_enabled", "motion_ready", "baseline_ready", "motion_paused", "recovery_ready", "horizontal_drift_m", "horizontal_speed_mps", "actual_tilt_deg", "actual_body_rate_deg_s", "yaw_reference_rad", "recovery_target_height_m", "target_vertical_speed_mps", "motion_reason", "abort_land_requested", "hold_timed_out", "abort_maneuver_id", "hold_elapsed_s", "hold_timeout_s")}
            value.update({key: getattr(msg, key, None) for key in ("rc_manual_coordination_enabled", "rc_manual_feedback_ready", "rc_manual_active", "rc_position_weight")})
            value.update({key: getattr(msg, key, None) for key in ("height_feedback_valid", "height_reference_ready",
                "fused_height_m", "hold_fused_height_m", "fused_vertical_speed_mps", "baro_descended_height_m",
                "detach_target_drop_m", "detach_max_drop_m", "detach_target_height_m",
                "vertical_integral_thrust", "vertical_support_thrust", "vertical_proportional_thrust")})
            value["recovery_attitude_locked"] = getattr(msg, "recovery_attitude_locked", False)
            stamp = getattr(msg, "recovery_lock_time", None)
            value["recovery_lock_time"] = stamp.to_sec() if hasattr(stamp, "to_sec") else 0.
        elif name == "wall_sensor_fusion":
            value = {key: getattr(msg, key) for key in (
                "enabled", "phase", "episode_id", "snapshot_valid", "restore_required",
                "parameters_restored", "control_ready", "original_flow", "original_range",
                "target_flow", "target_range", "confirmed_flow", "confirmed_range",
                "measured_tilt_deg", "retry_count", "reason")}
            for key in ("request_stamp", "confirmed_stamp", "ready_after"):
                value[key] = getattr(msg, key).to_sec()
        elif name == "wall":
            value = {key: getattr(msg, key) for key in ("state_name", "reason", "progress", "fault_detected",
                      "front_distance_filtered_m", "top_distance_filtered_m", "thrust_normalized", "top_contact_ready",
                      "altitude_reference_valid", "height_above_takeoff_m", "min_entry_height_m", "entry_height_ready",
                      "hold_achieved", "reached_state_name", "detach_ready", "detach_completed", "recovery_completed",
                      "detach_pending", "detach_block_reason", "flip_ready", "front_range_fresh", "top_range_fresh",
                      "auto_approach_enabled", "approach_paused", "horizontal_velocity_enabled", "approach_takeover_thrust", "approach_base_vertical_thrust", "horizontal_velocity_ready", "horizontal_velocity_active", "horizontal_velocity_stable", "horizontal_velocity_reason", "horizontal_forward_target_mps", "horizontal_forward_measured_mps", "horizontal_integral_x_enu_mps2", "horizontal_integral_y_enu_mps2", "horizontal_integral_active", "horizontal_integral_reason", "horizontal_control_saturated",  "horizontal_velocity_x_enu_mps", "horizontal_velocity_y_enu_mps", "horizontal_target_x_enu_mps", "horizontal_target_y_enu_mps", "optical_flow_quality", "horizontal_equilibrium_enabled", "horizontal_equilibrium_valid", "horizontal_equilibrium_frozen", "horizontal_equilibrium_reason", "horizontal_prestream_valid", "fault_recovery_completed", "recover_attitude_locked", "recover_stable", "detach_final_pitch_deg", "abort_land_requested", "recovery_support_valid", "recovery_thrust_limit", "detach_vertical_active", "detach_vertical_reason", "detach_vertical_base_source", "detach_vertical_base_thrust", "detach_vertical_integral", "detach_vertical_integral_active", "detach_vertical_saturated", "detach_vertical_slew_limited", "detach_vertical_requested_thrust", "detach_vertical_support_weight", "detach_height_error_m", "departure_clearance_ready", "departure_clearance_distance_m", "departure_clearance_reason", "recovery_horizontal_integral_x", "recovery_horizontal_integral_y", "recovery_horizontal_integral_active",
                      "detach_task_phase", "detach_task_phase_name", "detach_range_height_enabled", "detach_range_episode", "detach_range_maneuver_id", "detach_request_time", "detach_rotation_start_time", "detach_range_target_locked", "detach_range_source", "detach_range_target_m", "detach_range_height_m", "detach_range_raw_m", "detach_range_projected_m", "detach_range_velocity_mps", "detach_range_velocity_valid", "detach_range_valid", "detach_range_height_invalid_since_s", "detach_range_velocity_age_s", "detach_range_velocity_invalid_since_s", "detach_range_velocity_reason", "detach_range_fast_velocity_mps", "detach_range_fast_velocity_valid", "detach_range_fast_velocity_age_s", "detach_range_fast_velocity_reason", "detach_range_current_tilt_deg", "detach_range_sample_tilt_deg", "detach_range_pose_match_dt_s", "detach_range_pose_before_dt_s", "detach_range_pose_after_dt_s", "detach_range_pose_span_s", "detach_range_pose_wait_s", "detach_range_entry_tilt_deg", "detach_range_source_time", "detach_range_received_time", "detach_range_lock_source_time", "detach_range_lock_received_time", "detach_range_lock_raw_m", "detach_range_lock_height_m", "detach_range_lock_tilt_deg", "detach_range_velocity_samples", "detach_range_age_s", "detach_range_stable_elapsed_s", "detach_range_stable_samples", "detach_range_handover_ready", "detach_range_block_reason", "detach_range_config_json", "detach_range_rejections_json", "detach_posctl_request_time", "detach_posctl_confirmed_time", "detach_range_target_revision", "detach_range_target_source", "detach_range_action_started_time")}
            for key in ('detach_request_time', 'detach_rotation_start_time', 'detach_range_source_time', 'detach_range_received_time', 'detach_range_lock_source_time', 'detach_range_lock_received_time', 'detach_posctl_request_time', 'detach_posctl_confirmed_time', 'detach_range_action_started_time'):
                value[key] = getattr(msg, key).to_sec()
        elif name in ("front_diagnostic", "ceiling_diagnostic", "kill", "ceiling_failsafe"):
            value = json.loads(msg.data)
        elif name in ("phase", "reason", "owner", "rc_takeover", "rc_selected_mode"):
            value = msg.data
        elif name == "operator":
            handover = getattr(msg, "pilot_handover_request_time", None)
            value = {"mode": msg.mode, "enabled": msg.enable_control,
                     "pilot_handover_request_time": handover.to_sec() if handover is not None else 0.}
        elif name == "setpoint":
            value = {"thrust": msg.thrust, "type_mask": msg.type_mask}
        elif name == "battery":
            value = {"voltage": msg.voltage, "percentage": msg.percentage}
        elif name in ("ceiling", "front"):
            value = {"range_m": msg.range}
        elif name == "odom":
            from px4_wall_ceiling_control.adapters.odometry import odometry_is_finite, vertical_speed_enu_mps
            from px4_wall_ceiling_control.domain.geometry import euler_from_quaternion
            q = msg.pose.pose.orientation
            finite = odometry_is_finite(msg)
            value = {"finite": finite, "z": msg.pose.pose.position.z,
                     "vertical_speed": vertical_speed_enu_mps(msg) if finite else None,
                     "angles": [math.degrees(v) for v in euler_from_quaternion((q.x, q.y, q.z, q.w))] if finite else None}
        else:
            return
        if name == "wall":
            value.update({key: getattr(msg, key) for key in (
                "incline_active", "incline_ready", "incline_phase", "incline_fault_reason", "incline_thrust_limit")})
        self.state.update(name, finite_json(value))

    # 飞行日志：筛选与当前测试相关的 ROS 日志，记入控制台事件记录。
    def roslog(self, msg):
        if msg.level >= 4 and msg.name in ("/ceiling_attachment_decision_node", "/flight_mode_manager_node", "/wall_perch_decision_node",
                "/attachment_output_mux_node", "/terminal_operator_node", "/mavros"):
            now = time.monotonic()
            if not hasattr(self, "last_warning") or now - self.last_warning > 2:
                self.last_warning = now
                self.state.event(msg.name + ": " + msg.msg[:350], "error" if msg.level >= 8 else "warning")

    # 运行情况检查：核对关键节点、话题和反馈，汇总当前测试程序的状态。
    def inspect_runtime(self):
        required = {"/mavros", "/terminal_operator_node", "/flight_mode_manager_node",
                    "/attachment_output_mux_node", "/wall_perch_decision_node", "/sensor_range_manager_node",
                    "/ceiling_lidar_node", "/front_lidar_node"}
        nodes = self.nodes()
        if "/ceiling_attachment_decision_node" in nodes:
            required.discard("/front_lidar_node")
        wall_bench = bool(self.ros.get_param("/wall_perch_decision_node/bench_wait_for_ranges", False))
        manager_bench = bool(self.ros.get_param("/flight_mode_manager_node/wall_bench_wait_for_ranges", False))
        enabled = (required <= nodes and self.ros.get_param("/flight_mode_manager_node/enabled", False)
                   and all(self.ros.get_param(name + "/kill_guard_enabled", False) for name in
                           ("/terminal_operator_node", "/flight_mode_manager_node",
                            "/attachment_output_mux_node", "/wall_perch_decision_node"))
                   and wall_bench == manager_bench
                   and self.ros.get_param("/attachment_output_mux_node/output_enabled", False)
                   and self.ros.get_param("/wall_perch_decision_node/decision_enabled", False)
                   and not self.ros.get_param("/flight_mode_manager_node/require_rc_center", False)
                   and (not self.ros.get_param("/attachment_output_mux_node/rc_assist_enabled", False)
                        or self.ros.get_param("/attachment_output_mux_node/rc_roll_yaw_enabled", False)))
        profile = "restrained_bench" if wall_bench and manager_bench else "flight"
        with self.state.lock:
            if required <= nodes:
                running = dict(self.state.config, test_profile=profile)
                url = self.ros.get_param("/mavros/fcu_url", "")
                try:
                    port, baud = url.rsplit(":", 1)
                    running.update(fcu_port=port, baud=int(baud),
                        ceiling_port=self.ros.get_param("/ceiling_lidar_node/serial_port", running["ceiling_port"]),
                        front_port=self.ros.get_param("/front_lidar_node/serial_port", running["front_port"]),
                        hover_thrust=self.ros.get_param("/wall_perch_decision_node/hover_thrust", running["hover_thrust"]))
                    for name, alias in STABLE_PORTS.items():
                        if Path(running[name]).resolve() == Path(alias).resolve():
                            running[name] = alias
                    self.state.config = validate_config(migrate_legacy_ports(running))
                except (ValueError, TypeError):
                    enabled = False
        return {"rc_startup_enabled": bool(getattr(self, "rc_startup_enabled", False)),
                "rc_stop_ch12_enabled": bool(getattr(self, "rc_stop_ch12_enabled", False)),
                "wall_range_faults_diagnostic_only": bool(
                    self.ros.get_param("/wall_perch_decision_node/auto_approach", False)
                    and self.ros.get_param("/flight_mode_manager_node/wall_auto_approach", False)
                    and self.ros.get_param("/wall_perch_decision_node/ignore_range_loss_during_attachment", False)
                    and self.ros.get_param("/flight_mode_manager_node/ignore_range_loss_during_attachment",
                        self.ros.get_param("/wall_perch_decision_node/ignore_range_loss_during_attachment", False))), "wall_pilot_mode": self.ros.get_param("/flight_mode_manager_node/wall_pilot_mode","ALTCTL"), "front_sensor_masked": self.ros.get_param("/attachment/front_sensor_masked", False), "ceiling_distance_gate_enabled": self.ros.get_param("/flight_mode_manager_node/ceiling_distance_gate_enabled", False), "ceiling_enabled": "/ceiling_attachment_decision_node" in nodes,
                "ceiling_motion_enabled": self.ros.get_param("/ceiling_attachment_decision_node/motion_control_enabled", False),
                "ceiling_activation_distance_m": self.ros.get_param("/ceiling_attachment_decision_node/activation_distance_m", .5),
                "enabled": bool(enabled), "test_profile": profile, "nodes": sorted(nodes),
                "missing": sorted(required - nodes), "logger": "/attachment_flight_logger" in nodes}

    # 进程故障提示：结合实际运行的节点判断是否需要报告启动或退出异常。
    def update_process_errors(self, runtime):
        if getattr(self, "stop_requested", False):
            return
        mavros_error = "mavros 无响应，请查看启动日志"
        mavros_present = "/mavros" in runtime.get("nodes", [])
        expected = self.state.config["fcu_port"] + ":" + str(self.state.config["baud"])
        mavros_live = mavros_present and self.mavros_alive() and self.fcu_url_matches(expected)
        with self.state.lock:
            for name, child in list(self.children.items()):
                if child.poll() is None or self.state.starting:
                    continue
                error = name + " 已退出，请查看启动日志"
                replaced = ((name == "roscore" and self.master_alive()) or
                            (name == "wall_flight" and runtime.get("enabled")) or
                            (name == "mavros" and mavros_live))
                if replaced:
                    self.children.pop(name, None)
                    if self.state.launch_error == error:
                        self.state.launch_error = ""
                else:
                    self.state.launch_error = error
            if mavros_present and not mavros_live and not self.state.starting:
                if not self.state.launch_error or self.state.launch_error == mavros_error:
                    self.state.launch_error = mavros_error
            elif mavros_live and self.state.launch_error in (
                    mavros_error, "mavros 已退出，请查看启动日志"):
                self.state.launch_error = ""

    # 后台巡检：定期检查运行状态并更新反馈。
    def monitor(self):
        while not self.ros.is_shutdown():
            try:
                runtime = self.inspect_runtime()
                self.state.update("runtime", runtime)
                self.maintain_telemetry()
                if not getattr(self, "stopping", False):
                    self.update_process_errors(runtime)
            except Exception as error:
                self.state.update("runtime", {"enabled": False, "error": str(error)[:200]})
            time.sleep(1)

    # 启动请求：检查测试配置和当前状态，安排后台执行启动。
    def start(self, config):
        if getattr(self, "repairing", False):
            raise ValueError("正在执行地面恢复，请等待 MAVROS 重启结果")
        if getattr(self, "stopping", False):
            raise ValueError("正在终止现有进程，请等待结束")
        if (getattr(self, "stop_requested", False)
                and self.state.launch_error.startswith("停止核验失败：")):
            raise ValueError("上次停止未完成，请重新停止基础链路并通过核验后再启动")
        self.stop_requested = False
        config = validate_config(migrate_legacy_ports(config))
        if self.ros is None and self.nodes():
            self.init_ros()
        with self.state.lock:
            if self.state.starting:
                return {"message": "基础程序正在启动"}
            if self.ros is not None:
                self.state.update("runtime", self.inspect_runtime())
            if self.state.snapshot()["status"]["runtime"]["fresh"] and self.state.snapshot()["status"]["runtime"]["value"].get("enabled"):
                if self.state.config != config:
                    raise ValueError("基础程序正在运行，当前页面不支持在运行中变更配置")
                url = config["fcu_port"] + ":" + str(config["baud"])
                if not self.fcu_url_matches(url):
                    raise ValueError("已运行 MAVROS 的串口配置与页面不一致")
                flight = self.state.snapshot()["status"]["state"]
                if flight["fresh"] and flight["value"].get("connected") and not flight["value"].get("armed"):
                    self.require_mavros_task_isolation()
                    self.configure_telemetry()
                self.state.launch_error = ""
                return {"message": "基础程序已运行，无需重复启动"}
            flight = self.state.snapshot()["status"]["state"]
            if flight["fresh"] and flight["value"] and flight["value"].get("armed"):
                raise ValueError("请在未解锁且飞控状态有效时启动基础程序")
            self.state.config = config
            self.state.starting = True
            self.state.launch_error = ""
        self.startup_thread = threading.Thread(target=self.start_worker, daemon=True)
        self.startup_thread.start()
        return {"message": "开始启动 MAVROS 与贴墙基础程序"}

    # 飞控通信隔离检查：确认 MAVROS 与任务进程符合独立运行的要求。
    def require_mavros_task_isolation(self):
        blacklist = self.ros.get_param("/mavros/plugin_blacklist", [])
        if not isinstance(blacklist, list) or not {"waypoint", "geofence", "rallypoint"}.issubset(blacklist):
            raise ValueError("MAVROS未停用任务同步插件；请在上锁后终止并重新启动基础程序")

    # 实际启动流程：准备 ROS、飞控通信和雷达，再启动本轮测试节点。
    def start_worker(self):
        try:
            nodes = self.nodes()
            conflicting = nodes & {"/attachment_output_mux_node", "/wall_perch_decision_node", "/flight_mode_manager_node"}
            if conflicting:
                raise ValueError("已有控制节点在运行，请先结束原启动入口: " + ", ".join(sorted(conflicting)))
            for key in ("fcu_port", "ceiling_port", "front_port"):
                if key == "front_port" and not Path(self.state.config[key]).is_char_device():
                    self.state.event("前雷达设备缺失；启动贴顶链路，侧吸等待前距恢复", "warning")
                    continue
                if not Path(self.state.config[key]).is_char_device():
                    raise ValueError("找不到串口设备: " + self.state.config[key])
            self.ensure_ros_master()
            self.init_ros()
            nodes = self.nodes()
            url = self.state.config["fcu_port"] + ":" + str(self.state.config["baud"])
            if "/mavros" in nodes and not self.mavros_alive():
                owners = self.port_owners(self.state.config["fcu_port"])
                if owners:
                    raise ValueError("MAVROS 无响应，但飞控串口仍被进程占用，不能重复启动: " + str(owners))
                nodes.discard("/mavros")
                self.state.event("检测到已退出的 MAVROS 残留注册；重新启动 MAVROS")
            if "/mavros" not in nodes:
                self.spawn("mavros", ["roslaunch", "px4_wall_ceiling_control", "wall_console_mavros.launch", "fcu_url:=" + url])
            elif not self.fcu_url_matches(url):
                raise ValueError("已运行 MAVROS 的串口配置与页面不一致")
            else:
                self.state.event("复用已运行的唯一 MAVROS 实例")
            deadline = time.monotonic() + 25
            while True:
                if self.stop_requested:
                    raise ValueError("启动已取消：已请求终止现有进程")
                item = self.state.snapshot()["status"]["state"]
                if item["fresh"] and item["value"]["connected"]:
                    if item["value"]["armed"]:
                        raise ValueError("飞控已解锁，基础控制链路未启动；请先着陆上锁")
                    break
                if time.monotonic() > deadline:
                    raise ValueError("MAVROS 连接超时，检查飞控串口、波特率与心跳")
                time.sleep(0.2)
            self.require_mavros_task_isolation()
            self.configure_telemetry()
            self.prepare_lidars()
            item = self.state.snapshot()["status"]["state"]
            if not item["fresh"] or not item["value"]["connected"] or item["value"]["armed"]:
                raise ValueError("飞控状态已变化，贴墙基础链路未启动；请在未解锁状态重试")
            self.spawn("wall_flight", launch_arguments(self.state.config))
            deadline = time.monotonic() + 45
            while not (self.state.snapshot()["status"]["runtime"]["value"] or {}).get("enabled", False):
                if self.stop_requested:
                    raise ValueError("启动已取消：已请求终止现有进程")
                child = self.children["wall_flight"]
                if child.poll() is not None:
                    raise ValueError("贴墙链路启动失败，查看 " + str(self.log_dir / "wall_flight.log"))
                if time.monotonic() > deadline:
                    raise ValueError("贴墙节点启动未完成，请查看缺失节点和启动日志")
                time.sleep(0.3)
            self.state.launch_error = ""
            self.state.event("基础程序已就绪。飞手在 POSCTL 下起飞并稳定，再通过测试台或 CH12 提交动作")
        except Exception as error:
            self.state.launch_error = str(error)
            self.state.event(str(error), "error")
        finally:
            self.state.starting = False

    # 通信进程冲突：查找可能仍占用飞控设备或发布控制输出的 MAVROS 进程。
    @staticmethod
    def mavros_process_conflicts():
        control_names = {"attachment_output_mux_node", "flight_mode_manager_node"}
        conflicts = []
        for item in Path("/proc").glob("[0-9]*/cmdline"):
            try:
                args = [a.decode(errors="replace") for a in item.read_bytes().split(b"\0") if a]
            except OSError:
                continue
            names = {Path(a).stem for a in args}
            launch = (any("roslaunch" in a for a in args) and
                      (("mavros" in args and "px4.launch" in args) or
                       "wall_console_mavros.launch" in args or "wall_console_flight.launch" in args))
            if "mavros_node" in names or names & control_names or launch:
                conflicts.append(int(item.parent.name))
        return sorted(conflicts)

    # 残留通信清理：处理妨碍重新建立飞控连接的旧进程。
    @staticmethod
    def cleanup_stale_mavros():
        code = ("import rosnode, rosgraph; "
                "rosnode.cleanup_master_blacklist(rosgraph.Master('/mavros_connection_repair'), ['/mavros'])")
        subprocess.run([sys.executable, "-c", code], stdout=subprocess.PIPE,
                       stderr=subprocess.PIPE, timeout=5, check=True)

    # 飞控连接修复入口：检查当前状态，安排后台重新建立通信。
    def repair_mavros(self, config=None):
        if (config or {}).get("grounded_confirmed") is not True:
            raise ValueError("请先确认飞机已落地、未解锁且电机停止")
        with self.state.lock:
            snapshot = self.state.snapshot()
            flight = snapshot["status"]["state"]
            if flight["fresh"] and (flight.get("value") or {}).get("armed"):
                raise ValueError("飞控仍处于解锁状态，请先落地上锁")
            if self.state.starting or getattr(self, "stopping", False) or getattr(self, "repairing", False):
                raise ValueError("已有启动或停止操作正在进行")
            self.repairing = True
            self.stop_requested = False
            self.state.starting = True
            self.state.launch_error = ""
            self.state.mavros_repair = {"state": "RUNNING", "reason": "正在停止并核验旧链路，随后重启 MAVROS"}
            self.state.event("MAVROS 连接修复请求已接收")
        threading.Thread(target=self.repair_mavros_worker, daemon=True).start()
        return {"message": "地面恢复已开始：停止旧链路后重启 MAVROS；成功后请手动启动基础链路"}

    # 地面修复条件：核对当前飞控和任务状态是否允许修复通信。
    def ensure_mavros_repair_state(self):
        snapshot = self.state.snapshot()
        flight = snapshot["status"]["state"]
        if flight["fresh"] and (flight.get("value") or {}).get("armed"):
            raise ValueError("检测到飞控解锁状态，取消连接修复")
        runtime = snapshot["status"]["runtime"].get("value") or {}
        phase = snapshot["status"]["phase"]
        if runtime.get("enabled") or (phase["fresh"] and phase["value"] not in (None, "IDLE", "LOCKED")):
            raise ValueError("控制链路已进入运行状态，取消连接修复")

    # 实际修复流程：清理通信冲突、重新启动 MAVROS，并检查连接结果。
    def repair_mavros_worker(self):
        try:
            self.stop({"grounded_confirmed": True}, _repair=True)
            self.stop_requested = False
            self.ensure_mavros_repair_state()
            nodes = self.nodes()
            conflicts = self.mavros_process_conflicts()
            if conflicts:
                raise ValueError("仍有 MAVROS 或控制进程 PID " + str(conflicts) + "；请先落地后停止基础链路，修复不会强杀进程")
            port = self.state.config["fcu_port"]
            if not Path(port).is_char_device():
                raise ValueError("找不到飞控串口: " + port)
            owners = self.port_owners(port)
            if owners:
                raise ValueError("飞控串口仍被进程占用 PID " + str(owners) + "，不能重复连接")
            self.ensure_ros_master()
            self.init_ros()
            if "/mavros" in self.nodes():
                if self.mavros_alive() or self.mavros_process_conflicts() or self.port_owners(port):
                    raise ValueError("MAVROS 或串口状态已变化，取消修复；请刷新后重试")
                self.ensure_mavros_repair_state()
                self.cleanup_stale_mavros()
                self.state.event("已清理失效的 /mavros 节点登记")
            if self.stop_requested or self.mavros_process_conflicts() or self.port_owners(port):
                raise ValueError("启动已取消或出现并发进程，未启动 MAVROS")
            self.ensure_mavros_repair_state()
            url = port + ":" + str(self.state.config["baud"])
            with self.state.lock:
                self.state.samples.pop("state", None)
                self.state.mavros_repair = {"state": "RUNNING", "reason": "MAVROS 已重新启动，等待新的飞控心跳"}
            self.spawn("mavros", ["roslaunch", "px4_wall_ceiling_control", "wall_console_mavros.launch", "fcu_url:=" + url])
            deadline = time.monotonic() + 25
            while True:
                if self.stop_requested:
                    raise ValueError("修复已取消")
                child = self.children["mavros"]
                if child.poll() is not None:
                    raise ValueError("MAVROS 启动后退出，请检查 MAVROS 日志与串口")
                item = self.state.snapshot()["status"]["state"]
                if item["fresh"] and item["value"].get("connected"):
                    if item["value"].get("armed"):
                        raise ValueError("检测到飞控已解锁，终止后续修复操作")
                    break
                if time.monotonic() > deadline:
                    raise ValueError("MAVROS 已启动但 25 秒内未收到飞控心跳；请检查供电、接线、串口与波特率")
                time.sleep(.2)
            self.require_mavros_task_isolation()
            reason = "连接修复成功：已收到新的飞控心跳，可重新点击一键配置并启动"
            with self.state.lock:
                self.state.mavros_repair = {"state": "SUCCEEDED", "reason": reason}
                self.state.launch_error = ""
                self.state.event(reason)
        except Exception as error:
            reason = str(error)
            with self.state.lock:
                self.state.mavros_repair = {"state": "FAILED", "reason": reason}
                self.state.launch_error = reason
                self.state.event("MAVROS 连接修复失败：" + reason, "error")
        finally:
            with self.state.lock:
                self.state.starting = False
                self.repairing = False


    # 通信节点检查：确认注册的 MAVROS 节点还能实际响应。
    @staticmethod
    def mavros_alive():
        try:
            code = "import rosnode, sys; sys.exit(0 if rosnode.rosnode_ping('/mavros', max_count=1, verbose=False, skip_cache=True) else 1)"
            result = subprocess.run([sys.executable, "-c", code],
                                    stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=4)
            return result.returncode == 0
        except (subprocess.TimeoutExpired, OSError):
            return False

    # 飞控设备检查：核对 MAVROS 使用的连接地址是否和配置一致。
    def fcu_url_matches(self, expected):
        actual = self.ros.get_param("/mavros/fcu_url", "")
        if actual == expected:
            return True
        try:
            actual_port, actual_baud = actual.rsplit(":", 1)
            expected_port, expected_baud = expected.rsplit(":", 1)
            return (actual_baud == expected_baud and
                    Path(actual_port).resolve() == Path(expected_port).resolve())
        except (ValueError, TypeError):
            return False

    # 操作回执：收到操作节点的回复后，按请求编号找到对应的等待者。
    def _on_terminal_ack(self, message):
        try:reply=json.loads(message.data)
        except (ValueError,TypeError):return
        if not isinstance(reply,dict):return
        with self.command_ack_lock:
            slot=self.command_acks.get(reply.get("id"))
            if slot is not None:
                slot["reply"]=reply
                slot["event"].set()

    # 操作请求：发出带编号的命令并等待操作节点确认结果。
    def _publish_terminal_request(self, command, **fields):
        node = "吸顶" if command == "ceiling" else "终端"
        if not self.publisher or self.publisher.get_num_connections()==0:
            raise ValueError("终端指令节点未订阅，请求未发送")
        request_id=secrets.token_hex(12)
        slot={"event":threading.Event(),"reply":None}
        with self.command_ack_lock:self.command_acks[request_id]=slot
        try:
            self.publisher.publish(json.dumps({"id":request_id,"command":command, **fields}))
            if not slot["event"].wait(2.5):
                raise ValueError("未收到" + node + "节点回执，请核对实时状态。若为旧节点，请在落地上锁后重启基础程序")
            return slot["reply"]
        finally:
            with self.command_ack_lock:self.command_acks.pop(request_id,None)

    # 吸附启动命令：通过统一操作入口发送指定任务的命令并检查回复。
    def _publish_ceiling_request(self, command):
        reply = self._publish_terminal_request(command)
        if (reply.get("accepted") is not True or reply.get("mode") != {"ceiling": 2, "wall": 3, "incline": 5}[command]
                or reply.get("enable_control") is not True):
            error = ValueError("终端节点拒绝：" + str(reply.get("reason", "未提供原因")))
            error.command_rejected = True
            raise error
        return reply

    # 遥控任务选择：把网页选中的任务发给操作节点并检查是否被接受。
    def select_rc_mode(self, config):
        mode = (config or {}).get("mode")
        if mode not in ("ceiling", "wall", "incline"):
            raise ValueError("请选择顶吸、侧吸或斜面")
        with self.state.lock:
            status = self.state.snapshot()["status"]
            if (not all(status[key]["fresh"] for key in ("phase", "owner", "operator"))
                    or status["phase"]["value"] != "IDLE" or status["owner"]["value"] != 0
                    or status["operator"]["value"]["mode"] != 1):
                raise ValueError("等待控制链路待命后再选择模式")
            reply = self._publish_terminal_request("select_rc_mode", mode=mode)
            if reply.get("accepted") is not True or reply.get("selected_mode") != mode:
                raise ValueError(reply.get("reason", "终端节点未确认 CH12 目标"))
            return {"message": "已选择测试台模式"}

    # 斜面动作检查：根据当前反馈判断能否开始斜面任务或申请脱离。
    def _incline_gate(self, detach=False):
        snapshot = self.state.snapshot()
        status = snapshot["status"]
        required = ("runtime", "state", "wall", "operator", "phase", "owner", "kill", "odom", "estimator")
        if any(not status.get(key, {}).get("fresh") for key in required):
            raise ValueError("斜面实时反馈不完整或过期")
        if not status["runtime"]["value"].get("enabled"):
            raise ValueError("基础控制链路未启用")
        flight = status["state"]["value"]
        wall = status["wall"]["value"]
        kill = status["kill"]["value"]
        if not flight.get("connected") or not flight.get("armed") or not kill.get("valid") or kill.get("active"):
            raise ValueError("斜面启动/脱离需要已解锁飞控和有效急停反馈")
        if detach:
            if not (wall.get("incline_active") and wall.get("incline_phase") == "HOLD" and wall.get("detach_ready") and flight.get("mode") == "OFFBOARD"):
                raise ValueError("斜面未处于可脱离的 HOLD")
        elif not (wall.get("incline_ready") and flight.get("mode") == "POSCTL" and status["owner"]["value"] == 0 and status["operator"]["value"].get("mode") in (0, 1) and status["phase"]["value"] == "IDLE"):
            raise ValueError("斜面未标定/未启用，或当前存在控制任务")

    # 斜面启动：检查条件后发送进入斜面任务的请求。
    def incline(self):
        with self.state.lock:
            self._incline_gate()
            reply = self._publish_ceiling_request("incline")
            self.state.event("斜面请求已确认，等待接近准入")
            return {"message": "斜面节点已接收", "request": reply}

    # 斜面脱离：确认当前任务允许脱离，再发出离开斜面的请求。
    def incline_detach(self):
        with self.state.lock:
            self._incline_gate(detach=True)
            self._publish_detach_request("incline")
            return {"message": "斜面脱离请求已提交，等待 RETURN 反馈"}

    # 吸顶启动：通过控制台状态检查后，把吸顶请求发给操作节点。
    def ceiling(self):
        self.state.send_ceiling(self._publish_ceiling_request)
        return {"message":"吸顶节点已确认接收；正在ALTCTL下等待距离和接管条件", "request":self.state.ceiling_request}

    # 离顶请求：按当前吸顶任务的状态申请脱离天花板。
    def ceiling_detach(self):
        self.state.send_ceiling_detach(lambda _: self._publish_detach_request("ceiling"))
        return {"message": "离顶请求已提交；等待吸顶节点确认"}

    # 吸顶交回：发送本轮交回飞手的确认请求。
    def ceiling_handover(self, config):
        lock_time = (config or {}).get("recovery_lock_time")
        with self.state.lock:
            snapshot = self.state.snapshot()
            if not snapshot["can_ceiling_handover"]:
                raise ValueError("等待顶吸恢复稳定及有效飞控反馈")
            if lock_time != snapshot["status"]["ceiling_status"]["value"]["recovery_lock_time"]:
                raise ValueError("恢复阶段已变化，请等待当前任务反馈")
            reply = self._publish_terminal_request("ceiling_handover", recovery_lock_time=lock_time)
            if reply.get("accepted") is not True:
                raise ValueError(reply.get("reason", "终端节点未确认交回请求"))
            self.state.event("测试台已确认顶吸交回请求，等待飞控反馈 POSCTL")
            return {"message": "交回请求已受理，等待飞控确认 POSCTL"}

    # 贴墙启动：通过控制台状态检查后发送贴墙请求。
    def wall(self):
        self.state.send_wall(self._publish_ceiling_request)
        return {"message": "贴墙请求已提交；保持遥控模式稳定飞行，距离及速度反馈条件满足后接管接近"}

    # 离墙请求：检查当前贴墙状态并申请离墙。
    def detach(self):
        self.state.send_detach(lambda _: self._publish_detach_request("wall"))
        return {"message": "离墙请求已发送；控制节点等待连续稳定后旋转，8 秒未满足会取消"}

    # 脱离命令：注明要脱离的任务，发出请求并检查回执。
    def _publish_detach_request(self, mode):
        reply = self._publish_terminal_request("detach", mode=mode)
        if reply.get("accepted") is not True:
            raise ValueError(reply.get("reason", "终端节点未确认脱离请求"))


    # 人工接管请求：调用遥控接管服务并读取处理结果。
    def rc_takeover(self):
        from std_srvs.srv import Trigger
        if self.ros is None:
            raise ValueError("ROS 尚未连接")
        self.ros.wait_for_service("/attachment/rc_takeover", timeout=2.)
        reply = self.ros.ServiceProxy("/attachment/rc_takeover", Trigger)()
        if not reply.success:
            raise ValueError(reply.message)
        self.state.event(reply.message)
        return {"message": reply.message}

    # 取消等待：通知任务结束本轮接管前的等待。
    def cancel_wait(self):
        with self.state.lock:
            if not self.state.snapshot()["can_cancel_wait"]:
                raise ValueError("当前不是 ALTCTL 手动接近等待阶段，取消未发送")
            if not self.wait_cancel_publisher.get_num_connections():
                raise ValueError("模式管理节点未订阅取消等待消息")
            self.wait_cancel_publisher.publish(True)
            self.state.event("已请求取消手动接近等待；以模式阶段反馈为准")
        return {"message": "取消等待已提交；仅等待阶段接受，开始接管后不会中断动作"}

    # 停止测试进程：重新核对进程身份后，关闭本轮测试程序和它们启动的子进程。
    def stop_processes(self):
        keep_telemetry = bool(getattr(self, "stop_keep_telemetry", False))
        scripts = {p.name for p in (PACKAGE / "scripts").rglob("*.py")}
        scripts -= {"wall_console_server.py", "ceiling_wall_console.py", "wall_console.py"}
        launches = {p.name for p in (PACKAGE / "launch").rglob("*.launch")}
        processes, targets, telemetry = {}, {}, set()
        for item in Path("/proc").glob("[0-9]*/cmdline"):
            try:
                original = item.read_bytes()
                args = [a.decode(errors="replace") for a in original.split(b"\0") if a]
                if not args:
                    continue
                parent = int(next(line.split()[1] for line in
                    item.with_name("status").read_text().splitlines() if line.startswith("PPid:")))
                pid = int(item.parent.name)
                processes[pid] = (original, parent)
                names = {Path(a).name for a in args}
                if names & {"wall_console_server.py", "ceiling_wall_console.py"}:
                    continue
                if keep_telemetry and ("mavros_node" in names or
                        ("roslaunch" in names and ("wall_console_mavros.launch" in names or
                         ("mavros" in args and "px4.launch" in names)))):
                    telemetry.add(pid)
                    continue
                if (names & scripts or "mavros_node" in names
                        or ("roslaunch" in names and (names & launches or
                            "px4_wall_ceiling_control" in args or
                            ("mavros" in args and "px4.launch" in names)))
                        or (names & {"record", "rosbag"} and any(
                            "/wall_test_records/" in a or "/ceiling_test/" in a for a in args))):
                    targets[pid] = original
            except (FileNotFoundError, ProcessLookupError):
                continue
        changed = True
        while changed:
            changed = False
            for pid, (_, parent) in processes.items():
                if parent in telemetry and pid not in telemetry:
                    telemetry.add(pid)
                    changed = True
        changed = True
        while changed:
            changed = False
            for pid, (original, parent) in processes.items():
                if parent in targets and pid not in targets and pid not in telemetry:
                    targets[pid] = original
                    changed = True
        return {pid: original for pid, original in targets.items() if pid not in telemetry}

    # 残留节点清理：检查 ROS 注册表，处理停止后仍然残留的测试节点。
    @staticmethod
    def stop_ros_residuals(keep_telemetry=False):
        # 清理时的网络连接：给查询或关闭残留节点的请求设置超时。
        class TimeoutTransport(xmlrpc.client.Transport):
            # 清理连接超时：限制连接残留节点时的等待时间。
            def make_connection(self, host):
                connection = super().make_connection(host)
                connection.timeout = .4
                return connection

        # 节点远程接口：按给定地址创建带超时的查询连接。
        def proxy(uri):
            return xmlrpc.client.ServerProxy(uri, transport=TimeoutTransport())

        caller = "/wall_console_stop_check"
        master = proxy(os.environ.get("ROS_MASTER_URI", "http://localhost:11311"))
        try:
            code, message, state = master.getSystemState(caller)
        except ConnectionRefusedError:
            return []
        if code != 1:
            raise ValueError("停止后无法核验 ROS 节点：" + str(message))
        topics = {"/mavros/state", "/mavros/setpoint_raw/attitude",
                  "/wall_perch/status", "/wall_perch/control_candidate",
                  "/ceiling_attachment/status", "/ceiling_attachment/control_candidate",
                  "/sensor/front/raw", "/sensor/ceiling/raw", "/sensor/health",
                  "/attachment/output_owner", "/attachment/flight_phase", "/operator/command"}
        names = {node for topic, nodes in state[0] if topic in topics for node in nodes}
        names.update(node for group in state for _, nodes in group for node in nodes
                     if node.rsplit("/", 1)[-1] in {
                         "wall_perch_decision_node", "ceiling_attachment_decision_node",
                         "flight_mode_manager_node", "attachment_output_mux_node",
                         "terminal_operator_node", "mavros", "attachment_flight_logger",
                         "ceiling_flight_logger", "ceiling_failsafe_guard_node", "wall_sensor_fusion_manager_node"})
        if keep_telemetry:
            names.discard("/mavros")
        remaining = []

        # 失效节点登记：核对节点地址，清理无法连接的旧节点留下的注册信息。
        def cleanup_refused(name, uri):
            code, message, graph = master.getSystemState(caller)
            if code != 1:
                raise ValueError("无法读取残留注册：" + str(message))
            operations = []
            for method, group in zip(("unregisterPublisher", "unregisterSubscriber"), graph[:2]):
                operations.extend((method, topic, uri) for topic, nodes in group if name in nodes)
            for service, nodes in graph[2]:
                if name in nodes:
                    code, message, endpoint = master.lookupService(caller, service)
                    if code != 1:
                        raise ValueError("无法核验残留服务：" + service + "；" + str(message))
                    operations.append(("unregisterService", service, endpoint))
            for method, resource, endpoint in operations:
                code, _, current_uri = master.lookupNode(caller, name)
                if code == -1:
                    return
                if code != 1:
                    raise ValueError("无法复核节点注册：" + name)
                if current_uri != uri:
                    raise ValueError("停止期间同名节点重新注册：" + name)
                try:
                    proxy(uri).getPid(caller)
                except ConnectionRefusedError:
                    pass
                else:
                    raise ValueError("清理前节点已重新响应：" + name)
                code, message, _ = getattr(master, method)(name, resource, endpoint)
                if code != 1:
                    raise ValueError("清理残留注册失败：" + name + "；" + str(message))
            code, message, graph = master.getSystemState(caller)
            if code != 1:
                raise ValueError("无法复核残留注册：" + str(message))
            if any(name in nodes for group in graph for _, nodes in group):
                raise ValueError("停止后仍有节点注册：" + name)

        for name in sorted(names):
            code, _, uri = master.lookupNode(caller, name)
            if code == -1:
                continue
            if code != 1:
                raise ValueError("无法核验节点注册：" + name)
            try:
                code, _, _ = proxy(uri).getPid(caller)
                if code == 1:
                    remaining.append(name)
                else:
                    raise ValueError("无法确认节点已停止：" + name)
            except ConnectionRefusedError:
                try:
                    cleanup_refused(name, uri)
                except (OSError, xmlrpc.client.Error) as error:
                    raise ValueError("无法安全清理节点注册：" + name + "；" + str(error)) from error
            except (OSError, xmlrpc.client.Error) as error:
                raise ValueError("无法确认节点已停止：" + name + "；" + str(error))
        return remaining

    # 停止结果检查：确认测试相关的进程和节点是否已经退出。
    def verify_stopped(self):
        keep_telemetry = bool(getattr(self, "stop_keep_telemetry", False))
        remaining = self.stop_processes()
        failures = ["残留 PID: " + str(sorted(remaining))] if remaining else []
        nodes = self.stop_ros_residuals(keep_telemetry=keep_telemetry)
        if nodes:
            failures.append("仍存活 ROS 节点: " + ", ".join(nodes))
        for key in ("fcu_port", "ceiling_port", "front_port"):
            if key == "fcu_port" and keep_telemetry:
                continue
            owners = self.port_owners(self.state.config[key])
            if owners:
                failures.append(self.state.config[key] + " 仍被 PID " + str(owners) + " 占用")
        for name, child in self.children.items():
            if name not in ({"roscore", "mavros"} if keep_telemetry else {"roscore"}) and child.poll() is None:
                failures.append("启动进程仍存活: " + name)
        if failures:
            raise ValueError("停止未完成；" + "；".join(failures))

    # 整体停止：结束当前测试流程，清理残留并更新控制台状态。
    def stop(self, config=None, _repair=False):
        resume_rc = bool(getattr(self, "rc_startup_enabled", False) and not _repair)
        keep_transport = resume_rc and self.mavros_alive()
        with self.state.lock:
            if getattr(self, "repairing", False) and not _repair:
                raise ValueError("正在执行地面恢复，请等待 MAVROS 重启结果")
            if getattr(self, "stopping", False):
                raise ValueError("正在终止现有进程，请等待结束")
            snapshot = self.state.snapshot()
            flight = snapshot["status"]["state"]
            value = flight.get("value") or {}
            runtime = snapshot["status"]["runtime"].get("value") or {}
            confirmed = (config or {}).get("grounded_confirmed") is True
            if flight["fresh"] and value.get("armed"):
                raise ValueError("飞控仍处于解锁状态；请先落地并上锁，再终止程序")
            if not flight["fresh"] and not confirmed:
                raise ValueError("飞控反馈过期；需明确确认飞机已落地且电机停止，才可清理异常进程")
            self.stopping = True
            self.stop_requested = True
            self.stop_keep_telemetry = keep_transport
            keep_telemetry = self.stop_keep_telemetry
        try:
            targets = self.stop_processes()
            # 进程身份确认：核对进程号对应的命令行是否仍与检查时相同。
            def alive(pid, original):
                try:
                    return Path('/proc', str(pid), 'cmdline').read_bytes() == original
                except OSError:
                    return False
            for sig, delay in ((signal.SIGINT, 3.0), (signal.SIGTERM, 2.0), (signal.SIGKILL, 2.0)):
                targets.update(self.stop_processes())
                for pid, original in list(targets.items()):
                    if alive(pid, original):
                        try: os.kill(pid, sig)
                        except ProcessLookupError: pass
                deadline = time.monotonic() + delay
                while time.monotonic() < deadline and any(alive(pid, original) for pid, original in targets.items()):
                    time.sleep(.1)
            remaining = [pid for pid, original in targets.items() if alive(pid, original)]
            if remaining:
                raise ValueError("停止未完成；残留 PID: " + str(remaining))
            worker = getattr(self, "startup_thread", None)
            if worker is not None and worker is not threading.current_thread():
                worker.join(timeout=3)
                if worker.is_alive():
                    raise ValueError("启动线程尚未退出，请等待后再次停止基础链路")
            self.verify_stopped()
            time.sleep(.3)
            self.verify_stopped()
            for name in ("wall_flight", "mavros"):
                if name != "mavros" or not keep_telemetry:
                    self.children.pop(name, None)
                    sink=getattr(self,'process_logs',{}).pop(name,None)
                    if sink is not None:sink.close()
            with self.state.lock:
                self.state.pending_since = self.state.detach_pending_since = None
                self.state.ceiling_request = {"state": "NOT_SENT", "reason": "基础链路已停止；等待新的吸附请求"}
                self.state.ceiling_request_seen = False
                self.state.starting = bool(getattr(self, "repairing", False))
                self.state.launch_error = ""
            with self.state.lock:
                if keep_telemetry:
                    telemetry_samples = {"state", "rc", "odom", "estimator", "battery"}
                    self.state.samples = {k: v for k, v in self.state.samples.items() if k in telemetry_samples}
                else:
                    self.state.samples.clear()
            self.state.update("runtime", self.inspect_runtime() if self.ros else {"enabled": False, "nodes": [], "missing": []})
            if resume_rc:
                self.stop_requested = False
                if keep_telemetry:
                    self.state.event("基础链路已停止：控制、雷达及记录进程已终止；遥控启动监听保持运行")
                    return {"message": "基础链路已停止，遥控启动待命；可直接用组合动作重新启动"}
                self.state.event("基础链路及异常 MAVROS 已停止并通过核验；正在恢复最小遥控通信")
                return {"message": "基础链路已停止；正在恢复遥控通信，待飞控状态有效后可拨杆启动"}
            self.state.event("已终止试验控制、MAVROS、雷达及记录进程；可以重新启动")
            return {"message": "现有试验进程已终止，可以重新启动基础程序"}
        except Exception as error:
            with self.state.lock:
                self.stop_requested = True
                self.state.launch_error = "停止核验失败：" + str(error)
            raise ValueError(self.state.launch_error) from error
        finally:
            self.stopping = False
            self.stop_keep_telemetry = False


# 桥接入口：把当前进程的输入输出接到机器人端的共享服务。
def bridge_main():
    from px4_wall_ceiling_control.shared_bridge import relay
    relay(str(Path(__file__).resolve()))


# 远程通信：通过 SSH 与机器人交换状态和操作请求。
class SSHTransport:
    # 远程连接设置：准备连接状态、待回复的请求和后台通信线程。
    def __init__(self, args):
        self.args = args
        self.password = os.environ.pop("WALL_CONSOLE_SSH_PASSWORD", None) if getattr(args, "ssh_auth", "key") == "password" else None
        self.lock = threading.RLock()
        self.snapshot = ConsoleState().snapshot()
        self.connected = False
        self.error = "正在连接树莓派"
        self.arrived = 0.0
        self.heartbeat = 0.0
        self.push_enabled = True
        self.session_id = secrets.token_hex(24)
        self.session = {"control": False, "owner": "", "clients": 0, "push": True}
        threading.Thread(target=self.keepalive_loop, daemon=True).start()
        self.pending = {}
        self.writer = None
        self.client = None
        self.stderr_tail = ""
        threading.Thread(target=self.connect_loop, daemon=True).start()

    # 远程连接循环：连接机器人并读取回复，断开后尝试重新连接。
    def connect_loop(self):
        import paramiko
        while True:
            client = paramiko.SSHClient()
            try:
                client.load_host_keys(str(Path(getattr(self.args, "known_hosts", Path.home() / ".ssh" / "known_hosts")).expanduser()))
                client.set_missing_host_key_policy(paramiko.RejectPolicy())
                client.connect(self.args.ssh_host, port=self.args.ssh_port, username=self.args.ssh_user,
                               key_filename=self.args.ssh_key if getattr(self.args, "ssh_auth", "key") == "key" else None,
                               password=self.password, look_for_keys=False, allow_agent=False,
                               timeout=8, auth_timeout=8)
                client.get_transport().set_keepalive(5)
                source = self.args.remote_workspace + "/devel/setup.bash"
                worker = self.args.remote_workspace + "/src/px4_wall_ceiling_control/scripts/02operator/wall_console_server.py"
                script = "source /opt/ros/noetic/setup.bash && source " + shlex.quote(source) + " && exec python3 " + shlex.quote(worker) + " --bridge"
                command = "docker exec -i " + shlex.quote(self.args.container) + " bash -lc " + shlex.quote(script)
                stdin, stdout, stderr = client.exec_command(command)
                with self.lock:
                    self.client, self.writer = client, stdin
                    self.session = {"control": False, "owner": "", "clients": 0, "push": self.push_enabled}
                    self.arrived = 0.0
                    stdin.write(json.dumps({"client": self.session_id, "label": os.environ.get("COMPUTERNAME", "Windows"), "push": self.push_enabled}) + "\n")
                    stdin.flush()
                # 辅助输出读取：持续取走远端输出，避免输出积压。
                def drain(stream):
                    for line in stream:
                        self.stderr_tail = (self.stderr_tail + line)[-2000:]
                threading.Thread(target=drain, args=(stderr,), daemon=True).start()
                for line in stdout:
                    message = json.loads(line)
                    with self.lock:
                        if message.get("type") == "session":
                            self.session = message["data"]
                            self.connected, self.error, self.heartbeat = True, "", time.monotonic()
                        elif message.get("type") == "snapshot" and self.push_enabled:
                            self.snapshot = message["data"]
                            self.connected, self.error, self.arrived = True, "", time.monotonic()
                            self.heartbeat = self.arrived
                        elif message.get("type") == "reply" and message.get("id") in self.pending:
                            slot = self.pending[message["id"]]
                            slot["reply"] = message
                            slot["event"].set()
                raise ConnectionError("SSH 桥接已结束" + (": " + self.stderr_tail[-300:] if self.stderr_tail else ""))
            except Exception as error:
                with self.lock:
                    self.connected, self.writer, self.error = False, None, str(error)
                    for slot in self.pending.values():
                        slot["reply"] = {"ok": False, "error": "SSH 已断开；操作结果未知，请核对实时状态"}
                        slot["event"].set()
            finally:
                client.close()
            time.sleep(3)

    # 连接保活：定时发送心跳，让远端知道控制台仍然在线。
    def keepalive_loop(self):
        while True:
            time.sleep(2)
            with self.lock:
                if self.writer:
                    try:
                        self.writer.write('{"action":"ping"}\n')
                        self.writer.flush()
                    except OSError:
                        pass

    # 网页状态：把最近收到的机器人反馈和连接情况整理成页面数据。
    def status(self, config):
        with self.lock:
            result = json.loads(json.dumps(self.snapshot))
            age = time.monotonic() - self.arrived if self.arrived else None
            link_connected = self.connected and time.monotonic() - self.heartbeat < 3
            connected = link_connected and self.push_enabled and age is not None and age < 2
            runtime = result["status"]["runtime"]
            if connected and runtime["fresh"] and runtime["value"] and runtime["value"].get("enabled"):
                config = validate_config(result["config"])
            for item in result["status"].values():
                if item["age_s"] is not None:
                    item["age_s"] += age or 0
                    item["fresh"] = connected and item["age_s"] <= item["limit_s"]
            required_feedback = ("runtime", "state", "odom", "estimator", "operator", "phase", "owner", "wall", "kill")
            range_diagnostic_only = bool((runtime.get("value") or {}).get("wall_range_faults_diagnostic_only"))
            if config["test_profile"] != "restrained_bench" and not range_diagnostic_only:
                required_feedback += ("health",)
            stale = any(not result["status"][n]["fresh"] for n in required_feedback)
            check_sources = {"runtime": ("runtime",), "connected": ("state",), "armed": ("state",),
                             "mode": ("state",), "odom": ("odom",), "estimator": ("estimator",),
                             "kill": ("kill",),
                             "health": () if range_diagnostic_only or config["test_profile"] == "restrained_bench" else ("health",),
                             "height": () if config["test_profile"] == "restrained_bench" else ("wall", "odom"), "idle": ("phase", "owner", "operator")}
            for check in result["checks"]:
                if any(not result["status"][name]["fresh"] for name in check_sources.get(check["id"], ())):
                    check["ok"] = False
            if stale and connected:
                labels = {"runtime": "基础程序", "state": "飞控心跳", "odom": "里程计", "estimator": "估计器", "health": "雷达", "operator": "操作节点", "phase": "控制阶段", "owner": "输出归属", "wall": "贴墙决策", "kill": "急停开关"}
                stale_reasons = [labels[name] + "反馈缺失或已过期" for name in required_feedback if not result["status"][name]["fresh"]]
                result["blockers"] = list(dict.fromkeys(result["blockers"] + stale_reasons))
            if not result["status"]["wall"]["fresh"] or not result["status"]["setpoint"]["fresh"]:
                result["success"] = False
            if not connected or stale:
                result["can_wall"] = False
                result["success"] = False
                if not connected:
                    result["blockers"] = ["实时反馈已暂停，动作禁用" if not self.push_enabled else "SSH 反馈中断；历史数据不能用于判断贴墙成功"]
                    for check in result["checks"]:
                        check["ok"] = False
            detach_sources = required_feedback + (("setpoint",) if range_diagnostic_only else ("health", "setpoint"))
            if not connected or any(not result["status"][n]["fresh"] for n in detach_sources):
                if not connected or result["can_detach"]:
                    result["detach_blockers"] = ["离墙所需实时反馈中断或过期"]
                result["can_detach"] = False
            ceiling_sources = ("runtime", "state", "odom", "estimator", "operator", "phase", "owner", "kill", "ceiling_status")
            if not (result["status"]["runtime"]["value"] or {}).get("ceiling_distance_gate_enabled"):
                ceiling_sources += ("health","ceiling")
            if not connected or not self.session.get("control") or any(not result["status"][n]["fresh"] for n in ceiling_sources):
                result["can_ceiling"] = False
                result["ceiling_blockers"] = list(dict.fromkeys(result.get("ceiling_blockers", []) + ["吸顶所需实时反馈或控制权缺失"]))
            ceiling_detach_sources = tuple(n for n in ceiling_sources if n not in ("health", "ceiling")) + ("setpoint",)
            if not connected or not self.session.get("control") or any(not result["status"][n]["fresh"] for n in ceiling_detach_sources):
                result["can_ceiling_detach"] = False
                result["can_ceiling_handover"] = False
            result["config"] = config
            if not connected or stale:
                result["can_cancel_wait"] = False
            result["session"] = dict(self.session, push=self.push_enabled, feedback_live=connected)
            if not self.session.get("control"):
                result["can_wall"] = result["can_detach"] = result["can_cancel_wait"] = False
            result["ssh"] = {"connected": link_connected, "error": self.error, "age_s": age,
                             "host": self.args.ssh_user + "@" + self.args.ssh_host}
            result["connection"] = {name: getattr(self.args, name, None) for name in
                                    ("ssh_port", "container", "remote_workspace")}
            return result

    # 远程操作请求：发送带编号的动作，等待回复或报告超时。
    def request(self, action, config=None):
        identifier = secrets.token_hex(12)
        event = threading.Event()
        with self.lock:
            if not self.connected or not self.writer or time.monotonic() - self.heartbeat >= 3:
                raise ValueError("SSH 未连接，操作未发送")
            if action == "stop" and not self.session.get("control"):
                raise ValueError("需要控制权，终止未发送")
            if action in ("start", "select_rc_mode", "wall", "incline", "incline_detach", "detach", "cancel_wait", "rc_takeover") and (not self.push_enabled or not self.session.get("control") or time.monotonic() - self.arrived >= 2):
                raise ValueError("需要控制权和有效的实时反馈，操作未发送")
            if action == "push":
                self.push_enabled = bool(config["enabled"])
                self.arrived = 0.0
            slot = {"event": event}
            self.pending[identifier] = slot
            try:
                self.writer.write(json.dumps({"id": identifier, "action": action, "config": config}) + "\n")
                self.writer.flush()
            except Exception:
                self.pending.pop(identifier, None)
                raise
        try:
            if not event.wait(15 if action == "stop" else 6):
                raise ValueError("SSH 操作确认超时；不会自动重发，请先核对状态")
            reply = slot["reply"]
            if not reply["ok"]:
                raise ValueError(reply["error"])
            return reply["data"]
        finally:
            with self.lock:
                self.pending.pop(identifier, None)




if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--bridge", action="store_true")
    parser.add_argument("--shared-service", action="store_true")
    options = parser.parse_args()
    if options.shared_service:
        from px4_wall_ceiling_control.shared_bridge import serve
        serve(RemoteRuntime, str(Path.home() / ".ros/wall_console/shared.sock"))
    elif options.bridge:
        bridge_main()
    else:
        parser.error("旧控制台已删除，请运行 ceiling_wall_console.py 使用新版统一测试台")
