#!/usr/bin/env python3
# 操作入口：接收遥控器和控制台命令，并持续发布当前任务。

import json
from functools import wraps
import threading
import time
import rospy
from mavros_msgs.msg import State, RCIn
from mavros_msgs.srv import ParamGet
from std_msgs.msg import Bool, String

from px4_wall_ceiling_control.msg import OperatorCommand, WallPerchStatus, CeilingAttachmentStatus
from px4_wall_ceiling_control.adapters.kill_switch import KillSwitchConfig

from px4_wall_ceiling_control.domain.momentary_switch import MomentarySwitch, ThreePositionSelector
from px4_wall_ceiling_control.rc_startup import audit_ch9_mapping


ATTACHMENT_MODES = {
    "ceiling": OperatorCommand.MODE_CEILING,
    "wall": OperatorCommand.MODE_WALL,
    "incline": OperatorCommand.MODE_INCLINE,
}


# 回调排队：给处理操作指令的函数加上同一把锁，避免同时改动任务状态。
def serialized(callback):
    # 加锁执行：拿到操作锁后再调用原来的函数。
    @wraps(callback)
    def wrapped(self, *args, **kwargs):
        lock = getattr(self, "intent_lock", None)
        if lock is None:
            return callback(self, *args, **kwargs)
        with lock:
            return callback(self, *args, **kwargs)
    return wrapped


# 操作指令节点：把网页、终端和遥控器的操作整理成统一的任务请求。
class TerminalOperatorNode:
    # 操作节点设置：准备遥控通道、任务状态、命令回执和定时发布。
    def __init__(self):
        self.intent_lock = threading.RLock()
        self.rc_wall_toggle_enabled = bool(rospy.get_param("~rc_wall_toggle_enabled", False))
        self.rc_wall_channel_index = int(rospy.get_param("~rc_wall_channel_index", 11))
        if self.rc_wall_channel_index < 0 or self.rc_wall_channel_index == 8:
            raise ValueError("CH12 trigger must not share the CH9 selector channel")
        self.ch9 = ThreePositionSelector(up_is_high=rospy.get_param("~rc_ch9_up_is_high", False))
        self.ch9_mapping_verified = False
        self.ch9_mapping_attempt_at = -float("inf")
        self.ch9_mapping_loading = False
        self.fcu_connection_epoch = 0
        self.console_selected_mode = None
        self.ceiling_status, self.ceiling_status_at = None, None
        self.wall_status, self.wall_status_at = None, None
        self.wall_switch = MomentarySwitch()
        self.pilot_handover_request_time = rospy.Time(0)
        self.front_sensor_masked = False
        self.front_mask_seen_offboard = False
        rospy.set_param("/attachment/front_sensor_masked", False)
        self.mode = OperatorCommand.MODE_STANDBY
        self.detaching = False
        self.detach_pulse = False
        self.was_offboard = False
        self.flight_mode = ""
        self.kill_guard_enabled = bool(rospy.get_param("~kill_guard_enabled", False))
        self.kill_config = None
        self.kill_config_loading = False
        self.kill_config_attempt_at = -float("inf")
        self.rc_channels, self.rc_at = (), None
        self.flight_at = None
        self.flight_connected = self.flight_armed = False
        self.request_acks = {}
        self.command_ack_pub = rospy.Publisher("/attachment/terminal_ack", String, queue_size=10)
        self.kill_pub = rospy.Publisher("/attachment/kill_switch", String, queue_size=1)
        self.selected_mode_pub = rospy.Publisher(
            "/attachment/rc_selected_mode", String, queue_size=1, latch=True)
        self.selected_mode_pub.publish(String(data=self._selection_status()))
        self.command_pub = rospy.Publisher(
            "/operator/command", OperatorCommand, queue_size=10
        )
        self.ceiling_detach_pub = rospy.Publisher(
            "/ceiling_attachment/detach", Bool, queue_size=10
        )
        self.wall_detach_pub = rospy.Publisher(
            "/wall_perch/detach", Bool, queue_size=10
        )
        rospy.Subscriber("/wall_perch/status", WallPerchStatus, self._on_wall_status, queue_size=1)
        rospy.Subscriber("/ceiling_attachment/status", CeilingAttachmentStatus,
                         self._on_ceiling_status, queue_size=1)
        rospy.Subscriber("/mavros/rc/in", RCIn, self._on_rc, queue_size=1)
        rospy.Subscriber(
            "/attachment/terminal_command", String, self._on_command, queue_size=10
        )
        rospy.Subscriber("/mavros/state", State, self._on_state, queue_size=10)
        self.timer = rospy.Timer(rospy.Duration(0.1), self._on_timer)

    # 外部命令入口：解析终端或网页请求，核对请求内容并回复处理结果。
    @serialized
    def _on_command(self, message):
        if not message.data.lstrip().startswith("{"):
            return self._apply_command(message)
        request_id = ""
        command = "ceiling"
        try:
            request = json.loads(message.data)
            request_id = request.get("id", "")
            command = request.get("command", "")
            if (not isinstance(request_id, str) or not 1 <= len(request_id) <= 64
                    or command not in (*ATTACHMENT_MODES, "select_rc_mode", "ceiling_handover", "detach")):
                raise ValueError("请求格式无效")
            if request_id in self.request_acks:
                self.command_ack_pub.publish(String(data=json.dumps(self.request_acks[request_id],ensure_ascii=False)))
                return
            if command == "select_rc_mode":
                if self.rc_wall_toggle_enabled:
                    raise ValueError("遥控 CH9 优先，请在遥控器上选择吸附模式")
                selected = request.get("mode")
                if selected not in ("ceiling", "wall", "incline"):
                    raise ValueError("请选择顶吸、侧吸或斜面")
                if self.mode != OperatorCommand.MODE_STANDBY or self.detaching or self.flight_mode == "OFFBOARD":
                    raise ValueError("当前任务未结束，不能切换 CH12 目标")
                self.console_selected_mode = selected
                self.selected_mode_pub.publish(String(data=self._selection_status()))
                self._ack_request({
                    "id": request_id, "command": command, "accepted": True, "selected_mode": selected,
                })
                return
            if command == "detach":
                selected = request.get("mode")
                if selected not in ("ceiling", "wall", "incline") or self.mode != ATTACHMENT_MODES[selected]:
                    raise ValueError("当前任务已变化，脱离请求已拒绝")
                if not self.detaching:
                    self._on_attachment_toggle()
                if not self.detaching:
                    raise ValueError("等待当前任务进入 HOLD 并满足脱离请求条件")
                self._ack_request({"id": request_id, "command": command, "accepted": True})
                return
            if command == "ceiling_handover":
                status = self.ceiling_status
                if status is None or request.get("recovery_lock_time") != status.recovery_lock_time.to_sec():
                    raise ValueError("恢复阶段已变化，请等待当前任务反馈")
                if not self._request_ceiling_handover(rospy.Time.now()):
                    raise ValueError("交回条件暂未满足，请核对恢复状态与急停反馈")
                self._ack_request({"id": request_id, "command": command, "accepted": True,
                                   "pilot_handover_request_time": self.pilot_handover_request_time.to_sec()})
                return
            age = (rospy.Time.now()-self.flight_at).to_sec() if self.flight_at is not None else float('inf')
            safety = self._kill_report() if self.kill_guard_enabled else {"valid":True,"active":False}
            if not safety['valid'] or safety['active']:
                reason = "急停开关已生效或反馈无效"
            elif not (self.flight_connected and self.flight_armed and 0 <= age <= 1.5):
                reason = "飞控未连接、心跳过期或尚未解锁"
            elif self.mode != OperatorCommand.MODE_STANDBY or self.detaching:
                reason = "已有动作请求，不能重复启动"
            else:
                reason = self._start_mode_problem(command)
                if not reason and self.flight_mode != self._pilot_mode(command):
                    reason = "当前飞控模式不满足启动条件"
            if reason:
                accepted = False
            else:
                self._apply_command(String(data=command))
                accepted = self.mode == ATTACHMENT_MODES[command]
                reason = "吸顶节点已接收：等待有效顶部测距、光流基准及接管条件" if accepted else "节点安全条件变化，请检查急停和飞控反馈"
                if command == "incline" and accepted:
                    reason = "斜面节点已接收：等待前距准入及接管条件"
                if command == "wall" and accepted:
                    reason = "侧吸节点已接收：等待接近准入及接管条件"
                if accepted:
                    self._publish_intent()
            reply = {"id":request_id,"command":command,"accepted":accepted,"reason":reason,
                     "mode":self.mode,"enable_control":accepted,
                     "ros_time":rospy.Time.now().to_sec()}
            self._ack_request(reply)
        except Exception as error:
            reply = {"id":request_id,"command":command,"accepted":False,"reason":str(error)}
            self.command_ack_pub.publish(String(data=json.dumps(reply,ensure_ascii=False)))
        rospy.logwarn("operator request acknowledgement: %s", json.dumps(reply, ensure_ascii=False))

    # 命令回执：把请求是否被接受及原因发回给请求方。
    def _ack_request(self, reply):
        if len(self.request_acks) >= 32:
            self.request_acks.pop(next(iter(self.request_acks)))
        self.request_acks[reply["id"]] = reply
        self.command_ack_pub.publish(String(data=json.dumps(reply, ensure_ascii=False)))

    # 启动前的飞行模式：按任务类型查出飞控应处于定点还是定高模式。
    def _pilot_mode(self, command):
        if command == "wall":
            return str(rospy.get_param("/flight_mode_manager_node/wall_pilot_mode", "ALTCTL")).upper()
        return "POSCTL"

    # 当前任务选择：按配置读取网页选择或已确认的遥控器档位。
    def _selection_status(self):
        if not getattr(self, "rc_wall_toggle_enabled", False):
            return "console:" + (self.console_selected_mode or "")
        if not self.ch9_mapping_verified:
            return "ch9_blocked"
        if self.rc_at is not None and 0 <= (rospy.Time.now() - self.rc_at).to_sec() <= .25:
            return self.ch9.selected or "unavailable"
        return "unavailable"

    # 启动档位检查：核对遥控器的任务选择与启动请求是否一致。
    def _start_mode_problem(self, command):
        if not getattr(self, "rc_wall_toggle_enabled", False):
            return ""
        selected = self._selection_status()
        if selected == "ch9_blocked":
            return "CH9 的 PX4 通道映射未通过检查"
        if selected == "unavailable":
            return "等待 CH9 稳定档位及新鲜遥控反馈"
        if selected != command:
            return "遥控 CH9 优先，启动请求与 CH9 档位不一致"
        return ""

    # 执行操作指令：检查当前任务和飞控状态，再处理启动、脱离或取消。
    def _apply_command(self, message):
        command = message.data.strip().lower()
        if command in ("ceiling", "wall", "incline", "detach") and getattr(self, "kill_guard_enabled", False):
            safety = self._kill_report()
            if not safety["valid"] or safety["active"]:
                rospy.logwarn("terminal operator: kill switch active or unavailable; command rejected")
                return
        if command in ("wall", "incline") and getattr(self, "front_sensor_masked", False):
            rospy.logwarn("front sensor masked during ceiling cycle; wait for confirmed POSCTL handover before wall testing")
            return
        if command in ATTACHMENT_MODES:
            if self.mode != OperatorCommand.MODE_STANDBY or self.detaching:
                rospy.logwarn("terminal operator: finish current cycle before %s", command)
                return
            problem = self._start_mode_problem(command)
            if problem:
                rospy.logwarn("terminal operator: %s", problem)
                return
            pilot_mode = self._pilot_mode(command)
            if self.flight_mode != pilot_mode:
                rospy.logwarn("terminal operator: start only from PX4 %s",pilot_mode)
                return
            if command == "incline":
                from px4_wall_ceiling_control.domain.incline_attachment import InclineSettings
                settings = InclineSettings.read(lambda key, default: rospy.get_param('/incline_attachment/' + key, default))
                error = settings.error(float(rospy.get_param('/attachment_output_mux_node/max_thrust', .85)))
                age = (rospy.Time.now()-self.flight_at).to_sec() if self.flight_at else float('inf')
                if error or not (self.flight_connected and self.flight_armed and 0 <= age <= 1.5):
                    rospy.logwarn('incline start rejected: %s', error or 'flight feedback invalid')
                    return
            self.mode = ATTACHMENT_MODES[command]
            self.was_offboard = False
            self.pilot_handover_request_time = rospy.Time(0)
            if command == "ceiling":
                self.front_sensor_masked = True
                self.front_mask_seen_offboard = False
                rospy.set_param("/attachment/front_sensor_masked", True)
                rospy.logwarn("ceiling requested: front sensor excluded from control until confirmed POSCTL handover")
            rospy.loginfo("terminal operator: %s requested", command)
        elif command == "detach":
            if self.mode not in (
                OperatorCommand.MODE_CEILING,
                OperatorCommand.MODE_WALL,
                OperatorCommand.MODE_INCLINE,
            ):
                rospy.logwarn("terminal operator: no attachment to detach")
                return
            self.pilot_handover_request_time = rospy.Time(0)
            self.detaching = True
            self.detach_pulse = True
            rospy.loginfo("terminal operator: detach requested")
        elif command == "cancel":
            self.mode = OperatorCommand.MODE_STANDBY
            self.detaching = False
            self.detach_pulse = False
            self.pilot_handover_request_time = rospy.Time(0)
            rospy.logwarn("terminal operator: behavior cancel requested")
        else:
            rospy.logwarn("terminal operator: use ceiling, wall, detach or cancel")

    # 飞控状态变化：更新连接、解锁和模式信息，判断本轮操作是否已经交回。
    @serialized
    def _on_state(self, message):
        self.flight_at = rospy.Time.now()
        if getattr(self, "rc_wall_toggle_enabled", False):
            if not message.connected and self.flight_connected:
                self.fcu_connection_epoch += 1
                self.ch9_mapping_verified = False
                self.ch9_mapping_attempt_at = -float("inf")
                self.ch9.reset()
                self.wall_switch.reset()
            now = time.monotonic()
            if (message.connected and not message.armed and not self.ch9_mapping_loading
                    and now - self.ch9_mapping_attempt_at >= 10.0):
                self.ch9_mapping_loading = True
                self.ch9_mapping_attempt_at = now
                threading.Thread(target=self._load_ch9_mapping, args=(self.fcu_connection_epoch,), daemon=True).start()
        self.flight_connected, self.flight_armed = message.connected, message.armed
        if getattr(self, "kill_guard_enabled", False) and message.connected and not message.armed and not self.kill_config_loading and time.monotonic() - self.kill_config_attempt_at >= 10:
            self.kill_config_loading = True
            self.kill_config_attempt_at = time.monotonic()
            threading.Thread(target=self._load_kill_config, daemon=True).start()
        if not message.connected:
            self.kill_config = None
        if getattr(self, "kill_guard_enabled", False) and not message.armed:
            self._release_intent()
        self.flight_mode = message.mode.upper()
        if message.connected and getattr(self, "front_sensor_masked", False):
            if self.flight_mode == "OFFBOARD":
                self.front_mask_seen_offboard = True
            elif self.flight_mode == "POSCTL" and (getattr(self, "front_mask_seen_offboard", False) or self.mode == OperatorCommand.MODE_STANDBY):
                self.front_sensor_masked = False
                self.front_mask_seen_offboard = False
                rospy.set_param("/attachment/front_sensor_masked", False)
                rospy.loginfo("confirmed POSCTL handover: front sensor control input restored")
        if self.flight_mode == "OFFBOARD":
            self.was_offboard = True
        elif self.was_offboard and message.connected and self.flight_mode == (str(rospy.get_param("/flight_mode_manager_node/wall_pilot_mode","ALTCTL")).upper() if self.mode == OperatorCommand.MODE_WALL else "POSCTL"):
            self.mode = OperatorCommand.MODE_STANDBY
            self.detaching = False
            self.detach_pulse = False
            self.was_offboard = False
            self.pilot_handover_request_time = rospy.Time(0)

    # 释放操作请求：清除当前任务意图，让操作节点回到待命。
    def _release_intent(self):
        self.mode = OperatorCommand.MODE_STANDBY
        self.detaching = self.detach_pulse = self.was_offboard = False

        self.pilot_handover_request_time = rospy.Time(0)
    # 急停通道设置：从飞控读取遥控急停开关所需的参数。
    def _load_kill_config(self):
        try:
            get = rospy.ServiceProxy("/mavros/param/get", ParamGet)
            # 急停参数读取：按名称查询一项飞控设置，供识别急停开关使用。
            def read(name, integer=False):
                result = get(param_id=name)
                if not result.success:
                    raise ValueError("FCU parameter unavailable: " + name)
                return result.value.integer if integer else result.value.real
            channel = read("RC_MAP_KILL_SW", True)
            config = (KillSwitchConfig(channel, read("RC_KILLSWITCH_TH"), read("RC%d_MIN" % channel),
                read("RC%d_MAX" % channel), read("RC%d_REV" % channel)) if channel else KillSwitchConfig(0))
            self.kill_config = config
        except Exception as error:
            rospy.logwarn("kill-switch configuration read failed: %s", error)
        finally:
            self.kill_config_loading = False

    # 任务选择通道检查：读取飞控参数，核对 CH9 是否适合用来选择任务。
    def _load_ch9_mapping(self, epoch):
        verified = False
        try:
            get = rospy.ServiceProxy("/mavros/param/get", ParamGet)

            # 通道参数读取：查询一项映射参数，必需参数读取失败时报告原因。
            def read(name, optional=False):
                reply = get(param_id=name)
                if reply.success:
                    return reply.value.integer
                if not optional:
                    raise ValueError("PX4 参数无法读取：" + name)
                return None

            audit_ch9_mapping(read)
            verified = True
        except Exception as error:
            rospy.logwarn("CH9 mapping check failed: %s", error)
        finally:
            with self.intent_lock:
                if epoch == self.fcu_connection_epoch:
                    self.ch9_mapping_verified = verified
                self.ch9_mapping_loading = False

    # 遥控器输入：读取通道值，识别任务选择、触发动作和急停。
    @serialized
    def _on_rc(self, message):
        self.rc_channels, self.rc_at = tuple(message.channels), rospy.Time.now()
        if getattr(self, "rc_wall_toggle_enabled", False):
            now = time.monotonic()
            self.ch9.update(self.rc_channels[8] if len(self.rc_channels) > 8 else None, now)
            pwm = (self.rc_channels[self.rc_wall_channel_index]
                   if len(self.rc_channels) > self.rc_wall_channel_index else None)
            if self.wall_switch.update(pwm, now):
                self._on_wall_toggle()
        if self.kill_guard_enabled and self._kill_report().get("active"):
            self._release_intent()

    # 贴墙状态：记住当前贴墙动作和反馈时间，供处理遥控操作时使用。
    @serialized
    def _on_wall_status(self, message):
        self.wall_status, self.wall_status_at = message, rospy.Time.now()
        if (self.mode in (OperatorCommand.MODE_WALL, OperatorCommand.MODE_INCLINE)
                and message.state == WallPerchStatus.STATE_WALL_HOLD
                and not message.detach_pending and not self.detach_pulse):
            self.detaching = False

    # 遥控按钮触发：先检查是否在等吸顶交回确认，再按当前任务处理按钮。
    def _on_wall_toggle(self):
        if self._request_ceiling_handover(rospy.Time.now()):
            return
        self._on_attachment_toggle()

    # 急停状态：结合开关配置和遥控输入，判断急停信号是否可信、是否生效。
    def _kill_report(self):
        now = rospy.Time.now()
        if self.kill_config is None:
            return {"valid": False, "active": False, "channel": None}
        fresh = self.rc_at is not None and 0 <= (now - self.rc_at).to_sec() <= 0.25
        return self.kill_config.report(self.rc_channels, fresh)

    # 定时更新：发布操作意图和开关状态，供飞行节点持续检查。
    @serialized
    def _on_timer(self, _event):
        self.selected_mode_pub.publish(String(data=self._selection_status()))
        if getattr(self, "kill_guard_enabled", False):
            safety = self._kill_report()
            if not safety["valid"] or safety["active"]:
                self._release_intent()
            self.kill_pub.publish(String(data=json.dumps(safety)))
        self._publish_intent()
        if self.detach_pulse:
            if self.mode == OperatorCommand.MODE_CEILING:
                self.ceiling_detach_pub.publish(Bool(data=True))
            elif self.mode in (OperatorCommand.MODE_WALL, OperatorCommand.MODE_INCLINE):
                self.wall_detach_pub.publish(Bool(data=True))
            self.detach_pulse = False

    # 操作意图：把当前任务、控制请求和脱离信号发给相关节点。
    def _publish_intent(self):
        command = OperatorCommand()
        command.header.stamp = rospy.Time.now()
        command.mode = self.mode
        command.enable_control = self.mode in (
            OperatorCommand.MODE_CEILING,
            OperatorCommand.MODE_WALL,
            OperatorCommand.MODE_INCLINE,
        )
        command.pilot_handover_request_time = getattr(self, 'pilot_handover_request_time', rospy.Time(0))
        command.source = "terminal"
        command.reason = "detach pending" if self.detaching else "terminal request"
        self.command_pub.publish(command)


    # 吸顶状态：保存吸顶阶段和反馈时间，供离顶与交回时检查。
    @serialized
    def _on_ceiling_status(self, message):
        self.ceiling_status, self.ceiling_status_at = message, rospy.Time.now()


    # 离顶交回确认：检查吸顶恢复状态是否允许操作者确认交回飞手。
    def _request_ceiling_handover(self, now):
        c = getattr(self, 'ceiling_status', None)
        fresh = lambda stamp, limit: stamp is not None and 0 <= (now-stamp).to_sec() <= limit
        if not (self.mode == OperatorCommand.MODE_CEILING and c is not None
                and c.state == CeilingAttachmentStatus.STATE_RECOVERY_HOVER
                and c.recovery_attitude_locked and c.recovery_ready and c.keep_ownership
                and c.odom_fresh and c.detach_height_ready
                and ((c.height_feedback_valid and c.height_reference_ready)
                     if c.height_source in ('px4_fused_hold_relative', 'optical_flow_laser_hold_relative') else c.baro_fresh and c.baro_reference_ready)
                and not c.fault_detected and not c.detach_failed
                and self.flight_connected and self.flight_armed and self.flight_mode == 'OFFBOARD'
                and fresh(self.flight_at, 1.5) and fresh(getattr(self, 'ceiling_status_at', None), .5)
                and fresh(c.header.stamp, .5) and c.recovery_lock_time.to_sec() > 0
                and c.recovery_lock_time <= c.header.stamp <= now and c.recovery_lock_time < now):
            return False
        safety = self._kill_report() if self.kill_guard_enabled else {'valid': True, 'active': False}
        if not safety['valid'] or safety['active']:
            rospy.logwarn('ceiling handover rejected: kill switch active or unavailable')
            return False
        if getattr(self, 'pilot_handover_request_time', rospy.Time(0)).to_sec() == 0:
            self.pilot_handover_request_time = now
            self._publish_intent()
            rospy.loginfo('ceiling handover confirmed; hold attitude until live POSCTL feedback')
        return True


    # 贴墙或斜面按钮：根据当前阶段，把一次按键解释为启动或脱离请求。
    def _on_wall_or_incline_toggle(self):
        now = rospy.Time.now()
        fresh = lambda stamp, limit: stamp is not None and 0 <= (now-stamp).to_sec() <= limit
        wall = self.wall_status
        if (not self.flight_connected or not self.flight_armed
                or not fresh(self.flight_at, 1.5) or wall is None
                or not fresh(self.wall_status_at, 0.5)
                or not fresh(wall.header.stamp, 0.5)):
            rospy.logwarn("CH12 ignored: FCU must be armed and flight/wall feedback fresh")
            return
        if (self.mode == OperatorCommand.MODE_STANDBY and not self.detaching
                and wall.state == WallPerchStatus.STATE_IDLE
                and not wall.keep_ownership):
            if not wall.odom_fresh:
                rospy.logwarn("CH12 wall rejected: wall odometry unavailable or stale")
                return
            command = self._selection_status()
            if command == "incline" and not wall.incline_ready:
                rospy.logwarn("CH12 incline rejected: incline is not ready")
                return
        elif (self.mode in (OperatorCommand.MODE_WALL, OperatorCommand.MODE_INCLINE)
                and self.flight_mode == "OFFBOARD"
                and wall.state == WallPerchStatus.STATE_WALL_HOLD
                and not self.detaching and not self.detach_pulse
                and not wall.detach_pending and not wall.fault_detected):
            command = "detach"
        else:
            rospy.loginfo(
                "CH12 ignored: operator_mode=%s wall_state=%s detaching=%s "
                "detach_pending=%s keep_ownership=%s fault_detected=%s reason=%s",
                self.mode, wall.state, self.detaching, wall.detach_pending,
                wall.keep_ownership, wall.fault_detected, wall.reason)
            return
        rospy.loginfo("CH12 requested %s through shared terminal/web operator", command)
        self._apply_command(String(data=command))


    # 吸附操作按钮：结合任务选择和飞控状态，将按键分给对应任务处理。
    def _on_attachment_toggle(self):
        now = rospy.Time.now()
        fresh = lambda stamp, limit: stamp is not None and 0 <= (now-stamp).to_sec() <= limit
        if not (self.flight_connected and self.flight_armed and fresh(self.flight_at, 1.5)):
            rospy.logwarn("CH12 ignored: FCU must be connected, armed and fresh")
            return
        if self.mode == OperatorCommand.MODE_STANDBY:
            selected = self._selection_status()
            if self.detaching or selected not in ATTACHMENT_MODES:
                return
            if selected in ("wall", "incline"):
                return self._on_wall_or_incline_toggle()
        elif self.mode in (OperatorCommand.MODE_WALL, OperatorCommand.MODE_INCLINE):
            return self._on_wall_or_incline_toggle()
        ceiling = getattr(self, 'ceiling_status', None)
        ceiling_fresh = (ceiling is not None and fresh(self.ceiling_status_at, .5)
                         and fresh(ceiling.header.stamp, .5))
        if self.mode == OperatorCommand.MODE_STANDBY and not self.detaching:
            if not (ceiling_fresh and ceiling.state == CeilingAttachmentStatus.STATE_NORMAL_FLIGHT
                    and not ceiling.keep_ownership and ceiling.odom_fresh):
                rospy.logwarn('CH12 ceiling start rejected: waiting for fresh idle ceiling feedback')
                return
            command = 'ceiling'
        elif (self.mode == OperatorCommand.MODE_CEILING and not self.detaching and not self.detach_pulse
              and self.flight_mode == 'OFFBOARD' and ceiling_fresh
              and ceiling.state == CeilingAttachmentStatus.STATE_SURFACE_HOLD
              and not ceiling.fault_detected and not ceiling.detach_failed):
            command = 'detach'
        else:
            return
        self._apply_command(String(data=command))


if __name__ == "__main__":
    rospy.init_node("terminal_operator_node")
    from px4_wall_ceiling_control.adapters.async_logging import install_ros_async_logging
    install_ros_async_logging(rospy)
    TerminalOperatorNode()
    rospy.spin()
