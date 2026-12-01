#!/usr/bin/env python3
# 失联保护节点：检查吸顶时失去自动控制信号后的飞控设置。
import threading
import json
import rospy
from mavros_msgs.msg import State
from mavros_msgs.srv import VehicleInfoGet
from std_msgs.msg import Bool, String
from px4_wall_ceiling_control.adapters.ceiling_failsafe import CeilingFailsafeTransport, PARAMETERS
from px4_wall_ceiling_control.freshness import is_fresh_receipt, is_fresh_source

LINK_STATUS_TIMEOUT_S = 2.0


# 吸顶失联保护：在地面检查飞控失去自动控制信号后是否会按要求降落。
class CeilingFailsafeGuard:
    # 保护设置：连接飞控、准备发布核验结果，并启动后台参数检查。
    def __init__(self):
        self.lock = threading.RLock()
        self.state = self.received = None
        self.epoch = 0
        self.verified = False
        self.unverified_warning_only = bool(rospy.get_param('/flight_mode_manager_node/ceiling_failsafe_unverified_warning_only', False))
        self.readbacks = {}
        self.verified_at = None
        self.reason = '等待飞控连接，失联降落参数尚未核验'
        self.transport = CeilingFailsafeTransport('/mavros')
        self.ready = rospy.Publisher('/attachment/ceiling_failsafe_ready', Bool, queue_size=1)
        self.detail = rospy.Publisher('/attachment/ceiling_failsafe_reason', String, queue_size=1)
        self.status = rospy.Publisher('/attachment/ceiling_failsafe_status', String, queue_size=1)
        rospy.Subscriber('/mavros/state', State, self.on_state, queue_size=1)
        rospy.Timer(rospy.Duration(.2), self.publish)
        threading.Thread(target=self.audit_loop, daemon=True).start()

    # 连接检查：确认飞控仍然在线且状态消息没有过期。
    def connected(self):
        now = rospy.Time.now()
        return bool(self.state is not None and self.state.connected
            and is_fresh_receipt(self.received, LINK_STATUS_TIMEOUT_S, now)
            and is_fresh_source(self.state.header.stamp, LINK_STATUS_TIMEOUT_S, now, future_tolerance_s=0.))

    # 飞控状态：记录连接和解锁状态，连接发生变化时更新本轮核验记录。
    def on_state(self, message):
        with self.lock:
            if not self.connected() or not message.connected:
                self.epoch += 1
                self.verified = False
                self.verified_at = None
                self.reason = '飞控连接变化，失联降落参数需要重新核验'
            self.state, self.received = message, rospy.Time.now()

    # 核验结果：把失联保护是否就绪、原因和各参数的读回结果发出去。
    def publish(self, _event):
        with self.lock:
            if not self.connected():
                self.verified = False
                self.verified_at = None
                self.epoch += 1
                self.reason = '飞控断连，失联降落参数未核验；禁止新的顶吸接管'
            self.ready.publish(Bool(data=self.verified and self.connected()))
            self.detail.publish(String(data=self.reason))
            entries = {}
            for name, (_, expected) in PARAMETERS.items():
                item = dict(getattr(self, 'readbacks', {}).get(name, {}))
                item['expected'] = expected
                entries[name] = item
            payload = {'verified': bool(self.verified and self.connected()),
                       'unverified_warning_only': bool(getattr(self, 'unverified_warning_only', False)),
                       'connected': bool(self.connected()),
                       'armed': bool(self.state.armed) if self.state is not None else None,
                       'verified_at': getattr(self, 'verified_at', None),
                       'reason': self.reason, 'parameters': entries}
            self.status.publish(String(data=json.dumps(payload, ensure_ascii=False, allow_nan=False)))

    # 参数读回记录：把读到的设置和支持情况记到对应的连接轮次。
    def record_readback(self, name, value, epoch, supported=True):
        with self.lock:
            if self.epoch != epoch:
                return
            if not hasattr(self, 'readbacks'):
                self.readbacks = {}
            self.readbacks[name] = {'actual': value, 'supported': supported,
                                    'read_at': rospy.Time.now().to_sec()}

    # 固件版本：查询飞控版本，判断是否需要检查旧版固件才有的参数。
    def modern_px4(self):
        rospy.wait_for_service('/mavros/vehicle_info_get', timeout=1.)
        response = rospy.ServiceProxy('/mavros/vehicle_info_get', VehicleInfoGet)(
            self.transport.target_system, self.transport.target_component, False)
        for vehicle in response.vehicles if response.success else ():
            if (vehicle.sysid == self.transport.target_system and vehicle.compid == self.transport.target_component
                    and vehicle.autopilot == 12 and vehicle.available_info & 2):
                major, minor = (vehicle.flight_sw_version >> 24) & 255, (vehicle.flight_sw_version >> 16) & 255
                return (major, minor) >= (1, 14)
        return False

    # 地面参数检查：在飞控连接且未解锁时核对失联保护设置，有差异就写入并重新读回。
    def audit_loop(self):
        rate = rospy.Rate(.2)
        while not rospy.is_shutdown():
            try:
                with self.lock:
                    eligible = self.connected() and not self.state.armed and not self.verified
                    epoch = self.epoch
                if eligible:
                    for name, (_, required) in PARAMETERS.items():
                        try:
                            actual = self.transport._exchange(name)
                        except RuntimeError:
                            if name == 'COM_OBL_ACT' and self.modern_px4():
                                self.record_readback(name, None, epoch, supported=False)
                                continue
                            raise
                        self.record_readback(name, actual, epoch)
                        if abs(actual-required) > 1e-6:
                            with self.lock:
                                if not self.connected() or self.state.armed or self.epoch != epoch:
                                    raise RuntimeError('飞控状态改变，取消地面参数设置')
                                self.transport._publish(name, required)
                            actual = self.transport._exchange(name)
                            self.record_readback(name, actual, epoch)
                            if abs(actual-required) > 1e-6:
                                raise RuntimeError(name + ' readback mismatch')
                    with self.lock:
                        if self.connected() and not self.state.armed and self.epoch == epoch:
                            self.verified = True
                            self.verified_at = rospy.Time.now().to_sec()
                            self.reason = '已核验：Offboard失联自动降落；COM_OBL_RC_ACT=4，COM_OF_LOSS_T=2.0s'
            except Exception as error:
                with self.lock:
                    self.verified = False
                    self.reason = '失联降落参数核验失败：' + str(error)
                rospy.logwarn_throttle(5., self.reason)
            rate.sleep()


if __name__ == '__main__':
    rospy.init_node('ceiling_failsafe_guard_node')
    CeilingFailsafeGuard()
    rospy.spin()
