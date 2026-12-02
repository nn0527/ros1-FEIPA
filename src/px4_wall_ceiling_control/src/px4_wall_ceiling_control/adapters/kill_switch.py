# 急停通道配置模块：提供本文件中的适配方法。
import json
import math
from px4_wall_ceiling_control.freshness import is_fresh_receipt


# 急停通道配置：根据飞控参数识别急停输入
class KillSwitchConfig:
    # 配置准备：保存通道索引、端点和方向等信息
    def __init__(self, channel, threshold=0.75, minimum=1000, maximum=2000, reverse=1):
        self.channel = int(channel)
        self.threshold, self.minimum, self.maximum, self.reverse = threshold, minimum, maximum, reverse
        if not 0 <= self.channel <= 18 or not all(math.isfinite(v) for v in (threshold, minimum, maximum, reverse)):
            raise ValueError("invalid kill-switch calibration")
        if abs(threshold) > 1 or maximum <= minimum or reverse not in (-1, 1):
            raise ValueError("invalid kill-switch calibration")

    # 急停报告：根据遥控读数判断急停是否触发
    def report(self, channels, fresh):
        value = {"valid": self.channel == 0, "active": False, "channel": self.channel}
        if self.channel == 0:
            return value
        if not fresh or len(channels) < self.channel:
            return value
        raw = channels[self.channel - 1]
        if not self.minimum - 100 <= raw <= self.maximum + 100:
            return value
        fraction = max(0.0, min(1.0, (raw - self.minimum) / (self.maximum - self.minimum)))
        if self.reverse < 0:
            fraction = 1 - fraction
        value.update(valid=True, active=(fraction > self.threshold if self.threshold >= 0 else fraction < -self.threshold))
        return value


# 急停守卫：订阅急停状态，供节点执行独立检查
def install_kill_guard(node, rospy, String):
    node.kill_guard_enabled = bool(rospy.get_param("~kill_guard_enabled", False))
    node.kill_status, node.kill_status_at = None, None
    # 急停消息：读取并保存最新状态与接收时间
    def receive(message):
        try:
            value = json.loads(message.data)
            node.kill_status = value if isinstance(value, dict) else None
            node.kill_status_at = rospy.Time.now()
        except (ValueError, TypeError):
            node.kill_status = None
    if node.kill_guard_enabled:
        node.kill_subscription = rospy.Subscriber("/attachment/kill_switch", String, receive, queue_size=1)


# 输出许可：检查是否有有效且未触发的急停反馈
def kill_clear(node, now):
    if not getattr(node, "kill_guard_enabled", False):
        return True
    at, status = node.kill_status_at, node.kill_status
    return bool(is_fresh_receipt(at, 0.35, now) and
                status and status.get("valid") is True and status.get("active") is False)
