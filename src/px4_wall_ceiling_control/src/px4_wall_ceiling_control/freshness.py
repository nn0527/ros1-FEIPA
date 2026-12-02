# 数据校验工具：供运行节点统一检查时间和距离

import math

import rospy


# 接收时效：判断回调收到消息后是否已超时
def is_fresh(received_at, timeout_s, now=None):
    if received_at is None:
        return False
    current = now if now is not None else rospy.Time.now()
    age = (current - received_at).to_sec()
    return 0.0 <= age <= timeout_s


# 回调接收时效：允许控制周期采用稍早的时钟值，再检查接收时间
def is_fresh_receipt(received_at, timeout_s, now=None):
    if received_at is None:
        return False
    current = now if now is not None else rospy.Time.now()
    if (current - received_at).to_sec() < 0.0:
        try:
            current = rospy.Time.now()
        except rospy.exceptions.ROSInitException:
            return False
    return is_fresh(received_at, timeout_s, current)


# 源时间戳：单独检查消息产生时间，处理过期和超出容差的未来时间
def is_fresh_source(stamp, timeout_s, now=None, future_tolerance_s=0.1):
    if stamp is None:
        return False
    try:
        source = stamp.to_sec()
        current = (now if now is not None else rospy.Time.now()).to_sec()
        timeout = float(timeout_s)
        future = float(future_tolerance_s)
        if not all(math.isfinite(v) for v in (source, current, timeout, future)):
            return False
        if source <= 0.0 or timeout < 0.0 or future < 0.0:
            return False
        if source > current:
            try:
                current = max(current, rospy.Time.now().to_sec())
            except rospy.exceptions.ROSInitException:
                pass
        age = current - source
        return math.isfinite(age) and -future <= age <= timeout
    except (AttributeError, TypeError, ValueError, OverflowError):
        return False


# 测距有效性：检查读数是否为有限值并在量程内
def is_valid_range(message):
    if message is None or not math.isfinite(message.range):
        return False
    if message.max_range > message.min_range:
        return message.min_range <= message.range <= message.max_range
    return message.range > 0.0


# 数值限幅：把输入限制在指定上下界之间
def clamp(value, lower, upper):
    return max(lower, min(upper, value))
