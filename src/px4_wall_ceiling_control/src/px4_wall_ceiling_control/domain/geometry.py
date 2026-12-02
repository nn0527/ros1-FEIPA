# 数值限幅：把输入限制到指定区间

import math

# 数值限幅：把输入限制到指定区间
def clamp(value, lower, upper):
    return max(lower, min(upper, value))


# 四元数相乘：把两个空间旋转合成一个
def quaternion_multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


# 四元数归一化：把有效四元数调整为单位长度
def quaternion_normalize(quaternion):
    norm = math.sqrt(sum(value * value for value in quaternion))
    if norm < 1.0e-9:
        return (0.0, 0.0, 0.0, 1.0)
    return tuple(value / norm for value in quaternion)


# 四元数共轭：取得表示反向旋转的分量组合
def quaternion_conjugate(quaternion):
    x, y, z, w = quaternion
    return (-x, -y, -z, w)


# 姿态夹角：计算两个姿态之间的最小旋转角
def quaternion_angle(a, b):

    a = quaternion_normalize(a)
    b = quaternion_normalize(b)
    dot = abs(sum(x * y for x, y in zip(a, b)))
    return 2.0 * math.acos(clamp(dot, 0.0, 1.0))


# 机体轴跟随：保留参考轴方向并跟随绕轴转动
def follow_rotation_about_body_z(reference, measured):

    reference = quaternion_normalize(reference)
    measured = quaternion_normalize(measured)
    relative = quaternion_multiply(quaternion_conjugate(reference), measured)
    twist_norm = math.hypot(relative[2], relative[3])
    if twist_norm < 1.0e-6:
        return None
    twist = (0.0, 0.0, relative[2] / twist_norm, relative[3] / twist_norm)
    return quaternion_normalize(quaternion_multiply(reference, twist))


# 姿态插值：在两个姿态间计算中间朝向
def quaternion_slerp(q0, q1, amount):
    q0 = quaternion_normalize(q0)
    q1 = quaternion_normalize(q1)
    dot = sum(a * b for a, b in zip(q0, q1))
    if dot < 0.0:
        q1 = tuple(-value for value in q1)
        dot = -dot
    dot = clamp(dot, -1.0, 1.0)
    amount = clamp(amount, 0.0, 1.0)
    if dot > 0.9995:
        return quaternion_normalize(
            tuple(a + amount * (b - a) for a, b in zip(q0, q1))
        )
    angle = math.acos(dot)
    sine = math.sin(angle)
    scale0 = math.sin((1.0 - amount) * angle) / sine
    scale1 = math.sin(amount * angle) / sine
    return tuple(scale0 * a + scale1 * b for a, b in zip(q0, q1))


# 欧拉角转换：从四元数取得横滚、俯仰和航向
def euler_from_quaternion(quaternion):
    x, y, z, w = quaternion
    roll = math.atan2(
        2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)
    )
    pitch = math.asin(clamp(2.0 * (w * y - z * x), -1.0, 1.0))
    yaw = math.atan2(
        2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)
    )
    return roll, pitch, yaw


# 参考姿态：根据航向和俯仰生成悬停与倾斜姿态
def hover_and_pitched_quaternions(yaw, pitch):
    q_hover = (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))
    q_pitch = (0.0, math.sin(pitch * 0.5), 0.0, math.cos(pitch * 0.5))
    return q_hover, quaternion_normalize(quaternion_multiply(q_hover, q_pitch))


# 平滑插值：让动作在开始和结束时变化更缓
def smoothstep5(value):
    value = clamp(value, 0.0, 1.0)
    return value ** 3 * (10.0 - 15.0 * value + 6.0 * value * value)


# 向量旋转：用四元数把向量转到目标方向
def rotate_vector(quaternion, vector):

    x, y, z, w = quaternion_normalize(quaternion)
    vx, vy, vz = vector
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + y * tz - z * ty,
        vy + w * ty + z * tx - x * tz,
        vz + w * tz + x * ty - y * tx,
    )
