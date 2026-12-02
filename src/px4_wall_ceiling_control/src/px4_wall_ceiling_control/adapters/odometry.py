# 姿态分量模块：提供本文件中的适配方法。

import math

from px4_wall_ceiling_control.domain.geometry import rotate_vector


# 姿态分量：从里程计提取四元数的四个值
def quaternion_tuple(odometry):
    orientation = odometry.pose.pose.orientation
    return (
        orientation.x,
        orientation.y,
        orientation.z,
        orientation.w,
    )


# 里程计有效性：检查姿态、位置和速度是否有可计算的数值
def odometry_is_finite(odometry):
    if odometry is None:
        return False
    position = odometry.pose.pose.position
    linear = odometry.twist.twist.linear
    angular = odometry.twist.twist.angular
    quaternion = quaternion_tuple(odometry)
    values = (
        position.x,
        position.y,
        position.z,
        *quaternion,
        linear.x,
        linear.y,
        linear.z,
        angular.x,
        angular.y,
        angular.z,
    )
    return bool(
        all(math.isfinite(value) for value in values)
        and math.sqrt(sum(value * value for value in quaternion)) > 1.0e-6
    )


# 父坐标系速度：按消息约定把机体速度转到里程计父坐标系
def linear_velocity_parent_frame(odometry, twist_in_child_frame=True):

    linear = odometry.twist.twist.linear
    vector = (linear.x, linear.y, linear.z)
    if not twist_in_child_frame:
        return vector
    return rotate_vector(quaternion_tuple(odometry), vector)


# 水平与姿态反馈：只核对水平控制和姿态所需的字段
def odometry_attitude_horizontal_is_finite(odometry, twist_in_child_frame=True):
    if odometry is None:
        return False
    q = quaternion_tuple(odometry)
    a, v = odometry.twist.twist.angular, odometry.twist.twist.linear
    values = (*q, a.x, a.y, a.z, v.x, v.y)
    if twist_in_child_frame:
        values += (v.z,)
    return all(math.isfinite(x) for x in values) and abs(sum(x*x for x in q)-1.) <= .01


# 竖直速度：取世界坐标中的升降速度
def vertical_speed_enu_mps(odometry, twist_in_child_frame=True):
    return linear_velocity_parent_frame(odometry, twist_in_child_frame)[2]


# 起飞高度基准：用解锁前的地面高度计算相对高度
class TakeoffHeightReference:
    # 基准设置：初始化地面样本及其允许使用的时间
    def __init__(self, max_sample_age_s=0.5):
        self.max_sample_age_s = max_sample_age_s
        self.armed = None
        self.ground_sample = None
        self.ground_z = None

    # 解锁状态变化：在连接有效时捕获或重置地面高度
    def observe_state(self, connected, armed, now):
        if not connected:
            return
        if armed and self.armed is not True:
            sample = self.ground_sample
            self.ground_z = (sample[0] if sample and
                             0 <= now - sample[1] <= self.max_sample_age_s else None)
        elif not armed and self.armed is not False:
            self.ground_sample = None
            self.ground_z = None
        self.armed = bool(armed)

    # 地面读数：已确认未解锁时记录可用的竖直位置
    def observe_odom(self, z, now, confirmed_disarmed):
        if confirmed_disarmed and self.armed is False and math.isfinite(z):
            self.ground_sample = (z, now)

    # 相对地面高度：从当前高度减去有效地面高度
    def height(self, z):
        reference = self.ground_z if self.armed else (
            self.ground_sample[0] if self.ground_sample else None)
        return z - reference if reference is not None and math.isfinite(z) else None
