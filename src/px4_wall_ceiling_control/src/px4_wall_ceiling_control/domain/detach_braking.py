# 贝塞尔曲线：计算轨迹给定进度上的值
import math

from .geometry import (clamp, quaternion_conjugate, quaternion_multiply,
                       quaternion_normalize, rotate_vector)


# 贝塞尔曲线：计算轨迹给定进度上的值
def _bezier(points, u):
    values = list(points)
    while len(values) > 1:
        values = [(1. - u) * a + u * b for a, b in zip(values, values[1:])]
    return values[0]


# 轨迹求导：计算控制点对应的变化率
def _derivative(points, duration):
    return [(len(points)-1) * (b-a) / duration for a, b in zip(points, points[1:])]


# 边界检查：判断曲线是否落在允许范围内
def _bounded(points, low, high, depth=12):
    eps = 1.e-9
    if min(points) >= low-eps and max(points) <= high+eps:
        return True
    if points[0] < low-eps or points[0] > high+eps or points[-1] < low-eps or points[-1] > high+eps:
        return False
    if depth == 0:
        return False
    left, right, row = [points[0]], [points[-1]], list(points)
    while len(row) > 1:
        row = [(a+b)*.5 for a, b in zip(row, row[1:])]
        left.append(row[0]); right.append(row[-1])
    return (_bounded(left, low, high, depth-1)
            and _bounded(list(reversed(right)), low, high, depth-1))


# 五次轨迹段：表示一段平滑的离墙转动
class QuinticSegment:
    # 轨迹段设置：按起止条件构造轨迹
    def __init__(self, p, v, a, goal, duration, end_rate=0., end_accel=0.):
        if not all(math.isfinite(x) for x in (p, v, a, goal, duration, end_rate, end_accel)) or duration <= 0.:
            raise ValueError('invalid quintic boundary')
        self.duration = duration
        self.points = (p, p+v*duration/5., p+2.*v*duration/5.+a*duration**2/20.,
                       goal-2.*end_rate*duration/5.+end_accel*duration**2/20.,
                       goal-end_rate*duration/5., goal)
        self.velocities = _derivative(self.points, duration)
        self.accelerations = _derivative(self.velocities, duration)

    # 轨迹采样：计算给定时刻的角度和转动状态
    def evaluate(self, t):
        u = clamp(t/self.duration, 0., 1.)
        return tuple(_bezier(c, u) for c in (self.points, self.velocities, self.accelerations))

    # 轨迹限值：核对本段是否满足运动边界
    def within_bounds(self, position_min, position_max, max_rate, max_accel):
        return (_bounded(self.points, position_min, position_max)
                and _bounded(self.velocities, -max_rate, max_rate)
                and _bounded(self.accelerations, -max_accel, max_accel))


# 制动轨迹：分步推进离墙转动并按要求减速
class BrakingTrajectory:
    # 规划器设置：初始化轨迹、目标和限幅参数
    def __init__(self, angle, rate=0., accel=0., max_angle=math.pi/2.,
                 max_rate=math.radians(56.25), max_accel=math.radians(180.),
                 min_duration=.4, max_duration=3., replan_interval=.10):
        values = (angle, rate, accel, max_angle, max_rate, max_accel,
                  min_duration, max_duration, replan_interval)
        if (not all(math.isfinite(x) for x in values) or not 0. <= angle <= max_angle
                or min(max_angle, max_rate, max_accel, min_duration, replan_interval) <= 0.
                or max_duration < min_duration or abs(rate) > max_rate+1.e-9
                or abs(accel) > max_accel+1.e-9):
            raise ValueError('invalid braking trajectory state or limits')
        self.angle, self.rate, self.accel = angle, rate, accel
        self.max_angle, self.max_rate, self.max_accel = max_angle, max_rate, max_accel
        self.min_duration, self.max_duration = min_duration, max_duration
        self.replan_interval = replan_interval
        self.segment = None
        self.elapsed = self.since_replan = 0.
        self.duration = 0.
        self.goal = angle
        self.done = False
        self.replan_count = 0
        self.replan_rejected = False
        self.capture = False

    # 轨迹规划：根据当前状态和目标生成下一段
    def _plan(self, goal):
        duration = self.min_duration
        while True:
            segment = QuinticSegment(self.angle, self.rate, self.accel, goal, duration)
            if segment.within_bounds(0., self.max_angle, self.max_rate, self.max_accel):
                self.segment, self.duration, self.goal = segment, duration, goal
                self.elapsed = self.since_replan = 0.
                self.replan_count += 1
                self.replan_rejected = False
                self.capture = False
                return True
            if duration >= self.max_duration:
                self.replan_rejected = True
                return False
            duration = min(self.max_duration, duration*1.12)

    # 加速度衔接：先处理现有加速度再继续规划
    def _capture_acceleration(self, goal):
        if abs(self.accel) < 1.e-8:
            return False
        duration = .05
        while duration >= .001:
            endpoint = self.angle+self.rate*duration+self.accel*duration**2/3.
            velocity = self.rate+self.accel*duration*.5
            segment = QuinticSegment(self.angle, self.rate, self.accel, endpoint,
                                      duration, end_rate=velocity)
            if segment.within_bounds(0., self.max_angle, self.max_rate, self.max_accel):
                continuation = BrakingTrajectory(endpoint, velocity, 0., self.max_angle,
                    self.max_rate, self.max_accel, self.min_duration, self.max_duration, self.replan_interval)
                if continuation._plan(goal):
                    self.segment, self.duration = segment, duration
                    self.elapsed = self.since_replan = 0.
                    self.capture = True
                    self.replan_rejected = False
                    return True
            duration *= .5
        return False

    # 轨迹推进：按指定时间步更新角度、速度和加速度
    def step(self, dt, goal):
        if not all(math.isfinite(x) for x in (dt, goal)) or dt < 0.:
            raise ValueError('invalid braking step')
        if dt == 0.:
            return self.angle
        dt = min(dt, .05)
        goal = clamp(goal, 0., self.max_angle)
        tolerance = 1.e-8 if self.elapsed >= self.duration else math.radians(.25)
        changed = abs(goal-self.goal) > tolerance or (goal == 0. and self.goal != 0.)
        capture_finished = self.capture and self.elapsed >= self.duration
        if (self.segment is None or capture_finished
                or (not self.capture and changed and self.since_replan+1.e-9 >= self.replan_interval)):
            if not self._plan(goal) and (self.segment is None or capture_finished):
                if capture_finished or not self._capture_acceleration(goal):
                    raise RuntimeError('no bounded braking splice')
        consumed = min(dt, max(0., self.duration-self.elapsed))
        self.elapsed = min(self.duration, self.elapsed+consumed)
        self.since_replan += consumed
        self.angle, self.rate, self.accel = self.segment.evaluate(self.elapsed)
        self.done = bool(not self.capture and self.elapsed >= self.duration and self.goal == 0. and goal == 0.)
        if self.capture and dt-consumed > 1.e-10:
            return self.step(dt-consumed, goal)
        return self.angle


# 允许角速度：依据剩余角度和制动能力计算速度上限
def allowed_rate(remaining, decel, delay, margin, max_rate):
    if (not all(math.isfinite(x) for x in (remaining, decel, delay, margin, max_rate))
            or decel <= 0. or min(delay, margin, max_rate) < 0.):
        raise ValueError('invalid stopping envelope')
    distance = max(0., remaining-margin)
    return min(max_rate, max(0., math.sqrt((decel*delay)**2+2.*decel*distance)-decel*delay))


# 制动目标：根据剩余转角和实际速度确定减速目标
def braking_goal(remaining, closing_rate, allowed, attitude_gain, rate_damping, max_lead, max_angle):
    if (not all(math.isfinite(x) for x in (remaining, closing_rate, allowed, attitude_gain,
                                         rate_damping, max_lead, max_angle))
            or attitude_gain <= 0. or min(allowed, rate_damping, max_lead, max_angle) < 0.):
        raise ValueError('invalid braking goal')
    lead = clamp((allowed-rate_damping*(closing_rate-allowed))/attitude_gain, -max_lead, max_lead)
    return clamp(remaining-lead, 0., max_angle)


# 回平转轴：把离墙姿态转换成绕参考轴的转角
class ReturnAxis:
    # 转轴设置：用起止姿态建立回平参考
    def __init__(self, hover, seed):
        self.hover = quaternion_normalize(hover)
        q = self._relative(seed)
        norm = math.sqrt(sum(x*x for x in q[:3]))
        self.axis = tuple(x/norm for x in q[:3]) if norm > 1.e-8 else (0., 1., 0.)

    # 相对旋转：求出相对参考姿态的转动
    def _relative(self, q):
        relative = quaternion_multiply(quaternion_conjugate(self.hover), quaternion_normalize(q))
        return tuple(-x for x in relative) if relative[3] < 0. else relative

    # 回平角度：算出指定姿态在回平轴上的转角
    def angle(self, q):
        relative = self._relative(q)
        return 2.*math.atan2(sum(x*y for x, y in zip(relative[:3], self.axis)), relative[3])

    # 回平姿态：从指定转角重建姿态四元数
    def quaternion(self, angle):
        return quaternion_normalize(quaternion_multiply(self.hover,
            tuple(x*math.sin(angle*.5) for x in self.axis)+(math.cos(angle*.5),)))

    # 靠近目标的速度：从机身转速算出回平轴上的角速度
    def closing_rate(self, q, body_rate):
        relative = self._relative(q)
        derivative = tuple(.5*x for x in quaternion_multiply(relative, tuple(body_rate)+(0.,)))
        s = sum(x*y for x, y in zip(relative[:3], self.axis))
        ds = sum(x*y for x, y in zip(derivative[:3], self.axis))
        norm = relative[3]**2+s*s
        if norm < 1.e-8:
            raise ValueError('singular return axis')
        return -2.*(relative[3]*ds-s*derivative[3])/norm
