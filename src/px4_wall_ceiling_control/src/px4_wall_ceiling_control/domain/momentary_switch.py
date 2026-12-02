# 三档选择器：将遥控通道稳定位置换成任务选择

import math


# 三档选择器：将遥控通道稳定位置换成任务选择
class ThreePositionSelector:
    # 选择器设置：按发射机方向确定档位对应动作
    def __init__(self, up_is_high=False):
        self.positions = ("incline", "wall", "ceiling") if up_is_high else ("ceiling", "wall", "incline")
        self.reset()

    # 选择器重置：清除档位候选和采样时间
    def reset(self):
        self.selected = self.candidate = None
        self.candidate_at = self.last_at = None

    # 档位更新：确认读数稳定后更新所选任务
    def update(self, pwm, now):
        if self.last_at is not None and not 0 <= now - self.last_at <= .25:
            self.reset()
        self.last_at = now
        position = None
        if pwm is not None:
            for index, (low, high) in enumerate(((800, 1200), (1350, 1650), (1800, 2200))):
                if low <= pwm <= high:
                    position = self.positions[index]
                    break
        if position != self.candidate:
            self.selected = None
            self.candidate, self.candidate_at = position, now
        elif position is not None and now - self.candidate_at >= .05:
            self.selected = position


# 瞬时开关：识别按钮按下并避免重复触发
class MomentarySwitch:
    # 开关设置：初始化计时和触发状态
    def __init__(self, debounce_s=0.05, timeout_s=0.5):
        self.debounce_s = debounce_s
        self.timeout_s = timeout_s
        self.reset()

    # 开关重置：清除当前按压状态与计时
    def reset(self):
        self.last_at = None
        self.candidate = None
        self.candidate_at = None
        self.armed = False

    # 触发更新：按反馈变化判断是否产生有效按压
    def update(self, pwm, now):
        if (pwm is None or not math.isfinite(pwm) or not 800 <= pwm <= 2200
                or not math.isfinite(now)):
            self.reset()
            return False
        if self.last_at is not None and not 0 <= now-self.last_at <= self.timeout_s:
            self.reset()
        self.last_at = now
        level = 'low' if pwm <= 1200 else 'high' if pwm >= 1800 else None
        if level != self.candidate:
            self.candidate, self.candidate_at = level, now
        if level is None or now-self.candidate_at < self.debounce_s:
            return False
        if level == 'low':
            self.armed = True
            return False
        trigger = self.armed
        self.armed = False
        return trigger
