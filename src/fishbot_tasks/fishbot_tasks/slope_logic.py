"""坡道相关的纯计算：俯仰角、限速比例、溜车/卡住检测。

实车上坡是物理问题，软件能做的是三件事：
1. 按俯仰角提前压限速（给底盘留扭矩，别在坡中全速）；
2. 坡上给出低限速，避免 nav2 反复加速/急停；
3. 检测“给油门不走”（动力不足或卡住）并报出来，交给人或任务层处理。
"""

import math


def quat_to_pitch_deg(qx, qy, qz, qw):
    """四元数 → 俯仰角（度）。ROS 约定 x 前、y 左、z 上。"""
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < 1e-9:
        return 0.0
    qx, qy, qz, qw = (v / norm for v in (qx, qy, qz, qw))
    sinp = 2.0 * (qw * qy - qz * qx)
    sinp = max(-1.0, min(1.0, sinp))
    return math.degrees(math.asin(sinp))


def speed_scale(pitch_deg, start_deg=5.0, full_deg=15.0, min_scale=0.4):
    """坡度 → 限速比例（1.0 平路；越陡越慢，最低 min_scale）。"""
    pitch = abs(float(pitch_deg))
    if pitch <= start_deg:
        return 1.0
    if pitch >= full_deg:
        return float(min_scale)
    t = (pitch - start_deg) / (full_deg - start_deg)
    return 1.0 - (1.0 - min_scale) * t


def scale_to_percentage(scale):
    """0~1 比例 → nav2 SpeedLimit.percentage（整数 0~100，向下取整）。"""
    return max(0, min(100, int(round(100.0 * float(scale)))))


class StallDetector:
    """“坡上给动力却不走”的检测器。

    ``update`` 每次喂当前时间、指令线速度、里程计线速度、俯仰角；
    条件连续满足 ``hold`` 秒返回 True（只报一次，清楚条件后复位）。
    """

    def __init__(self, pitch_deg=8.0, min_cmd=0.05, max_odom=0.02,
                 hold=1.5, reset=0.5):
        self.pitch_deg = float(pitch_deg)
        self.min_cmd = float(min_cmd)
        self.max_odom = float(max_odom)
        self.hold = float(hold)
        self.reset = float(reset)
        self._since = None
        self._clear_since = None
        self._reported = False

    def update(self, now, cmd_speed, odom_speed, pitch_deg):
        active = (abs(pitch_deg) >= self.pitch_deg
                  and abs(cmd_speed) >= self.min_cmd
                  and abs(odom_speed) <= self.max_odom)
        if active:
            self._clear_since = None
            if self._since is None:
                self._since = now
            if (not self._reported) and (now - self._since) >= self.hold:
                self._reported = True
                return True
            return False
        self._since = None
        if self._reported:
            if self._clear_since is None:
                self._clear_since = now
            elif (now - self._clear_since) >= self.reset:
                self._reported = False
                self._clear_since = None
        return False

    @property
    def reported(self):
        return self._reported