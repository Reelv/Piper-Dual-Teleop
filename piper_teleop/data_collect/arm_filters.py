#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
arm_filters.py
==============
遥操作关节角度滤波库，支持以下滤波器：

  1. EMAFilter          — 指数移动平均，零额外依赖，延迟最低
  2. ButterworthFilter  — 二阶 IIR 低通，频率截止清晰
  3. KalmanFilter       — 标量卡尔曼，自适应噪声估计，最平滑
  4. DeadbandFilter     — 死区过滤，抑制微小抖动
  5. AccelLimiter       — 加速度限幅，防止速度突变冲击机械臂
  6. FilterChain        — 串联任意多个滤波器，统一接口

用法示例（主文件）：
    from arm_filters import EMAFilter, AccelLimiter, DeadbandFilter, FilterChain

    chain = FilterChain([
        DeadbandFilter(dof=7, threshold_deg=0.5),
        EMAFilter(dof=7, alpha=0.15),
        AccelLimiter(dof=7, max_acc_rad_s2=[3,3,3,5,5,5,5], dt=0.01),
    ])

    filtered = chain.update(raw_angles)
"""

from __future__ import annotations
import numpy as np
from abc import ABC, abstractmethod
from typing import List, Optional, Sequence

# ────────────────────────────────────────────────────────────
# 基类
# ────────────────────────────────────────────────────────────

class BaseFilter(ABC):
    """所有滤波器共同接口。"""

    def __init__(self, dof: int):
        self.dof = dof

    @abstractmethod
    def update(self, values: Sequence[float]) -> List[float]:
        """输入原始角度列表（度），返回滤波后列表（度）。"""

    def reset(self):
        """重置内部状态（子类可选实现）。"""


# ────────────────────────────────────────────────────────────
# 1. EMA 指数移动平均
# ────────────────────────────────────────────────────────────

class EMAFilter(BaseFilter):
    """
    指数移动平均 (Exponential Moving Average)。

    参数
    ----
    dof   : 自由度数量（通道数）
    alpha : 平滑因子，范围 (0, 1)
            越小越平滑（延迟越大），越大越跟随（噪声越多）
            推荐范围：0.08 ~ 0.25
    """

    def __init__(self, dof: int = 7, alpha: float = 0.15):
        super().__init__(dof)
        assert 0 < alpha <= 1, "alpha 必须在 (0, 1] 之间"
        self.alpha = alpha
        self._state: Optional[np.ndarray] = None

    def reset(self):
        self._state = None

    def update(self, values: Sequence[float]) -> List[float]:
        x = np.array(values, dtype=np.float64)
        if self._state is None:
            self._state = x.copy()
        else:
            self._state = self.alpha * x + (1.0 - self.alpha) * self._state
        return self._state.tolist()


# ────────────────────────────────────────────────────────────
# 2. Butterworth 低通滤波器
# ────────────────────────────────────────────────────────────

class ButterworthFilter(BaseFilter):
    """
    二阶 Butterworth IIR 低通滤波器（在线，每帧输入一个样本）。

    参数
    ----
    dof        : 自由度数量
    cutoff_hz  : 截止频率（Hz），推荐 3~8 Hz
    sample_hz  : 采样频率（Hz），与 read_loop hz 保持一致
    order      : 滤波器阶数，默认 2

    注意：需要 scipy（pip install scipy）
    """

    def __init__(self, dof: int = 7, cutoff_hz: float = 5.0,
                 sample_hz: float = 100.0, order: int = 2):
        super().__init__(dof)
        from scipy.signal import butter, lfilter_zi
        nyq = sample_hz / 2.0
        assert cutoff_hz < nyq, f"截止频率必须小于奈奎斯特频率 {nyq} Hz"
        self.b, self.a = butter(order, cutoff_hz / nyq, btype='low')
        # 每个通道独立维护滤波器状态
        zi_single = lfilter_zi(self.b, self.a)  # shape: (max(len(b),len(a))-1,)
        self._zi = [zi_single.copy() for _ in range(dof)]
        self._initialized = [False] * dof
        self._init_vals = np.zeros(dof)

    def reset(self):
        from scipy.signal import lfilter_zi
        zi_single = lfilter_zi(self.b, self.a)
        self._zi = [zi_single.copy() for _ in range(self.dof)]
        self._initialized = [False] * self.dof

    def update(self, values: Sequence[float]) -> List[float]:
        from scipy.signal import lfilter
        x = np.array(values, dtype=np.float64)
        out = np.zeros(self.dof)
        for i in range(self.dof):
            # 第一次用初值稳定 zi，避免阶跃响应
            if not self._initialized[i]:
                self._zi[i] *= x[i]
                self._initialized[i] = True
            filtered, self._zi[i] = lfilter(self.b, self.a, [x[i]], zi=self._zi[i])
            out[i] = filtered[0]
        return out.tolist()


# ────────────────────────────────────────────────────────────
# 3. 卡尔曼滤波器（各通道独立标量卡尔曼）
# ────────────────────────────────────────────────────────────

class KalmanFilter(BaseFilter):
    """
    标量卡尔曼滤波器，每个通道独立运行。

    状态方程：x_k = x_{k-1} + w,  w ~ N(0, Q)
    观测方程：z_k = x_k + v,       v ~ N(0, R)

    参数
    ----
    dof : 自由度数量
    Q   : 过程噪声方差，越大跟随越快（推荐 0.01 ~ 1.0）
    R   : 观测噪声方差，越大越平滑（推荐 0.1 ~ 10.0）

    调参经验：
      - 抖动很大 → 增大 R（相信模型多于观测）
      - 响应太慢 → 增大 Q（相信观测多于预测）
      - 典型值: Q=0.1, R=2.0
    """

    def __init__(self, dof: int = 7, Q: float = 0.1, R: float = 2.0):
        super().__init__(dof)
        self.Q = Q
        self.R = R
        self._x = np.zeros(dof)       # 状态估计
        self._P = np.ones(dof) * R    # 估计误差协方差
        self._initialized = False

    def reset(self):
        self._x = np.zeros(self.dof)
        self._P = np.ones(self.dof) * self.R
        self._initialized = False

    def update(self, values: Sequence[float]) -> List[float]:
        z = np.array(values, dtype=np.float64)
        if not self._initialized:
            self._x = z.copy()
            self._initialized = True
            return z.tolist()

        # 预测步
        P_pred = self._P + self.Q

        # 更新步
        K = P_pred / (P_pred + self.R)          # 卡尔曼增益
        self._x = self._x + K * (z - self._x)
        self._P = (1.0 - K) * P_pred

        return self._x.tolist()


# ────────────────────────────────────────────────────────────
# 4. 死区滤波（不改变单位，输入输出均为度）
# ────────────────────────────────────────────────────────────

class DeadbandFilter(BaseFilter):
    """
    死区滤波：变化量小于阈值时保持上一次输出不变。

    参数
    ----
    dof           : 自由度数量
    threshold_deg : 死区阈值（度），推荐 0.3 ~ 1.0
                    可以是标量（所有通道相同）或长度为 dof 的列表
    """

    def __init__(self, dof: int = 7,
                 threshold_deg: float | List[float] = 0.5):
        super().__init__(dof)
        if np.isscalar(threshold_deg):
            self._thresh = np.full(dof, threshold_deg, dtype=np.float64)
        else:
            self._thresh = np.array(threshold_deg, dtype=np.float64)
        self._last: Optional[np.ndarray] = None

    def reset(self):
        self._last = None

    def update(self, values: Sequence[float]) -> List[float]:
        x = np.array(values, dtype=np.float64)
        if self._last is None:
            self._last = x.copy()
            return x.tolist()
        delta = np.abs(x - self._last)
        # 仅在超过死区时更新
        mask = delta > self._thresh
        self._last[mask] = x[mask]
        return self._last.tolist()


# ────────────────────────────────────────────────────────────
# 5. 加速度限幅器（作用于度或弧度均可，单位需统一）
# ────────────────────────────────────────────────────────────

class AccelLimiter(BaseFilter):
    """
    加速度限幅：限制每帧速度变化量，防止速度突变冲击机械臂。

    工作在「度」空间（与 ServoReader 输出保持一致）。
    如果需要在弧度空间工作，把 max_acc_deg_s2 换算成弧度即可。

    参数
    ----
    dof              : 自由度数量
    max_acc_deg_s2   : 各通道最大加速度（度/s²）
                       标量或长度为 dof 的列表
                       推荐值：近端关节 100~200 °/s²，远端 200~400 °/s²
    max_vel_deg_s    : 各通道最大速度（度/s），同上
                       推荐值：60~120 °/s
    dt               : 控制周期（秒），与主循环 sleep 保持一致
    """

    def __init__(self, dof: int = 7,
                 max_acc_deg_s2: float | List[float] = 150.0,
                 max_vel_deg_s:  float | List[float] = 90.0,
                 dt: float = 0.01):
        super().__init__(dof)
        self.dt = dt

        def _broadcast(val, n):
            return np.full(n, val, dtype=np.float64) if np.isscalar(val) \
                   else np.array(val, dtype=np.float64)

        self._max_acc = _broadcast(max_acc_deg_s2, dof)
        self._max_vel = _broadcast(max_vel_deg_s,  dof)

        self._last_pos: Optional[np.ndarray] = None
        self._last_vel = np.zeros(dof, dtype=np.float64)

    def reset(self):
        self._last_pos = None
        self._last_vel = np.zeros(self.dof, dtype=np.float64)

    def update(self, values: Sequence[float]) -> List[float]:
        desired = np.array(values, dtype=np.float64)
        dt = self.dt

        if self._last_pos is None:
            self._last_pos = desired.copy()
            return desired.tolist()

        # 期望速度
        desired_vel = (desired - self._last_pos) / dt
        desired_vel = np.clip(desired_vel, -self._max_vel, self._max_vel)

        # 加速度限制：速度变化量 ≤ max_acc * dt
        max_dv = self._max_acc * dt
        dv = np.clip(desired_vel - self._last_vel, -max_dv, max_dv)
        cmd_vel = self._last_vel + dv

        # 积分得新位置
        cmd_pos = self._last_pos + cmd_vel * dt

        self._last_vel[:] = cmd_vel
        self._last_pos[:] = cmd_pos

        return cmd_pos.tolist()


# ────────────────────────────────────────────────────────────
# 6. FilterChain — 串联组合
# ────────────────────────────────────────────────────────────

class FilterChain(BaseFilter):
    """
    将多个滤波器串联，按顺序依次处理。

    示例
    ----
    chain = FilterChain([
        DeadbandFilter(dof=7, threshold_deg=0.5),
        EMAFilter(dof=7, alpha=0.15),
        AccelLimiter(dof=7, max_acc_deg_s2=150, dt=0.01),
    ])
    filtered = chain.update(raw_angles)
    """

    def __init__(self, filters: List[BaseFilter]):
        assert filters, "至少需要一个滤波器"
        super().__init__(filters[0].dof)
        self.filters = filters

    def reset(self):
        for f in self.filters:
            f.reset()

    def update(self, values: Sequence[float]) -> List[float]:
        out = list(values)
        for f in self.filters:
            out = f.update(out)
        return out