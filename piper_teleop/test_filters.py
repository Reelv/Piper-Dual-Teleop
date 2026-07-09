#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
test_filters.py
===============
离线测试 arm_filters.py 中所有滤波器。

不需要连接任何硬件，用模拟信号（正弦 + 高斯噪声）验证：
  - 滤波效果（噪声抑制比）
  - 延迟（相位差）
  - 加速度限幅是否生效

运行方式：
    python test_filters.py

依赖：
    pip install numpy scipy matplotlib
"""

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
from matplotlib import font_manager

# ─── 将 arm_filters.py 所在目录加入路径（同目录时可省略） ───
import sys, os
sys.path.insert(0, os.path.dirname(__file__))

from arm_filters import (
    EMAFilter,
    ButterworthFilter,
    KalmanFilter,
    DeadbandFilter,
    AccelLimiter,
    FilterChain,
)


def _setup_cjk_font():
    """为 matplotlib 配置可用的中文字体，避免 Glyph missing 警告。"""
    candidates = [
        "Noto Sans CJK SC",
        "Noto Sans CJK JP",
        "WenQuanYi Micro Hei",
        "Microsoft YaHei",
        "SimHei",
        "PingFang SC",
    ]
    available = {f.name for f in font_manager.fontManager.ttflist}
    for name in candidates:
        if name in available:
            plt.rcParams["font.sans-serif"] = [name]
            break
    # 负号正常显示
    plt.rcParams["axes.unicode_minus"] = False


_setup_cjk_font()

# ════════════════════════════════════════════════════════════
# 参数
# ════════════════════════════════════════════════════════════
SAMPLE_HZ   = 100           # Hz，与主控循环一致
DURATION_S  = 5.0           # 仿真时长（秒）
DOF         = 7             # 关节数
SIGNAL_FREQ = 0.5           # 主信号频率（Hz）
NOISE_STD   = 2.0           # 高斯噪声标准差（度）
STEP_TIME   = 2.5           # 阶跃时刻（秒），测试加速度限幅
STEP_AMP    = 30.0          # 阶跃幅值（度）
DT          = 1.0 / SAMPLE_HZ


# ════════════════════════════════════════════════════════════
# 生成测试信号（只测第 0 通道，其他通道同步缩放）
# ════════════════════════════════════════════════════════════
def make_signal(n_samples: int) -> np.ndarray:
    """返回 shape=(n_samples, DOF) 的带噪信号（度）。"""
    t = np.linspace(0, DURATION_S, n_samples)
    clean = 20.0 * np.sin(2 * np.pi * SIGNAL_FREQ * t)   # 正弦，±20°

    # 在 STEP_TIME 插入阶跃，测加速度限幅
    step = np.where(t >= STEP_TIME, STEP_AMP, 0.0)
    clean += step

    noise = np.random.normal(0, NOISE_STD, size=(n_samples, DOF))
    signal = np.tile(clean[:, None], (1, DOF)) + noise
    return signal, t


# ════════════════════════════════════════════════════════════
# 运行各滤波器
# ════════════════════════════════════════════════════════════
def run_filter(filt, signal: np.ndarray) -> np.ndarray:
    filt.reset()
    out = []
    for row in signal:
        out.append(filt.update(row.tolist()))
    return np.array(out)


def compute_metrics(noisy, filtered, clean):
    """返回 (噪声抑制比 dB, RMS误差)，只看第 0 通道。"""
    noise_power_in  = np.var(noisy[:, 0] - clean)
    noise_power_out = np.var(filtered[:, 0] - clean)
    snr_improvement = 10 * np.log10(noise_power_in / (noise_power_out + 1e-12))
    rmse = np.sqrt(np.mean((filtered[:, 0] - clean) ** 2))
    return snr_improvement, rmse


# ════════════════════════════════════════════════════════════
# 绘图
# ════════════════════════════════════════════════════════════
def plot_results(t, clean, noisy, results: dict):
    """
    results: {label: filtered_array}
    """
    n_filters = len(results)
    fig = plt.figure(figsize=(14, 4 + 3 * n_filters))
    gs  = gridspec.GridSpec(n_filters + 1, 2, figure=fig,
                            hspace=0.45, wspace=0.35)

    # ── 顶行：原始信号 ──
    ax_raw = fig.add_subplot(gs[0, :])
    ax_raw.plot(t, noisy[:, 0], color='gray', alpha=0.5, linewidth=0.8, label='含噪输入')
    ax_raw.plot(t, clean, 'k--', linewidth=1.5, label='理想信号')
    ax_raw.set_title('原始带噪信号 vs 理想信号（第 0 通道）', fontsize=11)
    ax_raw.set_ylabel('角度 (°)')
    ax_raw.legend(loc='upper right', fontsize=8)
    ax_raw.grid(True, alpha=0.3)

    colors = plt.cm.tab10.colors

    for idx, (label, filtered) in enumerate(results.items()):
        snr, rmse = compute_metrics(noisy, filtered, clean)
        row = idx + 1

        # 左图：时域
        ax_t = fig.add_subplot(gs[row, 0])
        ax_t.plot(t, noisy[:, 0], color='gray', alpha=0.35, linewidth=0.7)
        ax_t.plot(t, clean, 'k--', linewidth=1.2, alpha=0.6)
        ax_t.plot(t, filtered[:, 0], color=colors[idx], linewidth=1.5, label=label)
        ax_t.set_title(f'{label}  |  噪声抑制 {snr:.1f} dB  |  RMSE {rmse:.2f}°',
                       fontsize=9)
        ax_t.set_ylabel('角度 (°)')
        ax_t.set_xlabel('时间 (s)')
        ax_t.legend(fontsize=8)
        ax_t.grid(True, alpha=0.3)

        # 右图：速度（差分，观察加速度限幅效果）
        vel_noisy    = np.diff(noisy[:, 0]) / DT
        vel_filtered = np.diff(filtered[:, 0]) / DT
        ax_v = fig.add_subplot(gs[row, 1])
        ax_v.plot(t[1:], vel_noisy,    color='gray', alpha=0.35, linewidth=0.7, label='输入速度')
        ax_v.plot(t[1:], vel_filtered, color=colors[idx], linewidth=1.2, label='输出速度')
        ax_v.axhline(0, color='k', linewidth=0.5)
        ax_v.set_title(f'{label} — 速度曲线（°/s）', fontsize=9)
        ax_v.set_ylabel('速度 (°/s)')
        ax_v.set_xlabel('时间 (s)')
        ax_v.legend(fontsize=8)
        ax_v.grid(True, alpha=0.3)

    fig.suptitle('arm_filters.py 各滤波器效果对比', fontsize=13, fontweight='bold', y=1.01)
    plt.tight_layout()
    plt.savefig('filter_comparison.png', dpi=150, bbox_inches='tight')
    print("[测试] 图像已保存 → filter_comparison.png")
    plt.show()


# ════════════════════════════════════════════════════════════
# 单元测试（不依赖 matplotlib）
# ════════════════════════════════════════════════════════════
def unit_tests():
    print("=" * 55)
    print("单元测试")
    print("=" * 55)

    # 1. EMA 稳态收敛
    ema = EMAFilter(dof=1, alpha=0.5)
    val = 10.0
    out = [ema.update([val])[0] for _ in range(50)]
    assert abs(out[-1] - val) < 0.01, "EMA 未收敛到稳态值"
    print("✓ EMAFilter 稳态收敛")

    # 2. Butterworth 不放大低频
    bw = ButterworthFilter(dof=1, cutoff_hz=10.0, sample_hz=100.0)
    # 输入直流 5.0，稳态输出应接近 5.0
    for _ in range(200):
        out_bw = bw.update([5.0])[0]
    assert abs(out_bw - 5.0) < 0.1, f"Butterworth 直流输出偏差过大: {out_bw}"
    print("✓ ButterworthFilter 直流响应正确")

    # 3. Kalman 噪声抑制
    kf = KalmanFilter(dof=1, Q=0.1, R=5.0)
    rng = np.random.default_rng(42)
    noisy_vals = [10.0 + rng.normal(0, 2.0) for _ in range(200)]
    outs = [kf.update([v])[0] for v in noisy_vals]
    assert np.std(outs[100:]) < np.std(noisy_vals[100:]), "Kalman 未减少方差"
    print("✓ KalmanFilter 方差减少")

    # 4. Deadband 死区内不变
    db = DeadbandFilter(dof=1, threshold_deg=1.0)
    db.update([0.0])                # 初始化
    out1 = db.update([0.5])[0]     # 在死区内
    assert out1 == 0.0, f"死区内输出应为 0.0，实际为 {out1}"
    out2 = db.update([2.0])[0]     # 超出死区
    assert out2 == 2.0, f"超出死区输出应为 2.0，实际为 {out2}"
    print("✓ DeadbandFilter 死区逻辑正确")

    # 5. AccelLimiter 阶跃不超过加速度限制
    max_acc = 100.0   # °/s²
    al = AccelLimiter(dof=1, max_acc_deg_s2=max_acc,
                      max_vel_deg_s=9999.0, dt=DT)
    al.update([0.0])
    # 阶跃到 30°
    vels = []
    pos_prev = 0.0
    for _ in range(20):
        pos_now = al.update([30.0])[0]
        vels.append((pos_now - pos_prev) / DT)
        pos_prev = pos_now
    acc_arr = np.diff(vels) / DT
    max_observed = np.max(np.abs(acc_arr))
    # 允许 5% 数值误差
    assert max_observed <= max_acc * 1.05, \
        f"加速度超出限制: {max_observed:.1f} > {max_acc}"
    print(f"✓ AccelLimiter 最大加速度 {max_observed:.1f} °/s² ≤ {max_acc} °/s²")

    # 6. FilterChain 正常串联
    chain = FilterChain([
        DeadbandFilter(dof=2, threshold_deg=0.3),
        EMAFilter(dof=2, alpha=0.2),
    ])
    out_c = chain.update([5.0, 10.0])
    assert len(out_c) == 2, "FilterChain 输出维度错误"
    print("✓ FilterChain 串联输出维度正确")

    print("\n全部单元测试通过！")


# ════════════════════════════════════════════════════════════
# 主函数
# ════════════════════════════════════════════════════════════
def main():
    # ── 单元测试 ──
    unit_tests()
    print()

    # ── 生成测试信号 ──
    n = int(DURATION_S * SAMPLE_HZ)
    np.random.seed(0)
    signal, t = make_signal(n)

    # 理想信号（无噪声、无阶跃偏置）用于计算 RMSE
    t_arr = np.linspace(0, DURATION_S, n)
    clean  = 20.0 * np.sin(2 * np.pi * SIGNAL_FREQ * t_arr)
    clean += np.where(t_arr >= STEP_TIME, STEP_AMP, 0.0)

    # ── 定义要对比的滤波器/组合 ──
    filters_to_test = {
        "EMA (α=0.15)": EMAFilter(dof=DOF, alpha=0.15),

        "EMA (α=0.08，更平滑)": EMAFilter(dof=DOF, alpha=0.08),

        "Butterworth 5 Hz": ButterworthFilter(
            dof=DOF, cutoff_hz=5.0, sample_hz=SAMPLE_HZ),

        "Kalman (Q=0.1 R=2)": KalmanFilter(dof=DOF, Q=0.1, R=2.0),

        "死区+EMA+加速度限幅（推荐组合）": FilterChain([
            # DeadbandFilter(dof=DOF, threshold_deg=0.5),
            EMAFilter(dof=DOF, alpha=0.15),
            KalmanFilter(dof=7, Q=0.1, R=5.0),
            # AccelLimiter(dof=DOF,max_acc_deg_s2=150.0,max_vel_deg_s=90.0,dt=DT),
        ]),
    }

    # ── 运行并收集结果 ──
    results = {}
    print(f"{'滤波器':<30} {'噪声抑制(dB)':>14} {'RMSE(°)':>10}")
    print("-" * 58)
    for name, filt in filters_to_test.items():
        filtered = run_filter(filt, signal)
        snr, rmse = compute_metrics(signal, filtered, clean)
        results[name] = filtered
        print(f"{name:<30} {snr:>13.1f}  {rmse:>9.2f}")

    # ── 绘图 ──
    plot_results(t, clean, signal, results)


if __name__ == "__main__":
    main()