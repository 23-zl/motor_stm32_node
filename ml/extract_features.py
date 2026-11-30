#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""从 CWRU 数据里算特征，供随机森林训练用（共振解调 / 包络谱）。

先说为什么不能像板子那样降到 500Hz 再算：轴承有缺陷时，滚珠每碾过缺口一下就
产生一个冲击，这个冲击会激起轴承座 2~5kHz 的高频"铃声"，故障的节奏就藏在这段
铃声里。降到 500Hz（只能看清 250Hz 以内）会把整个共振带滤掉，故障特征就没了。
实测这么一降，外圈峭度从 7.56 掉到 2.34，等于把证据抹平了。

所以诊断这边保留 12kHz，走三步：带通留下 2~5kHz → Hilbert 剥出包络（冲击的
节奏）→ 对包络做 FFT 看节奏落在哪个故障特征频率上。最后输出 cwru_env.csv，
每行是一个窗口的 17 个特征。
"""
import csv
import os

import numpy as np
import scipy.io as sio
from scipy.signal import butter, hilbert, sosfiltfilt

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, "data")
OUT = os.path.join(HERE, "cwru_env.csv")

FS = 12000
WIN = 4096                       # 0.34 s 窗口，频率分辨率 2.93 Hz
STEP = 2048                      # 50% 重叠
PER_FILE = 38                    # 每文件 38 窗口 -> 四类各 152

# CWRU 驱动端轴承 6205-2RS JEM SKF 的几何参数，用来算故障特征频率
N_BALL, D_BALL, D_PITCH = 9, 0.3126, 1.537
BPFO_K = N_BALL / 2.0 * (1 - D_BALL / D_PITCH)                        # 3.585
BPFI_K = N_BALL / 2.0 * (1 + D_BALL / D_PITCH)                        # 5.415
BSF_K = D_PITCH / (2 * D_BALL) * (1 - (D_BALL / D_PITCH) ** 2)        # 2.357

BAND = (2000.0, 5000.0)          # 共振带，取 CWRU 台架的典型共振区间

FILES = [("97", "normal"), ("98", "normal"), ("99", "normal"), ("100", "normal"),
         ("105", "inner"), ("106", "inner"), ("107", "inner"), ("108", "inner"),
         ("118", "ball"), ("119", "ball"), ("120", "ball"), ("121", "ball"),
         ("130", "outer"), ("131", "outer"), ("132", "outer"), ("133", "outer")]

RPM_TABLE = {"97": 1796, "98": 1772, "99": 1750, "100": 1725,
             "105": 1797, "106": 1772, "107": 1748, "108": 1721,
             "118": 1796, "119": 1772, "120": 1748, "121": 1722,
             "130": 1796, "131": 1773, "132": 1750, "133": 1725}

NAMES = ("rms", "peak", "kurt", "crest", "shape", "bp_ratio",
         "bpfo1", "bpfo2", "bpfo3", "bpfi1", "bpfi2", "bpfi3",
         "bsf1", "bsf2", "bsf3", "env_kurt", "env_crest")

_SOS = butter(4, BAND, btype="band", fs=FS, output="sos")


def time_feats(x):
    """算 5 个时域特征：整体猛不猛、冲击尖不尖"""
    m = x.mean()       # 平均值
    sd = x.std()       # 标准差（波动有多大）
    rms = float(np.sqrt((x ** 2).mean()))   # 有效值：整体振动烈度
    pk = float(np.abs(x).max())            # 峰值：最大的那一下
    # 峭度：看波形尖不尖，有冲击时会明显变大。除以标准差四次方做归一化
    kurt = float(((x - m) ** 4).mean() / sd ** 4) if sd > 1e-12 else 0.0
    crest = pk / rms if rms > 1e-12 else 0.0                    # 峰值因子
    shape = rms / np.abs(x).mean() if np.abs(x).mean() > 1e-12 else 0.0   # 波形因子
    return rms, pk, kurt, crest, shape


def env_spectrum(x):
    """共振解调的核心三步：带通 → 取包络 → 做 FFT"""
    xb = sosfiltfilt(_SOS, x)         # 第1步：只留 2~5kHz 那段"铃声"
    env = np.abs(hilbert(xb))         # 第2步：取包络，剥出撞击的节奏
    env = env - env.mean()            # 去掉直流分量，免得 FFT 里 0Hz 那根柱子特别高
    w = np.hanning(env.size)          # 加汉宁窗，减少频谱泄漏
    mag = np.abs(np.fft.rfft(env * w)) * 2.0 / w.sum()   # 第3步：FFT 得到各频率的幅值
    f = np.fft.rfftfreq(env.size, 1.0 / FS)              # 对应的频率轴
    return f, mag, xb


def peak_at(f, mag, f0, tol=3):
    """在目标频率 f0 附近找最大的那根柱子"""
    # 转速会小幅抖动，故障频率算出来不可能正好落在某个 FFT 频点上，
    # 所以在 f0 附近 ±3 个频点范围内取最大值
    i = int(np.argmin(np.abs(f - f0)))       # 找最接近 f0 的那个频点
    lo, hi = max(0, i - tol), min(mag.size, i + tol + 1)
    return float(mag[lo:hi].max())


def feats(x, fr):
    """对一窗信号算出全部 17 个特征，这是给模型吃的最终形式"""
    rms, pk, kurt, crest, shape = time_feats(x)   # 先算 5 个时域
    f, mag, xb = env_spectrum(x)                 # 再算包络谱
    # 共振带能量占全带宽的比例：故障冲击会把能量搬到高频，这个比值会升高
    bp_ratio = float(np.sqrt((xb ** 2).mean())) / rms if rms > 1e-12 else 0.0
    base = float(mag.max()) + 1e-12   # 用最大幅值做归一化基准
    out = []
    # 三类故障频率（外圈/内圈/滚动体）× 三个谐波(1X/2X/3X)，共 9 个特征。
    # 故障特征频率 = 几何系数 k × 转频 fr × 谐波数 h
    for k in (BPFO_K, BPFI_K, BSF_K):
        for h in (1, 2, 3):
            out.append(peak_at(f, mag, k * fr * h) / base)
    # 最后两个：包络本身的峭度和峰值因子，描述冲击有多突出
    env = np.abs(hilbert(xb))
    em, esd = env.mean(), env.std()
    env_kurt = float(((env - em) ** 4).mean() / esd ** 4) if esd > 1e-12 else 0.0
    env_crest = float(env.max() / em) if em > 1e-12 else 0.0
    return [rms, pk, kurt, crest, shape, bp_ratio] + out + [env_kurt, env_crest]


# 主流程：逐个读 .mat 文件切窗算特征，写进 cwru_env.csv 并打印各类中位数
def main():
    rows = []
    for num, label in FILES:
        path = os.path.join(DATA, num + ".mat")
        if not os.path.exists(path):
            print("[skip] 缺少 %s" % path)
            continue
        m = sio.loadmat(path)
        key = "X%03d_DE_time" % int(num)        # 编号补足三位：97 -> X097_DE_time
        if key not in m:
            print("[skip] %s 里没有变量 %s" % (os.path.basename(path), key))
            continue
        raw = m[key].ravel().astype(np.float64)
        fr = RPM_TABLE[num] / 60.0
        nwin = (raw.size - WIN) // STEP + 1
        if nwin <= 0:
            print("[skip] %s 太短" % key)
            continue
        pick = np.linspace(0, nwin - 1, min(PER_FILE, nwin)).astype(int)
        for k, wi in enumerate(pick):
            seg = raw[wi * STEP: wi * STEP + WIN]
            rows.append([label, num, RPM_TABLE[num], k] + feats(seg, fr))
        print("%-9s %-7s fr=%5.2f Hz  窗口 %2d  共振带 %d~%d Hz"
              % (num + ".mat", label, fr, len(pick), BAND[0], BAND[1]))

    with open(OUT, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["label", "file", "rpm", "win"] + list(NAMES))
        w.writerows(rows)

    arr = np.array([r[4:] for r in rows], dtype=float)
    print("\n写入 %s：%d 行 x %d 特征" % (OUT, len(rows), arr.shape[1]))

    labs = ["normal", "inner", "ball", "outer"]
    print("\n%-10s" % "特征" + "".join("%10s" % l for l in labs))
    for j, nm in enumerate(NAMES):
        line = "%-10s" % nm
        for lab in labs:
            v = arr[[r[0] == lab for r in rows], j]
            line += "%10.3f" % np.median(v)
        print(line)
    print("\n判读：bpfo1 应在外圈类最高，bpfi1 应在内圈类最高，kurt 故障类 > 正常类")


if __name__ == "__main__":
    main()
