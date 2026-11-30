#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""特征一致性校验：对 raw_wave 最新一帧，用 Python 重算固件的 15 个特征，
和 features 表里固件算出的值并排对比。对得上 → S3 的模型地基可靠。

算法严格复刻固件：
  features.c  : rms(总)/rms_ac(std)/peak/kurtosis/crest/shape
  fft.c       : 去均值 + 汉宁窗(对称式) + 2~120Hz 主峰 + famp 补偿 4/N + ±1bin 谐波 + 全带宽谱质心
"""
import sqlite3, struct, math
from pathlib import Path
import numpy as np

DB = str(Path(__file__).resolve().parent.parent / "data.db")   # edge/data.db，与运行目录无关
FS, N, LSB = 500.0, 256, 2048.0
DF = FS / N                       # 1.953125 Hz


def time_features(raw):
    """复刻 Features_CalcAxis：float64 计算，容差看 float32 固件的精度"""
    x = np.asarray(raw, dtype=np.float64) / LSB
    mean = x.mean()
    rms   = math.sqrt((x ** 2).mean())            # 含直流
    rms_ac = x.std()                              # 去重力（JSON 的 "rms" 字段就是它）
    peak  = np.abs(x).max()                       # 含直流
    d = x - mean
    std = x.std()
    kurt = (d ** 4).mean() / (std ** 4) if std > 1e-6 else 0.0
    crest = peak / rms if rms > 1e-6 else 0.0
    shape = rms / np.abs(x).mean() if np.abs(x).mean() > 1e-6 else 0.0
    return dict(rms=rms, rms_ac=rms_ac, peak=peak, kurtosis=kurt,
                crest=crest, shape=shape)


def freq_features(raw):
    """复刻 FFT_CalcFreq"""
    x = np.asarray(raw, dtype=np.float64)
    mean = x.mean()
    i = np.arange(N)
    w = 0.5 - 0.5 * np.cos(2 * np.pi * i / (N - 1))       # 对称汉宁窗，与固件同式
    xg = (x - mean) / LSB
    X = np.fft.rfft(xg * w)
    mag = np.abs(X)
    k_hi = int(120.0 / DF)
    band = mag[1:k_hi + 1]
    kmax = 1 + int(np.argmax(band))
    fdom = kmax * DF
    famp = mag[kmax] * 4.0 / N                            # 汉宁窗相干增益补偿
    def harm(kc):
        lo, hi = max(1, kc - 1), min(N // 2 - 1, kc + 1)
        return mag[lo:hi + 1].max() / mag[kmax] if mag[kmax] > 1e-9 else 0.0
    h2 = harm(kmax * 2)
    h3 = harm(kmax * 3)
    m = mag[1:N // 2]                     # k=1..127，与固件 for(k=1;k<N/2) 完全一致（不含奈奎斯特点）
    fc = float((m * np.arange(1, N // 2) * DF).sum() / m.sum()) if m.sum() > 1e-9 else 0.0
    return dict(fdom=fdom, famp=famp, h2=h2, h3=h3, fc=fc)


def main():
    c = sqlite3.connect("file:" + DB + "?mode=ro", uri=True)

    wave = c.execute(
        "select seq,tick,x,y,z,recv_ts from raw_wave order by id desc limit 1").fetchone()
    if not wave:
        print("raw_wave 里没有波形帧"); return
    seq, tick, bx, by, bz, rts = wave
    axes_raw = [list(struct.unpack("<256h", bx)),
                list(struct.unpack("<256h", by)),
                list(struct.unpack("<256h", bz))]

    # 固件特征：features 表里 ts_dev(秒) 与 wave.tick(ms) 最接近的一条（只选行号和时间）
    row = c.execute(
        "select id,ts_dev,abs(ts_dev*1000-?) from features order by abs(ts_dev*1000-?) limit 1",
        (tick, tick)).fetchone()
    if not row:
        print("features 表为空"); return
    fid, ts_dev, dt_ms = row
    if dt_ms > 6000:
        print(f"[warn] 最近的固件特征与波形帧相差 {dt_ms/1000:.1f}s，对比仅供参考")

    print(f"波形帧 seq={seq} tick={tick}ms recv={rts}")
    print(f"匹配固件特征 id={fid} ts_dev={ts_dev}s (相差 {dt_ms}ms)\n")

    print("=" * 74)
    print(f"{'特征':<10}{'轴':<4}{'固件(float32)':>16}{'Python(float64)':>18}{'相对误差':>12}")
    print("=" * 74)

    # 特征名 → DB 列前缀（kurtosis 在表里叫 kurt）
    td_keys = [("rms", "rms_ac"), ("peak", "peak"), ("kurt", "kurtosis"),
               ("crest", "crest"), ("shape", "shape")]
    fq_keys = [("fdom", "fdom"), ("famp", "famp"), ("h2", "h2"),
               ("h3", "h3"), ("fc", "fc")]

    for ai, ax in enumerate("xyz"):
        # 按轴动态取该轴的 10 列，如 rms_y / peak_y / kurt_y ...
        cols = ",".join(base + "_" + ax for base, _ in td_keys + fq_keys)
        f = c.execute(f"select {cols} from features where id=?", (fid,)).fetchone()
        py = time_features(axes_raw[ai]); py.update(freq_features(axes_raw[ai]))
        for (base, key), fw in zip(td_keys + fq_keys, f):
            if fw is None: fw = 0.0
            pv = py[key]
            err = abs(pv - fw) / max(abs(fw), abs(pv), 1e-9)
            mark = "  ✅" if err < 0.02 else ("  ⚠️" if err < 0.10 else "  ❌")
            print(f"{key:<10}{ax.upper():<4}{fw:>16.4f}{pv:>18.4f}{err:>11.2%}{mark}")
        print("-" * 74)

    print("\n判读：时域应全部 ✅（<2%，float32 舍入的正常范围）")
    print("      fdom 频率相同（bin 级一致）；噪声本底下 h2/h3 偏差大属正常（分母趋近 0）")
    print("      有振动激励时再跑一次，h2/h3/famp 才有真正的对比意义")


if __name__ == "__main__":
    main()
