#ifndef FFT_H
#define FFT_H

#include "features.h"

/*
 * 频域特征（256 点 @ 500Hz）
 *   分辨率 Δf = 500/256 = 1.953Hz，奈奎斯特 250Hz
 *   流程：去均值 → 汉宁窗压频谱泄漏 → 基 2 原位 FFT → 取主峰/谐波比/谱质心
 *
 * 内存：re[256] + im[256] = 2KB 静态；旋转因子用递推生成，不建表
 *       （C8T6 只有 20KB RAM，且已被 FreeRTOS 堆和任务栈吃掉大半）
 * 精度：每级 FFT 开始时重置旋转因子初值，误差不跨级累积
 */
void FFT_CalcFreq(const int16_t *raw, int len, AxisFeatures *out);

#endif
