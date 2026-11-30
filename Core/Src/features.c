/*
 * features.c — 把一段波形压成几个数字
 *
 * 进来是一个轴的 256 个采样点，出去是 6 个数概括这段波形。
 * x/y/z 三个轴各调一次，结果填进调用者给的 out。
 * 每个数具体什么意思，看 features.h。
 */
#include "features.h"
#include <math.h>

/* 算一个轴：进来 256 个原始采样，出去 6 个特征写进 out */
void Features_CalcAxis(const int16_t *raw, int len, AxisFeatures *out)
{
    // 五个累加器先清零：总和、平方和、四次方和、绝对值和、峰值
    float sum = 0.0f, sum2 = 0.0f, sum4 = 0.0f, sum_abs = 0.0f, peak = 0.0f;

    // 第一遍：把 256 个点扫一遍，边扫边往累加器里攒
    for (int i = 0; i < len; i++) {
        // 传感器吐出来的是整数，2048 代表 1g，除一下换成"几个 g"
        float x = raw[i] / 2048.0f; /* ±16g 灵敏度 2048 LSB/g */
        float ax = fabsf(x);        // ax 是去掉正负号的 x，只关心幅度
        sum += x;                   // 总和，最后除以个数就是均值
        sum2 += x * x;              // 平方和，算方差和 rms 用
        sum_abs += ax;              // 绝对值和，算波形因子用
        if (ax > peak) peak = ax;   // 打擂台，谁最大 peak 就记谁
    }

    // 第一遍扫完才够料算均值和波动
    float mean = sum / len;                  // 均值 = 总和 / 个数
    float var = sum2 / len - mean * mean;    // 方差 = 平方的均值 - 均值的平方
    if (var < 0) var = 0;                    // 浮点误差可能算出个负值，夹回 0，不然开方出 NaN
    float std = sqrtf(var);                  // 标准差 = 方差开方；这里也就是去掉重力后的振动强度

    // 第二遍：要算"每个点离均值多远"，得等上面的均值算出来才能扫
    for (int i = 0; i < len; i++) {
        float x = raw[i] / 2048.0f;
        float d = x - mean;          // d = 这个点偏离均值多少
        sum4 += d * d * d * d;       // 偏离量的四次方累加，波形越尖这个值越大
    }

    // 算好了，装进 out 交出去
    out->rms = sqrtf(sum2 / len);   // 有效值：没减均值，所以静止时约等于 1g 重力
    out->rms_ac = std;                       /* 去重力的交流有效值，振动强度看这个 */
    out->peak = peak;                        // 峰值：这段里最大的那一下
    // 峭度：偏离四次方 / 标准差的四次方，平稳噪声约 3，有冲击会变大；std 太小就填 0 防止除零
    out->kurtosis = (std > 1e-6f) ? (sum4 / len) / (std * std * std * std) : 0.0f;
    out->crest = (out->rms > 1e-6f) ? peak / out->rms : 0.0f;    // 峰值因子：那一下冲击相对背景有多突出
    out->shape = (sum_abs > 1e-6f) ? (sqrtf(sum2 / len) / (sum_abs / len)) : 0.0f;  // 波形因子：波形形状偏离正弦多少
}
