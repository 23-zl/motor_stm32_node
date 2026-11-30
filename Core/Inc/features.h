#ifndef FEATURES_H
#define FEATURES_H

#include <stdint.h>

typedef struct {
    float rms;        /* 均方根（含重力直流分量，静止时约 1.0g，随上报 JSON 发送） */
    float rms_ac;     /* 交流 RMS = 标准差，已去重力，振动强度用它看最直观 */
    float peak;
    float kurtosis;
    float crest;
    float shape;
    /* 以下 5 个由 fft.c 填充（频域特征） */
    float fdom;       /* 主峰频率 Hz（2~120Hz 内搜索）—— 1X 转频的估计值 */
    float famp;       /* 主峰幅值 g */
    float h2;         /* 2X/1X 幅值比 —— 不对中时升高 */
    float h3;         /* 3X/1X 幅值比 —— 松动/摩擦时升高 */
    float fc;         /* 谱质心 Hz —— 故障时向高频漂移 */
} AxisFeatures;

typedef struct {
    AxisFeatures ax;
    AxisFeatures ay;
    AxisFeatures az;
    float temp;
} FeatureBlock;

void Features_CalcAxis(const int16_t *raw, int len, AxisFeatures *out);

#endif
