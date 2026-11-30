/*
 * fft.c — 算频域特征
 *
 * features.c 看的是"波形随时间怎么变"（时域），这里看的是"波形里有哪些频率、
 * 各有多强"（频域）。做法是对一窗 256 点做 FFT，把信号从时间轴搬到频率轴。
 *
 * 从频谱里挑 5 个数填进结果：主频 fdom、主频幅值 famp、二次谐波比 h2、
 * 三次谐波比 h3、频谱重心 fc。诊断时 h2 高多半是不对中，h3 高是松动/摩擦。
 * 三轴共用一块 2KB 静态缓冲串行算，省 RAM（板子只有 20KB）。
 */
#include "fft.h"
#include <math.h>

#define FFT_N       256
#define FFT_FS      500.0f                 /* 采样率，与 SensorTask 的 10ms/5 样本对应 */
#define FFT_PI      3.14159265358979f
#define FFT_TWO_PI  6.28318530717959f
#define LSB_PER_G   2048.0f                /* ±16g 量程，灵敏度 2048 LSB/g */

static float s_re[FFT_N];
static float s_im[FFT_N];

/* 基 2 迭代 FFT，原位运算 */
/* 作用：把 re/im 里的 256 个时域点，原地变成频谱（算完 re[k]/im[k] 就是第 k 根频率柱） */
static void fft_radix2(float *re, float *im, int n)
{
    int i, j, k, len;

    /* 1. 位反转置换 */
    for (i = 1, j = 0; i < n; i++) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) {
            j ^= bit;
        }
        j ^= bit;
        if (i < j) {
            float t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }

    /* 2. 蝶形运算：每级用递推生成旋转因子，避免 1KB 查找表 */
    for (len = 2; len <= n; len <<= 1) {
        float ang = -FFT_TWO_PI / (float)len;
        float wr  = cosf(ang);
        float wi  = sinf(ang);
        int   half = len >> 1;

        for (i = 0; i < n; i += len) {
            float cwr = 1.0f, cwi = 0.0f;
            for (k = 0; k < half; k++) {
                int   a = i + k;
                int   b = a + half;
                float xr = re[b] * cwr - im[b] * cwi;
                float xi = re[b] * cwi + im[b] * cwr;

                re[b] = re[a] - xr;
                im[b] = im[a] - xi;
                re[a] = re[a] + xr;
                im[a] = im[a] + xi;

                /* (cwr,cwi) *= (wr,wi) */
                {
                    float t = cwr * wr - cwi * wi;
                    cwi = cwr * wi + cwi * wr;
                    cwr = t;
                }
            }
        }
    }
}

/* 作用：取第 k 根频率柱的幅值（复数求模，√(实部²+虚部²)） */
static float mag_at(int k)
{
    return sqrtf(s_re[k] * s_re[k] + s_im[k] * s_im[k]);
}

/* 作用：对一个轴的 256 点算频域，挑出主频/谐波/谱质心填进 out */
void FFT_CalcFreq(const int16_t *raw, int len, AxisFeatures *out)
{
    const float df = FFT_FS / (float)FFT_N;      /* 1.953Hz */
    const int   k_lo = 1;                        /* 跳过直流 */
    const int   k_hi = (int)(120.0f / df);       /* 只搜到 120Hz：电机 1X 基本在 100Hz 内 */
    const float amp_scale = 4.0f / (float)FFT_N; /* 汉宁窗相干增益 0.5 → 幅值补偿 */
    float mean = 0.0f, pmax = 0.0f, sum_mag = 0.0f, sum_fm = 0.0f;
    int   i, k, kmax = 0;

    out->fdom = 0.0f;
    out->famp = 0.0f;
    out->h2   = 0.0f;
    out->h3   = 0.0f;
    out->fc   = 0.0f;

    if (len != FFT_N) {
        return;                                  /* 只支持 256 点，长度不符直接放弃 */
    }

    for (i = 0; i < FFT_N; i++) {
        mean += (float)raw[i];
    }
    mean /= (float)FFT_N;

    /* 去均值 + 汉宁窗 + 归一化到 g */
    for (i = 0; i < FFT_N; i++) {
        float x = ((float)raw[i] - mean) / LSB_PER_G;
        float w = 0.5f - 0.5f * cosf(FFT_TWO_PI * (float)i / (float)(FFT_N - 1));
        s_re[i] = x * w;
        s_im[i] = 0.0f;
    }

    fft_radix2(s_re, s_im, FFT_N);

    /* 主峰：在 2~120Hz 内找最大幅值 */
    for (k = k_lo; k <= k_hi && k < FFT_N / 2; k++) {
        float m = mag_at(k);
        if (m > pmax) {
            pmax = m;
            kmax = k;
        }
    }

    if (kmax > 0) {
        out->fdom = (float)kmax * df;
        out->famp = pmax * amp_scale;

        if (pmax > 1e-9f) {
            int k2 = kmax * 2;
            int k3 = kmax * 3;
            /* 谐波可能落在 bin 之间：在 ±1 个 bin 内取最大，避免因泄漏把比值算小 */
            if (k2 - 1 < FFT_N / 2) {
                float m = 0.0f;
                int   kk;
                for (kk = k2 - 1; kk <= k2 + 1; kk++) {
                    if (kk > 0 && kk < FFT_N / 2 && mag_at(kk) > m) m = mag_at(kk);
                }
                out->h2 = m / pmax;
            }
            if (k3 - 1 < FFT_N / 2) {
                float m = 0.0f;
                int   kk;
                for (kk = k3 - 1; kk <= k3 + 1; kk++) {
                    if (kk > 0 && kk < FFT_N / 2 && mag_at(kk) > m) m = mag_at(kk);
                }
                out->h3 = m / pmax;
            }
        }
    }

    /* 谱质心：频谱"重心"，故障时能量往高频铺开会整体右移 */
    for (k = 1; k < FFT_N / 2; k++) {
        float m = mag_at(k);
        sum_mag += m;
        sum_fm  += m * (float)k * df;
    }
    if (sum_mag > 1e-9f) {
        out->fc = sum_fm / sum_mag;
    }
}
