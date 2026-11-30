/*
 * protocol.c — 把算出来的数字拼成 MQTT 要发的字符串
 *
 * 板子上算出来的是 float，发上云得变成 JSON 文本，这里就是干这个翻译的。
 *
 * 有个绕不开的坑：Keil 的 MicroLIB 不支持 printf 打浮点数（%.3f 会输出空），
 * 所以小数都靠自己写的 fmt_fixed() 拼——乘个倍数取整，再拆成整数部分和
 * 小数部分分别打印。看到满屏 sprintf 别奇怪，都是被逼的。
 */
#include "protocol.h"
#include "app_config.h"
#include <stdio.h>
#include <string.h>
#include "main.h"

/*
 * 注意：Keil MicroLIB 的 printf 不支持 %f。
 * 之前 JSON 里用 "%.3f" 拼浮点数，运行时这一项会变成空/异常，
 * 网关解析直接失败。这里统一改成"乘 10^n 取整再拼字符串"的定点写法，
 * 既不依赖浮点 printf，也不额外引入库体积。
 */
/* 作用：把一个浮点数按指定小数位转成字符串，如 3.1415 保留 2 位 → "3.14" */
static int fmt_fixed(char *out, int size, float v, int digits)
{
    // 要保留几位小数就乘 10 的几次方，查表比 pow() 快
    static const int32_t scale_tab[5] = { 1, 10, 100, 1000, 10000 };
    int32_t scale;
    int neg = 0;
    int32_t q, ip, fp;

    // 规矩定死：最多 4 位小数，表就 5 格（0~4 位）
    if (digits < 0) digits = 0;
    if (digits > 4) digits = 4;
    scale = scale_tab[digits];

    // 负数先把负号摘出来，后面当正数算
    if (v < 0.0f) { neg = 1; v = -v; }
    q  = (int32_t)(v * (float)scale + 0.5f);   /* 四舍五入：加 0.5 再砍掉小数 */
    ip = q / scale;   // 整数部分，如 3.1415 → 3
    fp = q % scale;   // 小数部分，如 3.1415 → 1415

    // 小数部分要补几个 0，取决于要几位小数：1位补%01、2位补%02...
    switch (digits) {
    case 0:  return snprintf(out, size, "%s%ld", neg ? "-" : "", (long)ip);
    case 1:  return snprintf(out, size, "%s%ld.%01ld", neg ? "-" : "", (long)ip, (long)fp);
    case 2:  return snprintf(out, size, "%s%ld.%02ld", neg ? "-" : "", (long)ip, (long)fp);
    case 3:  return snprintf(out, size, "%s%ld.%03ld", neg ? "-" : "", (long)ip, (long)fp);
    default: return snprintf(out, size, "%s%ld.%04ld", neg ? "-" : "", (long)ip, (long)fp);

    }
}

/* 作用：把一个轴的 10 个特征拼成 "acc_x":{"rms":...,...} 这段 JSON */
/* 追加一个轴的 5 个特征，返回写入长度 */
static int axis_json(char *out, int size, const char *name, const AxisFeatures *f)
{
    int n;   // 记录已经写出去多少字符，后面从 out+n 接着写

    // 起个头："acc_x":{"rms": 然后跟上数值
    n  = snprintf(out, size, "\"%s\":{\"rms\":", name);
    // 下面 5 个是时域特征：先写键名（如 ,"peak":）再写值
    n += fmt_fixed(out + n, size - n, f->rms_ac, 4);       // rms 发的是去掉重力后的值
    n += snprintf(out + n, size - n, ",\"peak\":");
    n += fmt_fixed(out + n, size - n, f->peak, 4);
    n += snprintf(out + n, size - n, ",\"kurtosis\":");
    n += fmt_fixed(out + n, size - n, f->kurtosis, 4);
    n += snprintf(out + n, size - n, ",\"crest\":");
    n += fmt_fixed(out + n, size - n, f->crest, 4);
    n += snprintf(out + n, size - n, ",\"shape\":");
    n += fmt_fixed(out + n, size - n, f->shape, 4);
    // 下面 5 个是频域特征（fft.c 算的）：主频、主频幅值、2倍频比、3倍频比、谱质心
    n += snprintf(out + n, size - n, ",\"fdom\":");
    n += fmt_fixed(out + n, size - n, f->fdom, 1);
    n += snprintf(out + n, size - n, ",\"famp\":");
    n += fmt_fixed(out + n, size - n, f->famp, 4);
    n += snprintf(out + n, size - n, ",\"h2\":");
    n += fmt_fixed(out + n, size - n, f->h2, 2);
    n += snprintf(out + n, size - n, ",\"h3\":");
    n += fmt_fixed(out + n, size - n, f->h3, 2);
    n += snprintf(out + n, size - n, ",\"fc\":");
    n += fmt_fixed(out + n, size - n, f->fc, 1);
    n += snprintf(out + n, size - n, "}");   // 这个轴拼完，收大括号
    return n;
}

/*
 * 输出示例：
 * {"node_id":"motor_01","ts":1234,"temp":29.9,
 *  "acc_x":{"rms":0.003,"peak":0.012,"kurtosis":3.010,"crest":4.000,"shape":1.200,
 *           "fdom":25.0,"famp":0.015,"h2":0.31,"h3":0.12,"fc":45.6},
 *  "acc_y":{...},"acc_z":{...}}
 * 时域 + 频域满负荷约 520 字节，调用方缓冲需 >= 640（CommTask 用 768）。
 */
/* 作用：把整块特征拼成一条完整 JSON 报文（含节点号、温度、三轴特征），返回长度 */
int Protocol_BuildFeatureJson(const FeatureBlock *fb, char *out, int out_size)
{
    int n;

    // 满负荷约 520 字节，缓冲不到 640 就别写，免得溢出
    if (out_size < 640) return -1;

    // 报文头：节点号、时间戳（开机到现在多少秒）、温度
    n  = snprintf(out, out_size, "{\"node_id\":\"%s\",\"ts\":%lu,\"temp\":",
                  NODE_ID, (unsigned long)(HAL_GetTick() / 1000));
    n += fmt_fixed(out + n, out_size - n, fb->temp, 1);
    // 三个轴各拼一段，中间逗号隔开，最后大括号收尾
    n += snprintf(out + n, out_size - n, ",");
    n += axis_json(out + n, out_size - n, "acc_x", &fb->ax);
    n += snprintf(out + n, out_size - n, ",");
    n += axis_json(out + n, out_size - n, "acc_y", &fb->ay);
    n += snprintf(out + n, out_size - n, ",");
    n += axis_json(out + n, out_size - n, "acc_z", &fb->az);
    n += snprintf(out + n, out_size - n, "}");
    return n;   // 返回一共写了多少字符
}

/* 原始波形 JSON（当前未启用：AT+MQTTPUB 的报文长度撑不住，D8 换 MQTTPUBRAW 直播二进制） */
/* 作用：把原始波形拼成 JSON（当前没用上，波形实际走二进制发布） */
int Protocol_BuildRawWaveJson(const int16_t *z_wave, int len, char *out, int out_size)
{
    int offset = snprintf(out, out_size,
        "{\"node_id\":\"%s\",\"ts\":%lu,\"fs\":500,\"axis\":\"z\",\"samples\":[",
        NODE_ID, (unsigned long)(HAL_GetTick() / 1000));

    // 逐个采样点拼进数组，留 24 字节余量给结尾，防写爆；中间用逗号隔开
    for (int i = 0; i < len && offset < out_size - 24; i++) {
        offset += fmt_fixed(out + offset, out_size - offset, z_wave[i] / 2048.0f, 3);
        offset += snprintf(out + offset, out_size - offset, "%s", (i == len - 1) ? "" : ",");
    }
    offset += snprintf(out + offset, out_size - offset, "]}");   // 收数组、收对象
    return offset;
}

/* 原实现使用 4KB 局部缓冲 escaped[]，放在任务栈上必然溢出，改为原地转义。
 * 注意：out 的容量需 >= 2*json长度 + 64（引号转义最坏情况翻倍）。 */
/* 作用：把 JSON 套进 AT+MQTTPUB 指令外壳，并转义里面的引号 */
int Protocol_BuildPublishCmd(const char *json, const char *topic, char *out, int out_size) {
    // 套上 AT 指令外壳：AT+MQTTPUB=0,"主题","JSON内容"
    int j = snprintf(out, out_size, "AT+MQTTPUB=0,\"%s\",\"", topic);
    if (j < 0 || j >= out_size) return j;
    // JSON 里的引号和反斜杠前面得补一个反斜杠转义，不然 AT 指令会被截断
    for (int i = 0; json[i] != '\0'; i++) {
        if (j >= out_size - 9) break;   /* 预留结尾 "\",0,0 的空间 */
        if (json[i] == '"' || json[i] == '\\') {
            out[j++] = '\\';   // 先补转义符
        }
        out[j++] = json[i];    // 再把原字符拷过去
    }
    out[j] = 0;
    j += snprintf(out + j, out_size - j, "\",0,0");
    return j;
}

/* 作用：做波形帧的 12 字节头（暗号 MW、轴数、点数、序号、时间戳） */
/* 波形帧头：12 字节，小端 */
int Protocol_BuildWaveHeader(uint8_t *out, uint16_t seq, uint16_t n, uint32_t tick)
{
    // 前两字节是暗号 "MW"，云端一看就知道这是波形帧，不是 JSON
    out[0] = 'M';
    out[1] = 'W';
    out[2] = 1;                       /* 版本 */
    out[3] = 3;                       /* 轴数 */
    out[4] = (uint8_t)(n & 0xFF);
    out[5] = (uint8_t)(n >> 8);
    out[6] = (uint8_t)(seq & 0xFF);
    out[7] = (uint8_t)(seq >> 8);
    out[8]  = (uint8_t)(tick & 0xFF);
    out[9]  = (uint8_t)((tick >> 8) & 0xFF);
    out[10] = (uint8_t)((tick >> 16) & 0xFF);
    out[11] = (uint8_t)((tick >> 24) & 0xFF);
    return 12;
}
