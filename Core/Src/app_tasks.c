/*
 * app_tasks.c — 板子上四个任务怎么分工、怎么传递数据
 *
 * 为什么不写成一个大循环：采样每 2ms 一次，发 WiFi 可能卡几百毫秒。
 * 要是在一个循环里，发网络的时候采样就停了。所以拆成四个任务各干各的，
 * 谁卡住都不耽误别人：
 *   SensorTask（优先级4）读传感器，攒够 256 点放进 rawQueue
 *   FeatureTask（3）取出来算特征，放进 featureQueue，顺便读温度
 *   CommTask（2）取特征发 MQTT：1 秒一次特征、5 秒一次原始波形
 *   DisplayTask（2）每 500ms 刷一次屏幕
 *
 * 队列就是信箱，两个队列深度都是 1——只留最新一窗，旧的直接覆盖掉。
 * 锁就是钥匙：i2c1_mutex 管共用的一根 I2C 总线，s_rawMutex 管那块波形缓冲。
 */
#include "app_tasks.h"
#include "main.h"
#include "app_config.h"
#include "mpu6050.h"
#include "features.h"
#include "fft.h"
#include "esp8266.h"
#include "protocol.h"
#include "oled.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#include <stdio.h>
#include <string.h>


extern UART_HandleTypeDef huart2;

extern I2C_HandleTypeDef hi2c1;


/*
 * RAM 预算说明（C8T6 只有 20KB）：
 *  - RawBlock 一份 = 3*FEATURE_WINDOW*2 = 1536 字节。
 *  - 旧代码在 rawBuf、SensorTask 局部块、FeatureTask 局部块上放了三份，且长度
 *    写死 1024，远超缓冲区容量（512），导致严重越界写 + 栈溢出。
 *  - 现在：SensorTask 直接把样本写进 static 的发送块，FeatureTask 用 static
 *    的接收块从队列拷出，所有大缓冲一律 static（单任务独占，无并发问题）。
 */

typedef struct {
    int16_t raw[3][FEATURE_WINDOW];
} RawBlock;

static QueueHandle_t rawQueue;
static QueueHandle_t featureQueue;

static SemaphoreHandle_t i2c1_mutex;   // 保护硬件I2C1的互斥锁

/* FIFO 读缓冲：384 字节 = 64 个样本（500Hz 下 10ms 约 5 个，余量充足） */
static uint8_t fifoDmaBuf[384];
static int rawIdx = 0;
static int16_t lastSample[3] = {0, 0, 0};   /* 最近一个样本，诊断用 */
static RawBlock s_block;                    /* 采样累加块（文件级 static，注意 RAM） */
static RawBlock s_rawBlk;              /* FeatureTask 收到的块，CommTask 发波形时读它 */
static SemaphoreHandle_t s_rawMutex;   /* 保护 s_rawBlk：Feature 写、Comm 读 */

/* 特征结果（FeatureTask 写，CommTask/DisplayTask 读） */
static FeatureBlock latestFeatures;
static volatile uint8_t featuresValid = 0;   /* 收到第一块有效特征后置 1 */

/* 作用：外部中断回调，如今不用中断采样了，留个空壳以后做演示用 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    /* MPU6050 的 DATA_READY 已关闭，改用 SensorTask 10ms 轮询 FIFO。
     * 此回调保留，方便以后做 EXTI 演示。 */
    (void)GPIO_Pin;
}

/* 作用：把一个三轴样本存进累加块；攒够 256 个就整块丢给 FeatureTask */
static void push_sample(int16_t x, int16_t y, int16_t z)
{
    // 三个轴分别存到块的第 rawIdx 个位置
    s_block.raw[0][rawIdx] = x;
    s_block.raw[1][rawIdx] = y;
    s_block.raw[2][rawIdx] = z;
    // 同时记下最新一个样本，串口诊断时打印它看数据是否正常
    lastSample[0] = x;
    lastSample[1] = y;
    lastSample[2] = z;

    rawIdx++;   // 位置往后挪一个
    if (rawIdx >= FEATURE_WINDOW) {   /* 与缓冲区容量严格一致，勿改 */
        xQueueOverwrite(rawQueue, &s_block);   // 满了就投出去（旧的会被覆盖）
        rawIdx = 0;                            // 从头重新攒
    }
}

/* 作用：采样任务——读传感器、攒够一窗 256 点投给特征任务；优先级最高 */
static void SensorTask(void *arg) {
    // 这几个 static 变量是给串口诊断用的：数样本、计时、记 FIFO 一次最多读出多少
    static uint32_t dbgSamples = 0;
    static uint32_t dbgTick = 0;
    static uint16_t dbgMaxN = 0;
    static uint32_t fifoIdleMs = 0;         // FIFO 连续多久没数据
    static uint8_t directMode = 0;     /* 0=走 FIFO；1=FIFO 坏了退化成直读寄存器 */
    (void)arg;

    for (;;) {
        // FIFO 攒数据快，10ms 查一次就够；直读慢一点，2ms 采一次
        vTaskDelay(pdMS_TO_TICKS(directMode ? 2 : 10));

        // 读传感器要占用 I2C 总线，先拿钥匙；50ms 拿不到就跳过这轮
        if (xSemaphoreTake(i2c1_mutex, pdMS_TO_TICKS(50)) != pdTRUE) {
            continue;
        }

        if (!directMode) {
            // 正常路径：先问芯片 FIFO 里攒了多少字节
            uint16_t cnt = MPU6050_ReadFifoCount();

            /* FIFO 溢出保护：满 1024 字节后器件会停止写入，必须复位才能恢复 */
            if (cnt >= 1000) {
                printf("[sensor] FIFO overflow (cnt=%u), reset FIFO\r\n", cnt);
                MPU6050_ResetFifo();
                cnt = 0;
                fifoIdleMs = 0;
            }

            // 一次别读超过缓冲大小；再砍到 6 的整数倍（一个样本 = 3轴×2字节）
            uint16_t n = cnt;
            if (n > sizeof(fifoDmaBuf)) {
                n = sizeof(fifoDmaBuf);
            }
            n -= n % 6;            /* 对齐到 6 字节（三轴 int16） */

            if (n >= 6) {
                // 有数据：一次批量读回来，有 6 字节就够一个样本
                fifoIdleMs = 0;    // 有数据了，空闲计时清零
                if (MPU6050_ReadFifo(fifoDmaBuf, n) == HAL_OK) {
                    if (n > dbgMaxN) dbgMaxN = n;
                    dbgSamples += n / 6;
                    // 每 6 字节拆成一个样本：高字节<<8 拼低字节，还原 int16
                    for (uint16_t i = 0; i + 5 < n; i += 6) {
                        push_sample((int16_t)((fifoDmaBuf[i]     << 8) | fifoDmaBuf[i + 1]),
                                    (int16_t)((fifoDmaBuf[i + 2] << 8) | fifoDmaBuf[i + 3]),
                                    (int16_t)((fifoDmaBuf[i + 4] << 8) | fifoDmaBuf[i + 5]));
                    }
                }
            } else {
                // 没数据：累计空闲时间，分两级自愈
                fifoIdleMs += 10;
                /* 连续 300ms 没数据：先尝试复位 FIFO 自愈（不直接降级） */
                if (fifoIdleMs == 300) {
                    printf("[sensor] FIFO 300ms 无数据，尝试复位\r\n");
                    MPU6050_ResetFifo();
                    rawIdx = 0;      /* 丢弃半截窗口，避免拼出跨故障的假波形 */
                }
                /* 复位后仍无数据，才退化为直读加速度寄存器 */
                if (fifoIdleMs > 2000) {
                    directMode = 1;
                    printf("[sensor] FIFO 2s 无数据，切换为直接读加速度寄存器\r\n");
                }
            }
        } else {
            // 兜底路径：绕过 FIFO，直接读加速度寄存器拿 6 字节
            uint8_t b[6];
            if (MPU6050_ReadAccel(b) == HAL_OK) {
                dbgSamples++;
                push_sample((int16_t)((b[0] << 8) | b[1]),
                            (int16_t)((b[2] << 8) | b[3]),
                            (int16_t)((b[4] << 8) | b[5]));
            }
        }

        /* 无论成功与否都要释放锁，OLED/温度读取才能使用 I2C */
        xSemaphoreGive(i2c1_mutex);

        /* 诊断：每 2 秒报告采样情况。
         *  samples=0  → 一条样本也没进来（MPU 配置/接线问题）
         *  raw 全 0   → 读到的数据全 0x00（FIFO/寄存器读时序问题）
         *  raw 非 0   → 数据链路正常，问题在上层 */
        if (HAL_GetTick() - dbgTick >= 2000) {
            printf("[sensor] %lu samples/2s mode=%s max_n=%u raw=%d,%d,%d\r\n",
                   (unsigned long)dbgSamples, directMode ? "direct" : "fifo",
                   dbgMaxN, lastSample[0], lastSample[1], lastSample[2]);
            dbgSamples = 0;
            dbgMaxN = 0;
            dbgTick = HAL_GetTick();
        }
    }
}


/* 作用：特征任务——取一窗算时域+频域特征、读温度，投给通信任务 */
static void FeatureTask(void *arg) {

    (void)arg;

    for (;;) {
        BaseType_t got = pdFALSE;   // 这轮有没有从队列拿到数据

        /* 这里踩过大坑，记一下：原来拿到锁后立刻 xQueueReceive(portMAX_DELAY)
         * 无限等队列——等一窗要 0.5s，锁就一直攥在手里。Feature 优先级比 Comm
         * 高，Comm 想发波形时抢不到锁，每次等满 1000ms 超时，波形被静默丢掉，
         * 串口连一条 [wave] 都没有。改成：锁内只做非阻塞收块，队列空就放锁。 */
        if (xSemaphoreTake(s_rawMutex, portMAX_DELAY) == pdTRUE) {
            got = xQueueReceive(rawQueue, &s_rawBlk, 0);   // 超时 0：有就取，没有立刻走
            if (got == pdTRUE) {
            // 三轴各算一遍时域特征（rms/峰值/峭度那些）
            Features_CalcAxis(s_rawBlk.raw[0], FEATURE_WINDOW, &latestFeatures.ax);
            Features_CalcAxis(s_rawBlk.raw[1], FEATURE_WINDOW, &latestFeatures.ay);
            Features_CalcAxis(s_rawBlk.raw[2], FEATURE_WINDOW, &latestFeatures.az);

            // 再算频域特征：256 点 FFT，得到主频、2倍频、3倍频、谱质心
            // 三轴共用一块 2KB 静态缓冲串行算，每轴 2~3ms，很轻
            FFT_CalcFreq(s_rawBlk.raw[0], FEATURE_WINDOW, &latestFeatures.ax);
            FFT_CalcFreq(s_rawBlk.raw[1], FEATURE_WINDOW, &latestFeatures.ay);
            FFT_CalcFreq(s_rawBlk.raw[2], FEATURE_WINDOW, &latestFeatures.az);

            // 顺手读个温度给屏幕和报文用。这也要走 I2C，得拿总线钥匙，
            // 采样任务占着总线时最多等 500ms，实在拿不到就记 0
            if (xSemaphoreTake(i2c1_mutex, pdMS_TO_TICKS(500)) == pdTRUE) {
                latestFeatures.temp = MPU6050_ReadTemp();
                xSemaphoreGive(i2c1_mutex);
            } else {
                latestFeatures.temp = 0.0f;
            }

            /* 标记已收到有效特征：OLED 左上角转圈符据此从 '!' 变成转动 */
            featuresValid = 1;

            // 每算完一块就打印一次，看数据链路通不通。
            // 特意转成整数（mg、0.1℃）再打，因为 MicroLIB 打浮点很占栈
            {
                int t10 = (int)(latestFeatures.temp * 10.0f);
                unsigned mgx = (unsigned)(latestFeatures.ax.rms_ac * 1000.0f);
                unsigned mgy = (unsigned)(latestFeatures.ay.rms_ac * 1000.0f);
                unsigned mgz = (unsigned)(latestFeatures.az.rms_ac * 1000.0f);
                /* 频域结果一并打印：不依赖 MQTT 也能确认 256 点 FFT 在板上跑通 */
                unsigned fdx = (unsigned)(latestFeatures.ax.fdom + 0.5f);
                unsigned fdy = (unsigned)(latestFeatures.ay.fdom + 0.5f);
                unsigned fdz = (unsigned)(latestFeatures.az.fdom + 0.5f);
                unsigned h2z = (unsigned)(latestFeatures.az.h2 * 100.0f + 0.5f);
                unsigned fcz = (unsigned)(latestFeatures.az.fc + 0.5f);
                printf("[feat] T=%d.%dC Traw=%d acRMS=%u/%u/%u mg f=%u/%u/%uHz h2=%u%% fc=%uHz\r\n",
                       t10 / 10, (t10 < 0 ? -t10 : t10) % 10,
                       MPU6050_LastTempRaw(), mgx, mgy, mgz,
                       fdx, fdy, fdz, h2z, fcz);
            }

            // 算好了丢进特征信箱，通信任务来取
            xQueueOverwrite(featureQueue, &latestFeatures);
            }
            xSemaphoreGive(s_rawMutex);   // 干的活干完，钥匙还回去
        }

        // 这轮没拿到数据（队列空），主动歇 2ms 让出 CPU，
        // 不然高优先级的 Feature 会一直占着锁不放，Comm 又抢不到
        if (got != pdTRUE) {
            vTaskDelay(pdMS_TO_TICKS(2));
        }
    }
}

/* 作用：通信任务——连 WiFi/云端，1 秒发一次特征、5 秒发一次原始波形 */
static void CommTask(void *arg) {
    static FeatureBlock fb;       // 从队列取出的特征放这
    static char json[768];        /* 特征 JSON 约 520 字节，留足余量放这里 */
    uint32_t lastPub = 0;         // 上次发特征的时间
    uint32_t lastWave = 0;        // 上次发波形的时间
    uint16_t waveSeq = 0;         // 波形帧序号，云端靠它查丢包

    (void)arg;

    for (;;) {
        // 第一步：没连 WiFi/云端就先连。连不上就闪一下板子上的灯，5 秒后再试。
        // 这一步卡住不影响采样和屏幕，因为它们是两个独立任务
        if (!ESP8266_IsConnected()) {
            if (!ESP8266_Connect()) {
                HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);   // 灯闪 = 没连上
                vTaskDelay(pdMS_TO_TICKS(5000));          // 歇 5 秒再试
                continue;
            }
            HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);   /* 连上：灯灭 */
        }

        // 第二步：取最新一块特征。队列只有 1 格，所以拿到的一定是最新值
        if (xQueueReceive(featureQueue, &fb, pdMS_TO_TICKS(3000)) != pdTRUE) {
            continue;   // 3 秒还没数据就跳过
        }

        // 第三步：限流到 1 秒一次，发太快会压垮链路
        if (HAL_GetTick() - lastPub < 900) {
            continue;
        }
        lastPub = HAL_GetTick();

        // 把特征结构拼成 JSON 字符串，t10 是温度的 10 倍（打日志用）
        int jlen = Protocol_BuildFeatureJson(&fb, json, sizeof(json));
        int t10  = (int)(fb.temp * 10.0f);

        if (jlen <= 0) {
            printf("[mqtt] build json failed\r\n");   // 拼装失败，这轮不发
            continue;
        }

        // 第四步：先发特征（1Hz）。这条最重要，优先保证它发出去
        if (ESP8266_PublishJson(TOPIC_FEATURE, json)) {
            printf("[mqtt] pub ok (%d bytes, T=%d.%dC)\r\n",
                   jlen, t10 / 10, (t10 < 0 ? -t10 : t10) % 10);
        } else {
            /* 发布失败通常意味着链路已断，标记后下轮重连，本轮不再发波形 */
            printf("[mqtt] pub FAIL, will reconnect\r\n");
            ESP8266_MarkDisconnected();
            continue;
        }

        // 第五步：再发原始波形，5 秒一次。一帧约 1548 字节，发起来要 400~600ms，
        // 所以放特征后面，免得拖慢那条每秒都要发的
        if (HAL_GetTick() - lastWave >= 5000) {
            uint8_t hdr[12];                          // 12 字节帧头
            int     total = 12 + 3 * FEATURE_WINDOW * 2;   // 头 + 三轴各 512 字节
            int     a;
            int     wok;

            lastWave = HAL_GetTick();
            // 波形缓冲是 Feature 写的，取之前先拿锁，防止读到一半被改
            if (xSemaphoreTake(s_rawMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
                // 先做帧头（暗号、序号、点数、时间戳）
                Protocol_BuildWaveHeader(hdr, waveSeq, FEATURE_WINDOW, HAL_GetTick());
                if (ESP8266_PublishBinStart(TOPIC_WAVE, total)) {
                    wok = ESP8266_PublishBinChunk(hdr, 12);   // 发头
                    // 再一轴一轴地把 512 字节波形发过去
                    for (a = 0; a < 3 && wok; a++) {
                        wok = ESP8266_PublishBinChunk(s_rawBlk.raw[a], FEATURE_WINDOW * 2);
                    }
                    // 全部发完才算成功，最后一包结束要通知 ESP 收尾
                    if (wok && ESP8266_PublishBinEnd()) {
                        printf("[wave] pub ok (%d bytes, seq=%u)\r\n", total, (unsigned)waveSeq);
                    } else {
                        printf("[wave] pub FAIL\r\n");
                        ESP8266_MarkDisconnected();   // 发失败标记断线，下轮重连
                    }
                    waveSeq++;   // 序号加一，云端靠它数丢包
                }
                xSemaphoreGive(s_rawMutex);   // 用完还钥匙
            } else {
                printf("[wave] raw mutex timeout, skip this round\r\n");
            }
        }
    }
}

/* 作用：显示任务——每 500ms 把最新振动值刷到 OLED 屏幕上 */
static void DisplayTask(void *arg) {
    static FeatureBlock fb;       // 显示用的特征快照
    uint8_t spin = 0;             // 转圈符的帧号，一直加让它转起来
    (void)arg;

    for (;;) {
        // OLED 和传感器共用 I2C，得拿钥匙。采样任务占总线时最多等 200ms，
        // 拿不到就放弃这一帧，下个周期再刷（屏幕慢一点无所谓）
        if (xSemaphoreTake(i2c1_mutex, pdMS_TO_TICKS(200)) == pdTRUE)
        {
            // 拷贝一份最新特征再显示，避免显示过程中被 FeatureTask 改写
            fb = latestFeatures;
            // rms_ac 是去掉重力后的振动值，乘 1000 换成 mg 显示：
            // 静止时几十 mg，敲一下几百 mg，变化一眼看得出来
            OLED_Update((int16_t)(fb.temp * 10.0f),
                        (uint16_t)(fb.ax.rms_ac * 1000.0f),
                        (uint16_t)(fb.ay.rms_ac * 1000.0f),
                        (uint16_t)(fb.az.rms_ac * 1000.0f),
                        spin, featuresValid);
            spin++;                       // 转圈符换一帧，证明屏幕在刷新
            xSemaphoreGive(i2c1_mutex);   // 还钥匙
        }
        vTaskDelay(pdMS_TO_TICKS(500));   // 500ms 刷一次，人眼够了
    }
}

/* 一次性 I2C 总线扫描：打印总线上所有有 ACK 响应的 7 位地址。
 * 预期看到 0x3C(OLED) 和 0x68(MPU6050)；什么都没有 = 接线/上拉问题。 */
/* 作用：开机扫一遍 I2C 总线，打印在线器件的地址，查接线用 */
static void I2C_BusScan(void)
{
    printf("[i2c] scanning bus:");
    for (uint8_t a = 1; a < 128; a++) {
        if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(a << 1), 2, 20) == HAL_OK) {
            printf(" 0x%02X", a);
        }
    }
    printf(" done\r\n");
}

/* 作用：总入口——初始化外设、建队列和锁、创建四个任务 */
void AppTasks_Init(void)
{
    /* 上电后先给外设一点时间：OLED 和 MPU 的稳压/上电复位要 100ms 左右，
     * 太早扫描会漏掉 0x3C（之前就出现过只扫到 0x68 的情况） */
    HAL_Delay(120);

    printf("[init] 1: I2C bus scan\r\n");
    I2C_BusScan();

    printf("[init] 2: MPU6050 init\r\n");
    {
        // 先问芯片型号（正常 0x68），再做初始化（返回 0 表示有寄存器没写进去）
        uint8_t who = MPU6050_WhoAmI();          /* 睡眠状态下也能读，正常 0x68 */
        uint8_t wok = MPU6050_Init();            /* 0 = 有寄存器写失败 */
        printf("[mpu] WHO_AM_I=0x%02X write_ok=%u -> %s\r\n", who, wok,
               MPU6050_IsGenuine() ? "MPU6050 (temp: raw/340+36.53)"
                                   : "compatible clone, MPU6500 family (temp: raw/333.87+21)");
        printf("[mpu] regs 6B=%02X 19=%02X 1A=%02X 1C=%02X 23=%02X 6A=%02X (expect 00 01 01 18 08 40)\r\n",
               MPU6050_ReadReg(0x6B), MPU6050_ReadReg(0x19), MPU6050_ReadReg(0x1A),
               MPU6050_ReadReg(0x1C), MPU6050_ReadReg(0x23), MPU6050_ReadReg(0x6A));
        /* 冷机温度：刚上电时芯片接近室温，这组数用于温度校准 */
        {
            float t = MPU6050_ReadTemp();
            int t10 = (int)(t * 10.0f);
            printf("[mpu] cold temp: raw=%d -> %d.%dC (should be room temp)\r\n",
                   MPU6050_LastTempRaw(), t10 / 10, (t10 < 0 ? -t10 : t10) % 10);
        }
    }
    printf("[init] 2: MPU6050 ok\r\n");

    // 建两个信箱（各 1 格）和两把钥匙
    rawQueue = xQueueCreate(1, sizeof(RawBlock));        // 装原始波形块
    featureQueue = xQueueCreate(1, sizeof(FeatureBlock)); // 装算好的特征
    i2c1_mutex = xSemaphoreCreateMutex();               // I2C 总线
    s_rawMutex = xSemaphoreCreateMutex();               // 波形缓冲


    // 如果任意RTOS对象创建失败，打印原因并 PC13 快闪（2.5Hz），卡住不再创建任务
    if(rawQueue==NULL || featureQueue==NULL || i2c1_mutex==NULL || s_rawMutex==NULL)

    {
        printf("[init] FATAL: RTOS object create failed (heap?)\r\n");
        while(1)
        {
            HAL_GPIO_TogglePin(GPIOC,GPIO_PIN_13);
            HAL_Delay(200);
        }
    }
    printf("[init] 3: RTOS objects ok\r\n");

    printf("[init] 4: OLED init\r\n");
    OLED_Init();
    printf("[init] 4: OLED ok\r\n");

    /* USART2 中断接收必须先挂上，否则 ESP 的应答一个字节都收不到 */
    printf("[init] 5: ESP8266 uart rx\r\n");
    ESP8266_Init();
    printf("[init] 5: ESP8266 uart rx ok\r\n");

    // 最后创建四个工人。参数是：函数、名字、栈大小、参数、优先级、句柄
    // 栈给多少按各任务需要：Comm 要拼 768 字节 JSON、调用链深，所以给 512 最大；
    // 优先级按实时性：采样 4 最高（2ms 死线），特征 3，通信和显示 2
    BaseType_t ok = pdPASS;
    ok &= (xTaskCreate(SensorTask,  "Sensor",  224,  NULL, 4, NULL) == pdPASS);
    ok &= (xTaskCreate(FeatureTask, "Feature", 224,  NULL, 3, NULL) == pdPASS);
    ok &= (xTaskCreate(CommTask,    "Comm",    512,  NULL, 2, NULL) == pdPASS);
    ok &= (xTaskCreate(DisplayTask, "Display", 256,  NULL, 2, NULL) == pdPASS);
    if (ok != pdTRUE) {
        printf("[init] FATAL: xTaskCreate failed (heap?)\r\n");
        while (1) { HAL_GPIO_TogglePin(GPIOC,GPIO_PIN_13); HAL_Delay(200); }
    }
    printf("[init] 6: all tasks created\r\n");
}
