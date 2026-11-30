/*
 * esp8266.c — 用 AT 指令指挥 ESP8266 这个 WiFi 小模块上网、连云端、发数据
 *
 * 板子和 ESP 之间就是一根串口线：这边发一条 AT 指令过去，那边回一行文本。
 * 所以整个文件的核心就两件事：把指令发出去，把回话收回来判断成没成。
 *
 * 几个关键做法：
 *  - 收字节走串口中断，先存进一个环形缓冲；任务有空再来按行解析。
 *    这样中断来得再快也不会丢字节。
 *  - 发一条指令后等着看回话：看到想要的那行就算成功，看到 ERROR/FAIL 立刻
 *    判失败，不用干等超时。
 *  - 连云端前先发 MQTTDISCONN 清掉旧连接，再连，避免"已经连着还去连"报 ERROR
 *    然后卡死循环。
 *
 * 全项目最长的文件，按"收字节 → 发命令 → 连 WiFi → 连云端 → 发数据 → 自愈"
 * 的顺序往下排，app_tasks.c 只用最后那几个对外函数。
 */

#include "esp8266.h"
#include "app_config.h"
#include "protocol.h"

#include "FreeRTOS.h"
#include "task.h"

#include <string.h>
#include <stdio.h>

extern UART_HandleTypeDef huart2;

/* 串口收到的一字节一字节先堆在这个环形缓冲里：中断负责往里写，任务负责往外读 */
#define ESP_RX_RING_SIZE   512   // 缓冲 512 字节
#define ESP_LINE_MAX       192   // 一行最长 192 字符

static uint8_t  s_ring[ESP_RX_RING_SIZE];     // 环形缓冲本体
static volatile uint16_t s_head = 0;          /* ISR 写指针：新字节放这 */
static volatile uint16_t s_tail = 0;          /* 任务读指针：从这取字节 */
static volatile uint32_t s_rx_drop = 0;       /* 丢了几个字节（满了或出错） */

static uint8_t  s_rx_byte;                    /* HAL 单字节接收目标 */

/* ---------------- 行解析状态 ---------------- */
static char     s_line[ESP_LINE_MAX];
static uint16_t s_line_len = 0;
static char     s_last_line[ESP_LINE_MAX];

static const char *s_want1 = NULL;
static const char *s_want2 = NULL;
static volatile uint8_t s_hit = 0;            /* 0无 / 1命中want1 / 2命中want2 / 3错误 */
static volatile uint8_t s_connected = 0;
static uint8_t s_quiet = 0;                   /* 1=复位期间不打印模块噪声 */
static volatile uint8_t s_busy = 0;           /* 1=本次等待期间模块回过 busy p...（命令没被受理） */

/* ---------------- 环形缓冲基本操作 ---------------- */
/* 作用：把一个字节塞进环形缓冲，满了就丢掉并计数 */
static void ring_push(uint8_t b)
{
    // 算下一个写位置，到头了绕回 0
    uint16_t next = (uint16_t)((s_head + 1U) % ESP_RX_RING_SIZE);
    if (next == s_tail) {          /* 追上读指针＝满了：丢这个新字节并记一笔，不覆盖还没读的 */
        s_rx_drop++;
        return;
    }
    s_ring[s_head] = b;            // 放下字节
    s_head = next;                 // 写指针前移
}

/* 作用：从环形缓冲取一个字节，取到返回 1，空返回 0 */
static int ring_pop(uint8_t *b)
{
    if (s_tail == s_head) return 0;   // 两个指针重合＝空的，没有字节可读
    *b = s_ring[s_tail];              // 取出最老的那个字节
    s_tail = (uint16_t)((s_tail + 1U) % ESP_RX_RING_SIZE);   // 读指针前移
    return 1;                         // 返回 1 表示取到了
}

/* ---------------- HAL 回调（中断上下文） ---------------- */
/* 作用：串口收到一个字节就进这个中断回调，存进缓冲再挂下一次接收 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    // 串口每收满 1 个字节就进这里（中断里跑，要快）
    if (huart->Instance == USART2) {
        ring_push(s_rx_byte);                          // 字节塞进环形缓冲
        HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1);   // 立刻挂上下一个字节的接收
    }
}

/* 作用：串口出错（如溢出）时重新挂上接收，否则从此收不到字节 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        /* 溢出错误(ORE)会让 HAL 把接收停掉，这里必须重新挂上，否则从此收不到字节 */
        s_rx_drop++;
        HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1);
    }
}

/* ---------------- 行解析 ---------------- */
/* 作用：把缓冲里的字节拼成一行行文本，逐行判断是不是等到了应答 */
static void esp_pump(void)
{
    uint8_t b;

    while (ring_pop(&b)) {
        if (b == '\r') continue;                    /* 只认 \n 作为行结束 */

        if (b == '\n') {
            // 收到换行＝一整行齐了
            if (s_line_len == 0) continue;   // 空行跳过

            s_line[s_line_len] = 0;          // 补字符串结尾
            s_line_len = 0;                  // 清零，准备接下一行

            strncpy(s_last_line, s_line, sizeof(s_last_line) - 1);   // 留一份最近的行
            s_last_line[sizeof(s_last_line) - 1] = 0;

            if (!s_quiet) {
                printf("[esp] rx: %s\r\n", s_line);  /* 模块说的每一行都打出来，方便调试 */
            }

            // 有些行不是回答我们的命令，而是模块主动报的状态（URC），顺手更新连接标志
            if (strstr(s_line, "+MQTTCONNECTED")) {
                s_connected = 1;             // 报"连上了"
            }
            if (strstr(s_line, "+MQTTDISCONNECTED") || strstr(s_line, "WIFI DISCONNECT")) {
                s_connected = 0;             // 报"掉线了"
            }
            /* "busy p..." = 模块正忙，刚发的命令被它丢了 */
            if (strstr(s_line, "busy p")) {
                s_busy = 1;
            }

            // 看这一行是不是我们在等的应答；只认第一次命中
            if (s_hit == 0) {
                if (s_want1 && strstr(s_line, s_want1)) {
                    s_hit = 1;               // 命中第一个期望应答
                } else if (s_want2 && strstr(s_line, s_want2)) {
                    s_hit = 2;               // 命中第二个
                } else if (strstr(s_line, "ERROR") || strstr(s_line, "FAIL")) {
                    s_hit = 3;                          /* 明确失败，不用等超时了 */
                }
            }
            continue;
        }

        // 普通字符：拼进当前行；行太长了（比如命令回显）就整行丢掉
        if (s_line_len < ESP_LINE_MAX - 1) {
            s_line[s_line_len++] = (char)b;
        } else {
            s_line_len = 0;                             /* 超长行（如回显）直接丢弃 */
        }
    }
}

/* 作用：发新命令前把旧回话清空，免得把上一句的应答当成这一句的 */
static void esp_flush_rx(void)
{
    // 发新命令前把缓冲里残留的旧字节全丢掉，免得误当成这条命令的应答
    uint8_t b;
    while (ring_pop(&b)) { }
    s_line_len = 0;
    s_hit = 0;
}

/* ---------------- 发送 ---------------- */
/* 作用：把一条字符串从串口发出去，末尾自动补 \r\n（AT 指令的结束符） */
static void esp_send_raw(const char *s)
{
    // AT 指令必须以 \r\n 结尾，模块才认
    HAL_UART_Transmit(&huart2, (uint8_t *)s, (uint16_t)strlen(s), 500);
    HAL_UART_Transmit(&huart2, (uint8_t *)"\r\n", 2, 100);
}

/* 作用：把发出的命令打到串口，太长的只打前 47 个字符免得刷屏 */
static void esp_log_tx(const char *s)
{
    char head[48];
    unsigned n = (unsigned)strlen(s);

    if (n < sizeof(head)) {
        printf("[esp] tx: %s\r\n", s);   // 短指令整条打出来
    } else {
        // 长的（发 JSON 那种）只打前 47 个字符，不然串口每秒刷一大屏
        memcpy(head, s, sizeof(head) - 1);
        head[sizeof(head) - 1] = 0;
        printf("[esp] tx: %s... (%u bytes)\r\n", head, n);
    }
}

/* ---------------- 等待应答 ---------------- */
/* 作用：发完命令后等回话，命中期望的词就返回；1=ack1 2=ack2 3=报错 0=超时 */
static uint8_t esp_wait(const char *ack1, const char *ack2, uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();   // 记下开始等的时刻

    // 告诉行解析函数：我在等这两个词，看到了就把 s_hit 置上
    s_want1 = ack1;
    s_want2 = ack2;
    s_hit = 0;
    s_busy = 0;

    // 一直解析回话，直到命中应答或者超时
    while ((HAL_GetTick() - t0) < timeout_ms) {
        esp_pump();                // 把缓冲里的字节解析成行、做匹配
        if (s_hit) break;          // 命中了（成功/失败都算），跳出
        /* 模块喊"忙"＝命令被丢，不用等满超时；留 400ms 给它把迟到的应答吐出来 */
        if (s_busy && (HAL_GetTick() - t0) > 400) break;
        vTaskDelay(pdMS_TO_TICKS(10));      /* 歇 10ms 让出 CPU，采样任务照常跑 */
    }

    s_want1 = NULL;   // 等完了，清空期望，免得影响下次
    s_want2 = NULL;
    return s_hit;     // 0=超时没等到，1/2=命中，3=模块报错
}

/* 作用：发一条命令并等应答，模块喊"忙"把命令丢了就自动重发，最多 3 次 */
static uint8_t esp_cmd(const char *cmd, const char *ack1, const char *ack2, uint32_t timeout_ms)
{
    uint8_t r = 0;
    uint8_t attempt;

    /*
     * 模块在忙（回 "busy p..."）时会把新来的命令整条丢掉，而且往往过一会儿才吐出
     * 上一条命令的 "OK"。那就会出现"我拿到了 OK，但下一条命令立刻 ERROR"的假成功。
     * 所以：超时且期间见过 busy p... → 等 400ms 重发本次命令，最多 3 次。
     */
    for (attempt = 0; attempt < 3; attempt++) {
        esp_flush_rx();
        s_busy = 0;

        if (strstr(cmd, "CWJAP")) {
            /* 不要把 WiFi 密码打到串口 */
            printf("[esp] tx: AT+CWJAP=\"%s\",\"******\"\r\n", WIFI_SSID);
        } else if (attempt == 0) {
            esp_log_tx(cmd);                 /* 重发时不再刷屏 */
        }

        esp_send_raw(cmd);
        r = esp_wait(ack1, ack2, timeout_ms);

        if (r != 0)   break;                 /* 有明确应答（成功或 ERROR）就结束 */
        if (!s_busy)  break;                 /* 超时且模块没喊忙 = 真没回，别死等 */

        printf("[esp] module busy, resend (%u/3)\r\n", (unsigned)(attempt + 1));
        vTaskDelay(pdMS_TO_TICKS(400));
    }
    return r;
}

/* 作用：打印失败原因，连带模块最后说的话和丢字节数，排错用 */
static void esp_fail(const char *where, const char *hint)
{
    printf("[esp] FAIL@%s: %s | last rx: \"%s\" | drop=%lu\r\n",
           where, hint, s_last_line, (unsigned long)s_rx_drop);
}

/*
 * 等模块就绪并确认 AT 通道可用。
 * 为什么需要它：ESP-AT 在上电启动 / 正在执行上一条命令时会回 "busy p..."，
 * 此时立刻发 AT 只会拿到这一行，然后我们误判成"接线坏了"。
 * 所以这里改成：每 500ms 补发一次 AT，直到拿到 OK 或 ready，最多等 budget_ms。
 */
static int esp_ping(uint32_t budget_ms)
{
    uint32_t t0 = HAL_GetTick();
    uint8_t  r;

    while ((HAL_GetTick() - t0) < budget_ms) {
        esp_flush_rx();
        esp_send_raw("AT");
        r = esp_wait("OK", "ready", 500);
        if (r == 1 || r == 2) {
            /* 只有真的等过才打印，否则每次"确认空闲"都刷一行会很吵 */
            if ((HAL_GetTick() - t0) > 300) {
                printf("[esp] module alive after %lu ms\r\n",
                       (unsigned long)(HAL_GetTick() - t0));
            }
            return 1;
        }
    }
    return 0;
}

/*
 * 硬件"软复位"兜底：模块卡在透传/长命令里时，AT 永远等不到应答。
 *   1) 先发 +++ 退出透传（前后必须静默 >1s，且不能带回车换行）；
 *   2) 再发 AT+RST 让模块自己重启 —— 但 AT+RST 本身也可能因为"忙"被丢掉，
 *      所以这里要确认拿到 OK/ready，最多发 3 次。
 * 返回值：1=确认被受理，0=三次都没人理。
 */
static int esp_recover(void)
{
    uint8_t  attempt;
    uint8_t  ok = 0;
    uint32_t t0;

    printf("[esp] recover: escape +++ , then AT+RST\r\n");
    s_quiet = 1;

    vTaskDelay(pdMS_TO_TICKS(1200));      /* +++ 前必须先有 >1s 静默，否则被当成普通数据 */
    esp_flush_rx();
    HAL_UART_Transmit(&huart2, (uint8_t *)"+++", 3, 100);   /* 注意：不带 \r\n */
    vTaskDelay(pdMS_TO_TICKS(1200));                        /* 同理，后面也要静默 */
    esp_flush_rx();

    for (attempt = 0; attempt < 3 && !ok; attempt++) {
        s_want1 = "ready";     /* 只认 "ready"：模块真正重启完成时一定会打印它 */
        s_want2 = NULL;
        s_hit   = 0;
        esp_send_raw("AT+RST");

        t0 = HAL_GetTick();
        while ((HAL_GetTick() - t0) < 4000) {
            esp_pump();
            if (s_hit) { ok = 1; break; }
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        s_want1 = NULL;
        s_want2 = NULL;
        if (!ok) vTaskDelay(pdMS_TO_TICKS(300));
    }

    /* 复位后模块会刷一堆启动信息，让它说完再往下走 */
    t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < 1500) {
        esp_pump();
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    esp_flush_rx();
    s_quiet = 0;
    printf("[esp] recover %s\r\n", ok ? "ok (module reset)" : "NOT confirmed");
    return ok ? 1 : 0;
}

/*
 * 恢复出厂：AT+RESTORE。
 * 为什么需要它：这版固件的 MQTTUSERCFG 一旦客户端配置过就永远回 ERROR，
 * 只能用"把模块恢复出厂"来抹掉。会清空模块里存的 WiFi，但我们每次都会 CWJAP，无所谓。
 */
static int esp_factory_reset(void)
{
    uint32_t t0;
    uint8_t  ok = 0;

    printf("[esp] factory reset (AT+RESTORE)\r\n");
    s_quiet = 1;
    esp_flush_rx();

    s_want1 = "ready";
    s_want2 = NULL;
    s_hit   = 0;
    esp_send_raw("AT+RESTORE");

    t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < 8000) {
        esp_pump();
        if (s_hit == 1) { ok = 1; break; }   /* ready = 确实重置并重启了 */
        if (s_hit == 3) { break; }           /* ERROR = 这个固件不认这命令，别干等 */
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    s_want1 = NULL;
    s_want2 = NULL;

    t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < 1500) {    /* 让它把启动信息刷完 */
        esp_pump();
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    esp_flush_rx();
    s_quiet = 0;
    printf("[esp] factory reset %s\r\n", ok ? "ok" : "NOT confirmed");
    return ok ? 1 : 0;
}

/*
 * 确保 AT 通道可用（三级）：
 *   短轮询 → 软复位(+++/AT+RST) → 恢复出厂(AT+RESTORE)
 * 全失败只可能是接线/供电，或者模块彻底卡死（需要断电或接 RST 脚）。
 */
static int esp_bringup(void)
{
    if (esp_ping(6000)) return 1;

    printf("[esp] no AT response, try soft reset\r\n");
    esp_recover();
    if (esp_ping(6000)) return 1;

    printf("[esp] still no AT response, try factory reset\r\n");
    esp_factory_reset();
    if (esp_ping(8000)) return 1;

    if (strstr(s_last_line, "busy p")) {
        esp_fail("AT", "module stuck in 'busy p...'. Unplug power 3s, or wire ESP RST to a spare GPIO (PB0)");
    } else {
        esp_fail("AT", "no response. check PA2->ESP RX, PA3<-ESP TX, common GND, CH_PD to 3.3V, supply >=300mA");
    }
    return 0;
}

/* ---------------- 对外接口（app_tasks.c 调的就是下面这些） ---------------- */
/* 作用：打开串口接收中断，让 ESP 说的每个字节都能进来 */
void ESP8266_Init(void)
{
    // 打开串口接收中断，让 ESP 说的每个字节都能进 ring 缓冲。
    // 优先级设 6：数值比 FreeRTOS 的系统调用上限 5 大，中断里调 HAL 才安全
    HAL_NVIC_SetPriority(USART2_IRQn, 6, 0);   /* 数值 >= configMAX_SYSCALL(5) 才能调用 HAL */
    HAL_NVIC_EnableIRQ(USART2_IRQn);
    HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1);   // 挂上第一个字节的接收
}

/* 作用：告诉通信任务现在连没连上云端 */
int ESP8266_IsConnected(void)
{
    return s_connected ? 1 : 0;
}

/* 作用：发布失败时把连接标志清掉，让下一轮重新连接 */
void ESP8266_MarkDisconnected(void)
{
    s_connected = 0;
}

/* ---------------- 连接流程的分解步骤 ---------------- */

/* 让 ESP 连上 WiFi：关回显、设成 Station 模式、发账号密码入网 */
static int esp_wifi_join(void)
{
    char    buf[160];
    uint8_t r;

    esp_cmd("ATE0", "OK", NULL, 1500);        /* 关回显，不然发的命令会被回显一遍干扰解析 */
    esp_cmd("AT+CWMODE=1", "OK", NULL, 2000); /* 设成 Station（客户端）模式 */

    // 拼出 AT+CWJAP="热点名","密码"。连新热点回 WIFI GOT IP，连过的直接回 OK，
    // 两种都算连上了
    snprintf(buf, sizeof(buf), "AT+CWJAP=\"%s\",\"%s\"", WIFI_SSID, WIFI_PASS);
    r = esp_cmd(buf, "WIFI GOT IP", "OK", 25000);
    if (r != 1 && r != 2) {
        esp_fail("CWJAP", "join AP failed. check SSID/PASS, must be 2.4GHz");
        return 0;
    }
    printf("[esp] wifi ok\r\n");

    /* 热点网段会变，这行能立刻看出"模块和 Broker 是不是同一网段" */
    esp_cmd("AT+CIPSTA?", "OK", NULL, 2000);

    /* 刚拿到 IP 时模块内部还在收尾（DHCP/ARP），立刻配 MQTT 容易被拒，缓一拍 */
    vTaskDelay(pdMS_TO_TICKS(500));
    return 1;
}

/* 配置 MQTT 客户端 0。注意用户名/密码不能是空字符串，这版固件会拒绝 */
static int esp_mqtt_cfg(void)
{
    char buf[160];

    // 告诉模块客户端编号、ID、MQTT 用户名密码。这版固件要求用户名密码不能是
    // 空串，所以 app_config.h 里必须配上
    snprintf(buf, sizeof(buf),
             "AT+MQTTUSERCFG=0,1,\"%s\",\"%s\",\"%s\",0,0,\"\"",
             NODE_ID, MQTT_USER, MQTT_PASS);
    return (esp_cmd(buf, "OK", NULL, 5000) == 1) ? 1 : 0;
}

/* 释放模块里残留的 MQTT 客户端（官方文档给的重配前必做动作）。不认这命令就回 ERROR，忽略即可 */
static void esp_mqtt_clean(void)
{
    esp_cmd("AT+MQTTCLEAN=0", "OK", NULL, 6000);
}

/*
 * 连 Broker。返回 1=成功，3=模块直接拒绝（参数/状态问题），0=超时（网络/Broker 问题）。
 * 末位 0 = 关掉模块内自动重连：开着它时 Broker 一挂，模块就一直在后台重连，
 * AT 解析器长期 busy，下次烧录后连 AT 都发不进去（就是之前那 7 秒 busy p...）。
 * 重连交给 CommTask 的 1Hz 发布失败检测来做，更可控。
 */
/* ---------------- Broker 地址自选 ---------------- */

/* 候选列表：按顺序试，第一个能 ping 通的就是它 */
static const char *const s_broker_candidates[] = { MQTT_HOST, MQTT_HOST_ALT, MQTT_HOST_ALT2 };
#define BROKER_N  (sizeof(s_broker_candidates) / sizeof(s_broker_candidates[0]))

static const char *s_broker = MQTT_HOST;      /* 上次连通的地址优先，正常情况只 ping 一次 */

static uint8_t esp_mqtt_conn(void)
{
    char    buf[160];
    uint8_t r;

    snprintf(buf, sizeof(buf), "AT+MQTTCONN=0,\"%s\",%d,0", s_broker, MQTT_PORT);
    r = esp_cmd(buf, "+MQTTCONNECTED", "OK", 20000);

    if (r == 3) {
        /* 有的固件只认 reconnect=1；被立刻拒就换回 1 再试一次，别让参数差异卡死 */
        printf("[esp] MQTTCONN(reconnect=0) rejected, retry with 1\r\n");
        snprintf(buf, sizeof(buf), "AT+MQTTCONN=0,\"%s\",%d,1", s_broker, MQTT_PORT);
        r = esp_cmd(buf, "+MQTTCONNECTED", "OK", 20000);
    }
    return (r == 1 || r == 2) ? 1 : r;
}

/* ping 一个主机（AT+PING 只阻塞几秒，不会像 CIPSTART 那样把解析器卡死几十秒）。
 * 注意：失败时模块回的是 "+PING:TIMEOUT" + ERROR，里面也含 "+PING"，所以只认 "OK"。 */
static int esp_ping_host(const char *ip)
{
    char buf[64];

    snprintf(buf, sizeof(buf), "AT+PING=\"%s\"", ip);
    return (esp_cmd(buf, "OK", NULL, 6000) == 1) ? 1 : 0;
}

/*
 * 选一个能 ping 通的 Broker。
 * 为什么需要：虚拟机重启后 IP 会变（静态别名掉了就变回 DHCP 地址），
 * 每次都改代码重烧不现实，让节点自己挑一个。
 */
static int esp_pick_broker(void)
{
    uint8_t i;

    if (esp_ping_host(s_broker)) {
        printf("[esp] broker %s ok\r\n", s_broker);
        return 1;
    }

    for (i = 0; i < BROKER_N; i++) {
        if (s_broker_candidates[i] == s_broker) continue;
        if (esp_ping_host(s_broker_candidates[i])) {
            s_broker = s_broker_candidates[i];
            printf("[esp] broker switched to %s\r\n", s_broker);
            return 1;
        }
    }

    printf("[esp] no broker reachable (tried %u addresses)\r\n", (unsigned)BROKER_N);
    return 0;
}

/* 作用：完整连接流程——探活、入网、选 Broker、配 MQTT，失败逐级自救；返回是否成功 */
int ESP8266_Connect(void)
{
    uint8_t r;
    uint8_t level;

    printf("[esp] --- connect start, broker candidates: %s / %s / %s ---\r\n",
           MQTT_HOST, MQTT_HOST_ALT, MQTT_HOST_ALT2);

    /* 1) 保证 AT 通道可用（必要时自动软复位 / 恢复出厂） */
    if (!esp_bringup()) {
        return 0;
    }

    /* 2) 入网 */
    if (!esp_wifi_join()) {
        return 0;
    }

    /* 2.1) 选一个能 ping 通的 Broker（虚拟机换 IP 后不用重新烧固件） */
    if (!esp_pick_broker()) {
        printf("[esp] skip MQTT: no broker on LAN\r\n");
        return 0;
    }

    /*
     * 3) 配 MQTT + 连接，失败就逐级升级自救：
     *    level 0：MQTTCLEAN + USERCFG（模块状态干净时一次就过）
     *    level 1：软复位（+++ / AT+RST）后重来
     *    level 2：恢复出厂（AT+RESTORE）后重来 —— 专治"客户端已存在导致
     *             USERCFG 永远 ERROR"这种僵死状态，这是最后手段
     *    只超时（0）不升级：那说明 Broker 或网络不通，复位模块没有意义。
     */
    for (level = 0; level < 3; level++) {
        if (level == 1) {
            printf("[esp] MQTT config rejected, escalate: soft reset\r\n");
            esp_recover();
            if (!esp_ping(8000) || !esp_wifi_join()) continue;
        } else if (level == 2) {
            printf("[esp] still rejected, escalate: factory reset\r\n");
            esp_factory_reset();
            if (!esp_ping(8000) || !esp_wifi_join()) continue;
        }

        /* 清掉残留客户端（不认这命令的固件会立刻回 ERROR，无副作用） */
        esp_mqtt_clean();
        if (!esp_ping(4000)) continue;

        if (!esp_mqtt_cfg()) {
            printf("[esp] MQTTUSERCFG rejected (level %u)\r\n", (unsigned)level);
            continue;
        }
        if (!esp_ping(3000)) continue;          /* 等配置真正落地，别抢下一条命令 */

        r = esp_mqtt_conn();
        if (r == 1) {
            s_connected = 1;
            printf("[esp] mqtt connected\r\n");
            return 1;
        }
        /* 0=超时 3=被拒：两种都升级（模块的 socket 层也可能卡住，复位一下往往就好） */
        printf("[esp] MQTTCONN failed (level %u, r=%u)\r\n", (unsigned)level, (unsigned)r);
    }

    /* 4) 没连上 → 再 ping 一次当前 Broker，把原因说清楚 */
    if (esp_ping_host(s_broker)) {
        esp_fail("MQTTCONN", "host answers ping but MQTT refused. check mosquitto listener/ACL/user-pass");
    } else {
        esp_fail("MQTTCONN", "broker now unreachable. check VM powered on / mosquitto running / same subnet");
    }
    return 0;
}

/* 等 ">" 提示符（PUBRAW 专用：模块发完 ">" 就等原始数据，不换行，行解析拿不到它） */
static int esp_wait_prompt(uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    uint8_t  b;

    while ((HAL_GetTick() - t0) < timeout_ms) {
        while (ring_pop(&b)) {
            if (b == '>') return 1;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    return 0;
}

/*
 * 发布 JSON。
 * 不用 AT+MQTTPUB：这版固件的 AT 命令行最大 256 字节，特征 JSON 拼出来 367 字节，直接 ERROR。
 * 改用 AT+MQTTPUBRAW=<id>,"<topic>",<len>,<qos>,<retain>：
 *   - 命令行很短，长度另外给，不受 256 限制；
 *   - 数据是原始字节，不用把 " 转义成 \"，省字节也不容易出错。
 * 流程：发命令 → 等 ">" → 发原始数据（不带 \r\n）→ 等 OK。
 */
int ESP8266_PublishJson(const char *topic, const char *json)
{
    char cmd[96];
    int  n = (int)strlen(json);

    if (n <= 0 || n > 2048) {
        printf("[esp] publish size invalid (%d)\r\n", n);
        return 0;   // 长度不对直接拒掉
    }

    // 命令里只写"我要发 n 字节"，数据本身下一步单独发
    snprintf(cmd, sizeof(cmd), "AT+MQTTPUBRAW=0,\"%s\",%d,0,0", topic, n);

    esp_flush_rx();   // 清掉旧回话
    s_busy = 0;
    esp_log_tx(cmd);
    esp_send_raw(cmd);

    // 模块回 ">" 就是"把数据发过来吧"，等到它才发数据
    if (!esp_wait_prompt(3000)) {
        printf("[esp] no '>' prompt, publish aborted\r\n");
        return 0;
    }

    // 把 JSON 原样从串口发出去（不带回车换行）
    HAL_UART_Transmit(&huart2, (uint8_t *)json, (uint16_t)n, 2000);

    // 发完再等一个 OK 确认模块真的发出去了
    return (esp_wait("OK", NULL, 6000) == 1) ? 1 : 0;
}

    /* ---- 二进制分块发布：Start -> Chunk x N -> End ---- */
static int s_binOpened = 0;

/* 作用：开始一帧二进制发布——发命令等 ">" 提示符，后面才能分块发数据 */
int ESP8266_PublishBinStart(const char *topic, int total_len)
{
    char cmd[96];

    if (total_len <= 0 || total_len > 2048) {
        printf("[esp] bin size invalid (%d)\r\n", total_len);
        return 0;
    }

    snprintf(cmd, sizeof(cmd), "AT+MQTTPUBRAW=0,\"%s\",%d,0,0", topic, total_len);

    esp_flush_rx();
    s_busy = 0;
    esp_log_tx(cmd);
    esp_send_raw(cmd);

    if (!esp_wait_prompt(3000)) {
        printf("[esp] no '>' prompt, bin publish aborted\r\n");
        return 0;
    }

    s_binOpened = 1;
    return 1;
}

/* 作用：发二进制帧中的一块数据（一帧太大要分几次发） */
int ESP8266_PublishBinChunk(const void *data, int len)
{
    // 一帧波形太大分几次发，这是其中的一块：没开过会话或长度不对就不发
    if (!s_binOpened || len <= 0) return 0;
    return (HAL_UART_Transmit(&huart2, (uint8_t *)data,
                              (uint16_t)len, 3000) == HAL_OK) ? 1 : 0;
}

/* 作用：所有块发完后收尾，等模块回 OK 确认整帧发出去了 */
int ESP8266_PublishBinEnd(void)
{
    // 所有块发完了，告诉模块收尾，等它回 OK
    if (!s_binOpened) return 0;
    s_binOpened = 0;
    return (esp_wait("OK", NULL, 6000) == 1) ? 1 : 0;
}

