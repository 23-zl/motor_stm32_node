#ifndef ESP8266_H
#define ESP8266_H

#include "main.h"

/*
 * ESP-01S (ESP-AT v2.x) 驱动：USART2 + 中断接收 + 环形缓冲
 *
 * 旧实现是"阻塞单字节轮询读"，任务被 SensorTask 抢占时会丢字节，
 * 导致 WIFI GOT IP / OK 这类多字节应答匹配不上。现在改为：
 *   中断把每个字节塞进环形缓冲 -> 任务侧按行解析 -> 匹配应答 / 处理 URC
 */

/* 调度器启动前调用一次：使能 USART2 中断并开始接收 */
void ESP8266_Init(void);

/* WiFi + MQTT 是否已连接（收到 URC 掉线消息时自动清零） */
int  ESP8266_IsConnected(void);
void ESP8266_MarkDisconnected(void);

/* 建立 WiFi + MQTT 连接；成功 1，失败 0（失败原因会打印到串口） */
int  ESP8266_Connect(void);

/* 发布一条 JSON 到指定 topic；成功 1，失败 0 */
int  ESP8266_PublishJson(const char *topic, const char *json);

int  ESP8266_PublishBinStart(const char *topic, int total_len);
int  ESP8266_PublishBinChunk(const void *data, int len);
int  ESP8266_PublishBinEnd(void);


#endif
