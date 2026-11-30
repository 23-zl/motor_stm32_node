#ifndef __APP_CONFIG_H
#define __APP_CONFIG_H

#define NODE_ID          "motor_01"
#define TOPIC_FEATURE    "motor/node1/feature"
#define TOPIC_WAVE       "motor/node1/raw"

#define WIFI_SSID        "YOUR_WIFI_SSID"
#define WIFI_PASS        "YOUR_WIFI_PASSWORD"

/* Broker 地址候选（按顺序 ping，用第一个能通的）。
 * 留了三个位置方便多环境切换：主 broker + 两个备用。
 * 部署时把下面的占位符改成自己的地址即可。 */
#define MQTT_HOST        "YOUR_BROKER_IP"    /* 部署时改为你的 broker 公网 IP */
#define MQTT_HOST_ALT    "YOUR_BROKER_ALT1"     /* 备用 broker 地址 1（按需填写） */
#define MQTT_HOST_ALT2   "YOUR_BROKER_ALT2"   /* 备用 broker 地址 2（按需填写） */
#define MQTT_PORT        1883


/* MQTT 登录凭据：本版固件拒绝空字符串 ""，必须给非空值。
   Mosquitto 是 allow_anonymous true，这两个值随便填都会被接受。 */
#define MQTT_USER        "node"
#define MQTT_PASS        "YOUR_MQTT_PASSWORD"

/* 特征窗口长度。
 * 注意：C8T6 只有 20KB RAM。原方案 1024 点在 RawBlock(rawQueue) + Sensor/Feature
 * 任务本地缓冲三份拷贝下必然溢出。这里统一为 256 点（500Hz 下约 0.5s 窗口）。
 * 所有代码必须用本宏，禁止再写死 1024/512。 */
#define FEATURE_WINDOW   256
#define MPU6050_ADDR     (0x68 << 1)

/* 温度校准偏置（℃）：芯片发热/兼容片系数差异导致的固定偏差用它修正。
 * 校准方法：芯片冷机（断电静置后刚上电）时的串口 Traw 视为室温，
 * 按 T = Traw/333.87+21（或 /340+36.53）算出计算值，用室温减去它即为本值。 */
#define TEMP_CAL_OFFSET  0.0f

#endif
