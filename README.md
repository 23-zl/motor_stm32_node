# 工业电机状态监测与预测性维护系统

> 从传感器到云端的完整物联网系统。STM32 采集振动，提取特征后经 MQTT 上云，云端完成存储、告警、可视化和基于 CWRU 数据集的故障诊断。固件、Linux 应用层、云端、算法全部独立完成。

**关键词**：STM32F103 · FreeRTOS · ESP8266 · MQTT · Linux C · Python · SQLite · 随机森林 · systemd

---

## 它能干什么

板子接一台电机，实时采三轴振动。云端网页能看到：

- 当前振动烈度、三轴时域/频域特征、温度
- 按 ISO 10816-1 和设备自身健康基线判定的告警等级
- 历史曲线、原始波形
- 点"诊断"按钮，调用模型判断轴承是否有故障、是哪一类

[在线演示](http://101.35.157.84:8000)（服务器可能已下线，代码和截图在此仓库）

![混淆矩阵](ml/confusion_matrix.png)

---

## 系统架构

```mermaid
flowchart LR
    A[MPU6050<br/>三轴加速度+温度] -->|I2C| B[STM32F103<br/>500Hz 采样<br/>时域/频域特征]
    B -->|UART AT 指令| C[ESP8266<br/>WiFi+MQTT]
    C -->|MQTT 1883| D[Mosquitto<br/>Broker]
    D -->|订阅| E[collector.py<br/>SQLite 落盘<br/>告警判定]
    D -->|本地实验| F[Linux C 网关<br/>MQTT→FIFO→Python]
    E -->|HTTP 8000| G[浏览器仪表盘]
    E -->|转发| H[诊断服务 8100<br/>随机森林]
```

**本地 Linux 网关**是前期验证跨进程数据管道的原型（C 进程写 FIFO，Python 进程读），后来云端方案跑通后作为可选路径保留。

---

## 关键结果

| 模块 | 结果 |
|---|---|
| 数据链路 | 连续运行 30 分钟丢包率 **0.13%** |
| 特征一致性 | 15 项时域特征固件实现与 Python 参考逐项比对通过 |
| 故障诊断 | CWRU 四分类：随机划分 100%，**跨负载留出 99.3%** |
| 防数据泄露 | 仅用 9 个故障频率特征做消融实验仍有 99.3%，证明模型不是靠负载信息"作弊" |
| 告警逻辑 | ISO 10816-1 绝对阈值 + 自适应健康基线（中位数 + 稳健σ，3/8/20σ 三级） |
| 稳定性 | ESP8266 AT 状态机自愈、Linux 网关断连不崩溃 + 自动恢复、systemd 崩溃拉起 |
| 资源约束 | STM32F103 仅 20KB RAM，256 点窗口 + 三轴共用 FFT 缓冲压到 2KB |

---

## 几个值得说的技术决策

**1. 为什么采样率是 500Hz 而不是 1kHz？**

MPU6050 加速度计在 DLPF 关闭时可达 4kHz，本项目配 `SMPLRT_DIV=1` 分频到 500Hz，DLPF 设 184Hz 做抗混叠。电机 1X/2X/3X 转频只有几十 Hz，500Hz 足够，还能给 20KB RAM 和 I2C 带宽留余量。

**2. 为什么特征要算两遍循环？**

先算均值和标准差，再算峭度。一遍算需要在线算法且累加误差大，两遍循环在 256 点上代价可忽略，结果更稳。

**3. 为什么云端诊断用 12kHz 而不是板子的 500Hz？**

轴承缺陷的周期性冲击调制在 2~5kHz 共振带上，500Hz 采样根本看不到。诊断走共振解调：带通 → Hilbert 包络 → 包络谱，在 BPFO/BPFI/BSF 及倍频处取幅值。这是 CWRU 数据集的原生采样率决定的，不能迁就板子。

**4. 为什么不用 printf("%f")？**

Keil MicroLIB 不支持浮点格式化。写了个 `fmt_fixed()` 手动拼小数：乘倍数取整，拆整数部分和小数部分分别打印。

**5. 为什么训练和服务 import 同一份特征代码？**

避免训练/线上特征漂移——这是最容易踩又最难查的坑。

---

## 目录导航

| 目录 | 内容 | 从哪看起 |
|---|---|---|
| `Core/Inc/app_config.h` | 所有可配置参数（窗口长度、量程、broker、凭据占位符） | 读懂全局从这里开始 |
| `Core/Src/app_tasks.c` | FreeRTOS 四个任务的创建和分工 | 系统主干 |
| `Core/Src/features.c` | 15 项时域特征 | 算法侧入口 |
| `Core/Src/fft.c` | 频域特征（基 2 FFT） | 算法侧 |
| `Core/Src/esp8266.c` | AT 指令状态机、环形缓冲、自愈 | 最长的文件，通信核心 |
| `edge/collector.py` | MQTT 订阅、SQLite、HTTP API、告警 | 云端中枢 |
| `ml/extract_features.py` | 共振解调、故障频率特征 | 诊断算法 |
| `ml/train_model.py` | 随机森林训练、跨负载验证、消融实验 | 模型评估 |
| `docs/DEPLOY.md` | 云服务器部署踩坑记录 | 想复现时看 |

---

## 本地复现

**固件**（Keil MDK-ARM）：
1. 打开 `MDK-ARM/motor_stm32_node.uvprojx`
2. 修改 `Core/Inc/app_config.h` 里的 `YOUR_WIFI_SSID`、`YOUR_WIFI_PASSWORD`、`YOUR_BROKER_IP`
3. 编译烧录

**云端**（Ubuntu 22.04）：
```bash
# MQTT broker
sudo apt install -y mosquitto mosquitto-clients
sudo systemctl enable --now mosquitto

# 数据采集服务
cd edge
pip install paho-mqtt
python3 collector.py

# 诊断服务（可选）
cd ml
pip install numpy scipy scikit-learn joblib
python3 serve_model.py
```

浏览器打开 `http://<你的服务器IP>:8000`。

完整部署记录（含 systemd、权限、踩坑）见 [docs/DEPLOY.md](docs/DEPLOY.md)。

---

## 说明

- 所有 WiFi / MQTT 密码、服务器 IP 均已替换为 `YOUR_XXX` 占位符，部署时按自己的环境填写。
- CWRU 轴承数据集可从 [Case Western Reserve University 官网](https://csegroups.case.edu/bearingdatacenter/home) 免费下载，本仓库不含原始数据（约 55MB）；`ml/cwru_env.csv`、`ml/features.csv` 是提取好的特征，可直接跑训练。
- Keil 编译产物、缓存、运行时数据库均不在仓库内，只有源码。
