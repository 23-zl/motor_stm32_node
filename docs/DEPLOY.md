# 云端部署记录

部署日期：2026-11-23。那天从买服务器到手机流量打开仪表盘，整个过程一个晚上走完，
中间踩了几个坑都记在后面了。

## 为什么要上云

原来的链路是板子发 MQTT 到我电脑里的 VMware 虚拟机，电脑一关整个系统就没了，
面试官也没法亲眼看到页面。所以把 broker 和 collector 搬到云服务器上，
板子直接把数据发到公网，任何人随时都能打开看。

现在的样子：

板卡(STM32F103 + MPU6050 + ESP8266)
        │  MQTT over 公网
        ▼
腾讯云 CVM 2核2G (Ubuntu 22.04, YOUR_SERVER_IP)
  ├─ mosquitto        :1883   密码认证，systemd 拉起
  ├─ motor-collector  :8000   订阅 motor/#，存 SQLite，带网页仪表盘
  └─ motor-ml         :8100   CWRU 随机森林推理，只绑 127.0.0.1，由 collector 内部转发

虚拟机没删。gateway.c 那套 FIFO 网关链路还在里面，把 broker 地址改回
YOUR_LOCAL_IP 就能复现 S2 的演示，留着当本地实验环境。

## broker 部分

腾讯云免费试用领的轻量套餐（实名认证就行，没用信用卡）。系统选的 Ubuntu 22.04。

装 mosquitto、建密码、写配置、设自启：

    bash
apt install -y mosquitto mosquitto-clients
mosquitto_passwd -c -b /etc/mosquitto/passwd node '<密码>'
cat > /etc/mosquitto/conf.d/motor.conf << 'EOF'
listener 1883 0.0.0.0
allow_anonymous false
password_file /etc/mosquitto/passwd
EOF
systemctl enable --now mosquitto


密码这里有个教训：第一次用交互式的 `mosquitto_passwd -c`，密码是盲打的，
结果自己在 SSH 里用同密码订阅直接 not authorised——录入时打错了都不知道错在哪。
后来改用 `-b` 非交互模式，把密码当参数传进去，杜绝手误。

安全组在腾讯云控制台加的，放行了 1883、8000、8100 三个 TCP 端口。
当时只用到 1883，另外两个是顺手一起加了，省得后面再回来点界面。

## 固件部分

改 `Core/Inc/app_config.h` 里的 MQTT_HOST 指向云服务器公网 IP，密码跟 broker 对齐，
Keil 全量重编烧录。板子复电后十几秒（ESP8266 连 WiFi 的时间），在服务器上
`mosquitto_sub -h 127.0.0.1 -t 'motor/#' -v` 就能看到 feature JSON 和 /raw 二进制帧了。
看到乱码不用慌，那是波形帧本来就不是文本。

## collector 和模型服务上云

目录布局，edge 和 ml 平级放（collector 会按 `edge/../ml` 找混淆矩阵图片，
这个相对关系不能破坏）：


/opt/motor_pdm/
  ├─ venv/     虚拟环境：paho-mqtt、sklearn、scipy、numpy、joblib、matplotlib
  ├─ edge/     collector.py、index.html、tools/demo_signals.json、data.db
  └─ ml/       serve_model.py、extract_features.py、train_model.py、
               model.joblib、cwru_env.csv、confusion_matrix.png


传文件用的 scp，**必须在 Windows 那边跑**——我第一次在 SSH 窗口里敲 scp，
服务器上根本没有 D 盘，它把 `D:` 当主机名解析，报了个哭笑不得的错。
另外注意 `serve_model.py` import 了 `train_model.py`（借它的 load_data 和标签定义），
所以训练脚本和特征表 csv 也要一起传，不只是传模型文件。

collector 原来写死了虚拟机的 broker 地址和旧密码，服务器上 sed 改两行就行：
host 改 127.0.0.1（它和 broker 在同一台机器），密码改成 broker 的。

两个服务都注册成 systemd 常驻，崩了 3 秒后自动拉起，开机自启。
`motor-collector.service` 长这样（motor-ml 同理，换路径和描述）：

    ini
[Unit]
Description=Motor PDM collector (MQTT -> SQLite + dashboard :8000)
After=network-online.target mosquitto.service
Wants=network-online.target

[Service]
WorkingDirectory=/opt/motor_pdm/edge
ExecStart=/opt/motor_pdm/venv/bin/python /opt/motor_pdm/edge/collector.py
Restart=always
RestartSec=3

[Install]
WantedBy=multi-user.target


    bash
systemctl daemon-reload && systemctl enable --now motor-collector motor-ml


## 验证

- `systemctl status motor-collector motor-ml`，两个都 active
- `curl -s http://127.0.0.1:8100/health` 返回 `"ok": true`
- 浏览器开 `http://YOUR_SERVER_IP:8000`，最后手机关 WiFi 用流量开同一个地址，
  能看到实时曲线——这一步过了才算真的上线

## 遇到的坑

1. apt 装包时弹紫色 needrestart 界面问要不要重启服务，一开始以为是报错。
   其实选 Ok 回车就行，新服务器随便重启。
2. 服务器输出中文全是乱码，是镜像 locale 没配好：`locale-gen en_US.UTF-8`
   加 `update-locale`，重连一次 SSH 解决，顺便 apt 改输出英文，更省心。
3. motor-ml 起不来，反复 auto-restart。看 journalctl 是 matplotlib 缺失——
   `train_model.py` 间接 import 了它，我在 Windows 上早装过所以没想起来，
   云端是全新环境。venv 里补装完就好。
4. 从网页复制命令到终端，把富文本的 HTML 标签也粘进去了，命令直接面目全非。
   以后只从代码块复制。

## 没做但值得做的

- 8000 端口的仪表盘目前没有登录鉴权，等于公网裸奔。演示期先接受，
  正经做法是套一层反向代理加 Basic Auth，或者上 HTTPS。
- MQTT 还是明文传输，broker 密码也明文写在固件配置里。更稳的方案是 8883 + TLS，
  每块板子发独立凭证，服务端再做主题白名单。
- 现在是单机部署，broker 挂了就全挂。真要生产化，得考虑 broker 主备或者
  前面加消息队列削峰。
