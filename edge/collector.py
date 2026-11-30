#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""跑在云服务器上的接收程序：收板子发来的数据、存起来、把网页发给浏览器。

用法：python collector.py [--host  brokers地址] [--http-port 8000]

它同时干三件事：
  1. 竖着耳朵听 MQTT（订阅 motor/#），板子发一条它就收一条；
  2. 收到的东西一边存进 data.db（为了画历史曲线），一边放内存里（为了网页秒开）；
  3. 起一个网页服务在 8000 端口，你手机浏览器打开的就是它发的页面。

另外还兼职判报警（拿振动值和健康基线比）和转发诊断请求给 8100 那个模型服务。
"""
import argparse, json, math, os, socket, sqlite3, struct, threading, time
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import paho.mqtt.client as mqtt

MQTT_HOST, MQTT_PORT = "YOUR_BROKER_IP", 1883
MQTT_USER, MQTT_PASS = "YOUR_MQTT_USER", "YOUR_MQTT_PASSWORD"
TOPIC_FILTER = "motor/#"
HTTP_PORT = 8000
DB_PATH = Path(__file__).parent / "data.db"
RING_MAX = 600                      # 内存里保留最近 600 条（1Hz ≈ 10 分钟）
# ---- 振动烈度分级：ISO 10816-1 Class I（≤15 kW 小型机组，刚性安装）----
# 标准给的是速度有效值 mm/s：A≤0.71 | B≤1.8 | C≤4.5 | D>4.5
# 本系统只有加速度，按 a[g] = v × 2πf / 9810 换算，取 f=30 Hz（1800 rpm）作参考
ISO_EDGE = (0.0136, 0.0346, 0.0865)   # A/B、B/C、C/D 分界，单位 g
LEVEL_NAME = ("A 良好", "B 可接受", "C 注意", "D 危险")
BASE_MIN_N = 60                       # 60 条（约 1 分钟）就够起步
BASE_CHECK = 15                       # 每 15 秒重算一次
BASE = {"g": None, "sd": None, "ts": 0.0}   # 健康基线：中位数 + 稳健标准差


WAVE_MAX = 6                        # 内存里保留最近 6 帧波形（0.2Hz ≈ 30 秒）
wave_ring = []                      # 每帧 = {"seq","tick","n","axes":[[x...],[y...],[z...]]}

# ---- 云端诊断模型（ml/serve_model.py，独立进程，默认 8100 端口）----
# 分工：边缘 500Hz 做带宽内的烈度监测；12kHz 包络谱诊断在 PC 侧跑。
# 两者不在一层，因为 500Hz 采样物理上采不到 2~5kHz 的轴承共振带。
DIAG_URL = os.environ.get("DIAG_URL", "http://127.0.0.1:8100")
EDGE_DIR = Path(__file__).parent
DEMO_JSON = EDGE_DIR / "tools" / "demo_signals.json"
CM_PNG = EDGE_DIR.parent / "ml" / "confusion_matrix.png"


lock = threading.Lock()
ring = []
stats = {"count": 0, "last_rx": 0.0, "errors": 0, "connected": False}
db = None


# 建数据库表：已有就跳过，老库缺频域列就补上，不丢历史数据
def init_db():
    global db
    db = sqlite3.connect(DB_PATH, check_same_thread=False)
    db.execute("""CREATE TABLE IF NOT EXISTS features (
        id INTEGER PRIMARY KEY AUTOINCREMENT,
        node TEXT NOT NULL, ts_dev INTEGER,
        recv_ts TEXT NOT NULL, epoch REAL NOT NULL, temp REAL,
        rms_x REAL, rms_y REAL, rms_z REAL,
        peak_x REAL, peak_y REAL, peak_z REAL,
        kurt_x REAL, kurt_y REAL, kurt_z REAL,
        crest_x REAL, crest_y REAL, crest_z REAL,
        shape_x REAL, shape_y REAL, shape_z REAL,
        raw TEXT NOT NULL, alarm INTEGER NOT NULL DEFAULT 0)""")
    db.execute("CREATE INDEX IF NOT EXISTS idx_features_epoch ON features(epoch)")
    # 老库升级：补上频域特征列（已有则跳过，不破坏历史数据）
    # 查一下表里现在有哪些列
    cols = {r[1] for r in db.execute("PRAGMA table_info(features)")}
    for name in ("fdom_x", "fdom_y", "fdom_z", "famp_x", "famp_y", "famp_z",
                 "h2_x", "h2_y", "h2_z", "h3_x", "h3_y", "h3_z",
                 "fc_x", "fc_y", "fc_z"):
        if name not in cols:
            # 缺哪列补哪列（老数据库升级用，已有的数据不受影响）
            db.execute("ALTER TABLE features ADD COLUMN %s REAL" % name)
        # 波形原始帧：三轴各 256 点 int16，以 BLOB 二进制存（一帧 6KB，比逐点存省 90% 空间）
    db.execute("""CREATE TABLE IF NOT EXISTS raw_wave (
        id INTEGER PRIMARY KEY AUTOINCREMENT,
        node TEXT NOT NULL, seq INTEGER, tick INTEGER,
        recv_ts TEXT NOT NULL, epoch REAL NOT NULL,
        x BLOB, y BLOB, z BLOB)""")

    db.commit()


# 从报文里安全取一个值：取不到就返回 None，不让一条坏数据弄崩整个接收
def axis_get(p, axis, key):
    try:
        return float(p[axis][key])
    except (KeyError, TypeError, ValueError):
        return None


def update_baseline(now):
    """记下这台电机「正常时抖多少」，作为后面判报警的参照线"""
    # 每 15 秒才算一次，太勤了没必要
    if now - BASE["ts"] < BASE_CHECK:
        return
    BASE["ts"] = now
    try:
        # 从数据库取最近 30 分钟的记录（1800 秒）
        rows = db.execute(
            "select rms_x, rms_y, rms_z from features "
            "where epoch > ? order by id desc limit 6000",
            (now - 1800,)).fetchall()
    except sqlite3.Error:
        return
    if len(rows) < BASE_MIN_N:
        return   # 样本太少，算出来的基线不可信
    # 每条记录的三轴合成一个"振动大小"，排序后取中间那个当正常值。
    # 用中位数而不是平均值，是因为偶尔的冲击不会把它带偏
    mags = sorted(math.sqrt(sum((v or 0.0) ** 2 for v in r)) for r in rows)
    n = len(mags)
    med = mags[n // 2]
    # 波动范围用 84% 和 16% 两个位置的差的一半来估（稳健标准差），
    # 同样是为了不被离群值影响
    sd = (mags[int(n * 0.84)] - mags[int(n * 0.16)]) / 2.0
    old = BASE["g"]
    BASE["g"] = med
    BASE["sd"] = max(sd, 0.0005)   # 设个下限，免得数据太齐时 σ 算成 0 除不通
    if old is None or abs(med - old) > max(0.2 * old, 1e-9):  # 只在基线明显变动时提示
        print("[base] 健康基线 %.4f g（σ≈%.4f，%d 条样本）"
              % (med, BASE["sd"], n))



def classify(a):
    """a = 三轴矢量和的振动烈度（g）。返回 0=A 1=B 2=C 3=D。"""
    if not a:
        return 0
    lv = sum(1 for t in ISO_EDGE if a >= t)        # 绝对判据（ISO 10816）
    b, sd = BASE["g"], BASE["sd"] or 0.0
    if b and b > 1e-6:                             # 相对判据：偏离基线几个标准差
        if a >= b + 20 * sd:
            lv = 3
        elif a >= b + 8 * sd:
            lv = max(lv, 2)
        elif a >= b + 3 * sd:
            lv = max(lv, 1)
    return lv


def parse_wave(msg):
    """解析板上发来的二进制波形帧：
    12 字节头 ('M''W' ver axes n_lo n_hi seq_lo seq_hi tick[4B]) + 三轴各 n*2 字节 int16 小端。
    成功返回 True（进内存 ring + 落库），格式不对返回 False。"""
    p = msg.payload
    if len(p) < 12 or p[0:2] != b"MW":
        return False
    ver, axes = p[2], p[3]
    n = struct.unpack_from("<H", p, 4)[0]
    seq = struct.unpack_from("<H", p, 6)[0]
    tick = struct.unpack_from("<I", p, 8)[0]
    if ver != 1 or axes != 3 or len(p) != 12 + axes * n * 2:
        print("[wave] bad frame: ver=%d axes=%d len=%d expect=%d"
              % (ver, axes, len(p), 12 + axes * n * 2))
        return False
    vals = struct.unpack_from("<%dh" % (axes * n), p, 12)
    axes_data = [list(vals[a * n:(a + 1) * n]) for a in range(axes)]

    rec = {"seq": seq, "tick": tick, "n": n, "axes": axes_data, "ts_recv": time.time()}
    with lock:
        wave_ring.append(rec)
        if len(wave_ring) > WAVE_MAX:
            del wave_ring[: len(wave_ring) - WAVE_MAX]
        stats["wave_count"] = stats.get("wave_count", 0) + 1

    try:                                        # 落库：BLOB 一列一轴
        db.execute(
            "INSERT INTO raw_wave(node,seq,tick,recv_ts,epoch,x,y,z) VALUES(?,?,?,?,?,?,?,?)",
            (msg.topic, seq, tick,
             datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3],
             rec["ts_recv"],
             sqlite3.Binary(struct.pack("<%dh" % n, *axes_data[0])),
             sqlite3.Binary(struct.pack("<%dh" % n, *axes_data[1])),
             sqlite3.Binary(struct.pack("<%dh" % n, *axes_data[2]))))
        db.commit()
    except sqlite3.Error as e:
        print("[db] wave insert failed:", e)

    print("[wave] recv seq=%d tick=%dms n=%d x[min,max]=%d,%d"
          % (seq, tick, n, min(axes_data[0]), max(axes_data[0])))
    return True


# MQTT 连上 Broker 的回调：连上就订阅 motor/# 主题
def on_connect(c, u, f, rc, p):
    with lock:
        stats["connected"] = (rc == 0)
    if rc == 0:
        print(f"[mqtt] connected {MQTT_HOST}:{MQTT_PORT}, sub '{TOPIC_FILTER}'")
        c.subscribe(TOPIC_FILTER, qos=0)
    else:
        print("[mqtt] connect failed, rc =", rc)


# MQTT 掉线回调：标记断开，库会自动重连
def on_disconnect(c, u, flags, rc, p):
    with lock:
        stats["connected"] = False
    print("[mqtt] disconnected, auto retry...")


def on_message(c, u, msg):
    # 板子发两种东西：特征 JSON 和二进制波形。波形走单独的路，不在这儿处理
    if msg.topic.endswith("/raw"):              # 二进制波形帧走独立解析，不进 JSON 路径
        if parse_wave(msg):
            return

    # 下面处理特征 JSON：先把文本解析成 Python 字典，解析不了就记个错跳过
    try:
        p = json.loads(msg.payload.decode("utf-8", errors="replace"))
    except json.JSONDecodeError:
        with lock:
            stats["errors"] += 1
        return

    # 按 acc_x / acc_y / acc_z 三个键，把各类特征挨个取出来。
    # 板子按轴嵌套，所以取的时候要进一层，比如 p["acc_x"]["rms"]
    node = str(p.get("node_id", msg.topic))
    axes = ("acc_x", "acc_y", "acc_z")
    rms = [axis_get(p, a, "rms") for a in axes]
    peak = [axis_get(p, a, "peak") for a in axes]
    kurt = [axis_get(p, a, "kurtosis") for a in axes]
    crest = [axis_get(p, a, "crest") for a in axes]
    shape = [axis_get(p, a, "shape") for a in axes]
    # 频域特征（固件 fft.c 计算：主频/主频幅值/2X比/3X比/谱质心）
    fdom = [axis_get(p, a, "fdom") for a in axes]
    famp = [axis_get(p, a, "famp") for a in axes]
    h2 = [axis_get(p, a, "h2") for a in axes]
    h3 = [axis_get(p, a, "h3") for a in axes]
    fc = [axis_get(p, a, "fc") for a in axes]
    try:
        temp = float(p.get("temp"))
    except (TypeError, ValueError):
        temp = None
    try:
        ts_dev = int(p.get("ts"))
    except (TypeError, ValueError):
        ts_dev = None

    now = time.time()
    # 三轴的 rms 合成一个数，当总振动烈度用。判报警就靠它
    a = math.sqrt(sum((v or 0.0) ** 2 for v in rms))
    update_baseline(now)   # 先把健康基线更新到最新
    lvl = classify(a)      # 再拿当前烈度和基线/ISO 标准比，得出 A/B/C/D

    # 打包成一条记录：特征 + 报警级别都放进去
    rec = {"ts_recv": now, "node": node, "ts_dev": ts_dev, "temp": temp,
           "rms": rms, "peak": peak, "kurt": kurt, "crest": crest,
            "shape": shape, "alarm": lvl, "mag": a,

           "fdom": fdom, "famp": famp, "h2": h2, "h3": h3, "fc": fc}

    with lock:                                  # 先进内存：网页立刻能看到
        ring.append(rec)
        if len(ring) > RING_MAX:
            del ring[: len(ring) - RING_MAX]
        stats["count"] += 1
        stats["last_rx"] = now

    try:                                        # 再落库：失败不影响接收
        # 列名和占位符都由列表生成，避免手数 ? 的个数出错
        cols = ("node ts_dev recv_ts epoch temp "
                "rms_x rms_y rms_z peak_x peak_y peak_z kurt_x kurt_y kurt_z "
                "crest_x crest_y crest_z shape_x shape_y shape_z "
                "fdom_x fdom_y fdom_z famp_x famp_y famp_z "
                "h2_x h2_y h2_z h3_x h3_y h3_z fc_x fc_y fc_z raw alarm").split()
        vals = (node, ts_dev, datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3],
                now, temp, *rms, *peak, *kurt, *crest, *shape,
                *fdom, *famp, *h2, *h3, *fc,
                msg.payload.decode("utf-8", errors="replace"), lvl)
        db.execute("INSERT INTO features(%s) VALUES(%s)"
                   % (",".join(cols), ",".join("?" * len(cols))), vals)
        db.commit()
    except sqlite3.Error as e:
        print("[db] insert failed:", e)

    if lvl >= 2:
        print("[%s] %s |a|=%.4f g 基线=%s temp=%s"
              % (LEVEL_NAME[lvl], node, a,
                 ("%.4f" % BASE["g"]) if BASE["g"] else "学习中", temp))


# 后台起一个线程连 Broker 收数据；断了自动重连
def start_mqtt():
    # client_id 带 PID：万一不小心开了两个实例，也不会互相把对方踢下线（Mosquitto 会按 client_id 抢占）
    client_id = "edge_collector_%d" % os.getpid()
    c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id)
    c.username_pw_set(MQTT_USER, MQTT_PASS)
    c.on_connect, c.on_disconnect, c.on_message = on_connect, on_disconnect, on_message
    c.reconnect_delay_set(min_delay=1, max_delay=10)
    c.connect_async(MQTT_HOST, MQTT_PORT, keepalive=30)

    def loop_retry():
        # broker 没开机时 loop_forever 会抛异常把线程弄死，必须包一层
        while True:
            try:
                c.loop_forever()
            except Exception as e:
                print("[mqtt] loop error:", e, "- retry in 3s (target %s:%d)"
                      % (MQTT_HOST, MQTT_PORT))
                time.sleep(3)

    threading.Thread(target=loop_retry, daemon=True).start()
    return c


INDEX_HTML = (Path(__file__).parent / "index.html").read_text(encoding="utf-8")


class Handler(BaseHTTPRequestHandler):
    def _send(self, code, body, ctype):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")   # 浏览器永远拿最新页面/数据，不许缓存
        self.end_headers()
        self.wfile.write(body)

    # 处理网页发来的各种请求，按网址分派到不同功能
    def do_GET(self):
        # 浏览器发来的各种请求，按网址分派：
        if self.path in ("/", "/index.html"):
            # 打开主页：把 index.html 发给浏览器
            self._send(200, INDEX_HTML.encode("utf-8"), "text/html; charset=utf-8")
        elif self.path.startswith("/api/recent"):
            # 网页要"最近的数据"：从内存 ring 里取，网页上的实时曲线靠它
            with lock:
                rows = list(ring)
            for r in rows:
                r["age"] = round(time.time() - r["ts_recv"], 2)   # 带上"这是几秒前的"
            self._send(200, json.dumps(rows, ensure_ascii=False).encode(), "application/json")
        elif self.path.startswith("/api/stats"):
            # 网页要"运行状态"：收了几条、连没连上、错了几条
            with lock:
                s = dict(stats)
            s["now"] = time.time()
            self._send(200, json.dumps(s).encode(), "application/json")
        elif self.path.startswith("/api/wave"):
            # 返回最近几帧波形（含三轴原始值），前端画波形图用
            with lock:
                frames = [dict(r) for r in wave_ring]
            for r in frames:
                r["age"] = round(time.time() - r["ts_recv"], 2)
            self._send(200, json.dumps(frames).encode(), "application/json")
        elif self.path.startswith("/api/diag"):
            self._diag()   # 点了"诊断"按钮
        elif self.path.startswith("/api/confusion.png"):
            if CM_PNG.exists():
                self._send(200, CM_PNG.read_bytes(), "image/png")
            else:
                self._send(404, b"no image", "text/plain")

        else:
            self._send(404, b"not found", "text/plain")

    def _diag(self):
        """把一段真实 CWRU 12kHz 波形转给云端诊断模型，返回四分类结论。
        边缘自己算不出包络谱特征（采样率不够），所以这里只做转发，不做推理。"""
        import urllib.parse, urllib.request
        # 从网址参数里读出要诊断哪种故障（如 outer=外圈），默认是外圈
        q = urllib.parse.parse_qs(urllib.parse.urlparse(self.path).query)
        case = (q.get("case") or ["outer"])[0]
        try:
            # 从演示文件里取出对应的那段波形样本（CWRU 数据集的 12kHz 数据）
            pack = json.loads(DEMO_JSON.read_text(encoding="utf-8"))
            item = next((c for c in pack["cases"] if c["label"] == case), pack["cases"][0])
        except Exception as e:
            self._send(500, json.dumps({"error": "演示样本不可用：%s" % e},
                                       ensure_ascii=False).encode(), "application/json")
            return
        body = json.dumps({"rpm": item["rpm"], "b64": item["b64"],
                           "dtype": item.get("dtype", "<f4"),
                           "scale": item.get("scale", 1.0)}).encode()
        try:
            # 把样本 POST 给 8100 上的模型服务，拿它返回的诊断结论
            req = urllib.request.Request(DIAG_URL + "/predict", data=body,
                                         headers={"Content-Type": "application/json"})
            r = json.loads(urllib.request.urlopen(req, timeout=25).read().decode("utf-8"))
        except Exception as e:
            self._send(503, json.dumps(
                {"error": "诊断服务不可达 %s（先在 ml 目录运行 serve_model.py）" % DIAG_URL,
                 "detail": str(e)}, ensure_ascii=False).encode(), "application/json")
            return
        r["truth"], r["truth_cn"], r["file"] = item["label"], item["cn"], item["file"]
        r["ok"] = (r["label"] == item["label"])
        self._send(200, json.dumps(r, ensure_ascii=False).encode(), "application/json")

    # 处理网页 POST：存异常日志、接受本机注入的演示数据
    def do_POST(self):
        """接收页面端回传的异常日志，落盘 client_log.txt 便于排障"""
        if self.path == "/api/log":
            try:
                n = int(self.headers.get("Content-Length", 0) or 0)
                body = self.rfile.read(n).decode("utf-8", errors="replace") if n else ""
                line = "%s  %s" % (datetime.now().strftime("%H:%M:%S"), body)
                print("[page]", line)
                with open(Path(__file__).parent / "client_log.txt", "a", encoding="utf-8") as f:
                    f.write(line + "\n")
                self._send(200, b'{"ok":1}', "application/json")
            except Exception as e:
                self._send(500, str(e).encode(), "text/plain")
        elif self.path == "/api/inject":
            # 演示降级：broker/板子不在时，直接喂一条特征 JSON 进同一条处理路径
            # （只允许本机调用，避免被局域网乱写）
            if self.client_address[0] not in ("127.0.0.1", "::1"):
                self._send(403, b"local only", "text/plain")
                return
            try:
                n = int(self.headers.get("Content-Length", 0) or 0)
                payload = self.rfile.read(n)
                json.loads(payload.decode("utf-8"))      # 先校验，坏数据不入库

                class _Msg(object):
                    pass
                m = _Msg()
                m.payload = payload
                m.topic = "motor/inject"
                on_message(None, None, m)
                self._send(200, b'{"ok":1}', "application/json")
            except Exception as e:
                self._send(400, str(e).encode(), "text/plain")
        else:
            self._send(404, b"not found", "text/plain")

    def log_message(self, *a):
        pass


def port_busy(port, host="127.0.0.1"):
    """端口上已经有服务在应答 → 说明另一个 collector 正在跑。
    Windows 下 SO_REUSEADDR 允许两个进程同时绑同一端口，光靠 bind 报错拦不住，
    必须主动探一次，否则两个实例会抢请求（图表忽有忽无）+ 抢 MQTT 连接。"""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.settimeout(0.4)
        return s.connect_ex((host, port)) == 0


def tcp_alive(host, port, timeout=1.5):
    """启动时先探一次 broker：连不上就直接把原因打在屏幕上，不用猜。"""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.settimeout(timeout)
        return s.connect_ex((host, port)) == 0


# 程序入口：查端口、建库、连 MQTT、起网页服务
def main():
    global MQTT_HOST, HTTP_PORT
    # 命令行可以改 broker 地址和网页端口，不给参数就用上面的默认值
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default=MQTT_HOST)
    ap.add_argument("--http-port", type=int, default=HTTP_PORT)
    args = ap.parse_args()
    MQTT_HOST, HTTP_PORT = args.host, args.http_port

    # 先看看端口是不是被占了，占了就别起第二个（两个实例会抢数据抢连接）
    if port_busy(HTTP_PORT):
        print("[edge] 端口 %d 已经被占用：很可能已经有一个 collector 在跑了。" % HTTP_PORT)
        print("[edge] 请保留一个实例，先关掉多余的终端窗口，再重新启动。")
        return

    init_db()   # 建库/升级表结构
    # 启动时探一下 broker 通不通，不通就把可能的原因直接打出来
    if not tcp_alive(MQTT_HOST, MQTT_PORT):
        print("[mqtt] !! broker 不可达 %s:%d" % (MQTT_HOST, MQTT_PORT))
        print("[mqtt] !! 虚拟机没开机？桥接 IP 换了？在 Ubuntu 里跑 hostname -I 看一下")
    start_mqtt()   # 后台线程连 broker，收数据
    print(f"[edge] db        = {DB_PATH}")
    print(f"[edge] dashboard = http://127.0.0.1:{HTTP_PORT}")
    ThreadingHTTPServer(("0.0.0.0", HTTP_PORT), Handler).serve_forever()


if __name__ == "__main__":
    main()
