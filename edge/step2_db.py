import json, sqlite3, time
from datetime import datetime
from pathlib import Path
import paho.mqtt.client as mqtt

HOST, PORT = "YOUR_BROKER_IP", 1883
USER, PWD = "node", "node"

# check_same_thread=False 必须加：MQTT 在子线程收，主线程也要用这个连接
db = sqlite3.connect(Path(__file__).parent / "data.db", check_same_thread=False)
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
db.commit()


def g(p, axis, key):
    try:
        return float(p[axis][key])
    except (KeyError, TypeError, ValueError):
        return None


def on_connect(c, u, f, rc, p):
    print("connected, rc =", rc)
    if rc == 0:
        c.subscribe("motor/#")


def on_message(c, u, msg):
    try:
        p = json.loads(msg.payload.decode("utf-8", errors="replace"))
    except json.JSONDecodeError:
        return
    rms = [g(p, a, "rms") for a in ("acc_x", "acc_y", "acc_z")]
    peak = [g(p, a, "peak") for a in ("acc_x", "acc_y", "acc_z")]
    kurt = [g(p, a, "kurtosis") for a in ("acc_x", "acc_y", "acc_z")]
    crest = [g(p, a, "crest") for a in ("acc_x", "acc_y", "acc_z")]
    shape = [g(p, a, "shape") for a in ("acc_x", "acc_y", "acc_z")]
    try:
        temp, ts_dev = float(p.get("temp")), int(p.get("ts"))
    except (TypeError, ValueError):
        temp, ts_dev = None, None

    db.execute(
        "INSERT INTO features(node,ts_dev,recv_ts,epoch,temp,"
        "rms_x,rms_y,rms_z,peak_x,peak_y,peak_z,kurt_x,kurt_y,kurt_z,"
        "crest_x,crest_y,crest_z,shape_x,shape_y,shape_z,raw,alarm)"
        " VALUES(?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,0)",
        (str(p.get("node_id", "motor_01")), ts_dev,
         datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3], time.time(), temp,
         *rms, *peak, *kurt, *crest, *shape,
         msg.payload.decode("utf-8", errors="replace")))
    db.commit()
    print("saved:", rms, "temp =", temp)


c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="edge_step2")
c.username_pw_set(USER, PWD)
c.on_connect, c.on_message = on_connect, on_message
c.connect(HOST, PORT, 30)
c.loop_forever()