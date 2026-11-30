"""临时验证脚本：订阅 motor/node1/raw，核对 1548 字节帧的结构。
  运行：python check_raw.py   （跑 12 秒左右自动退出）"""
import struct, time
import paho.mqtt.client as mqtt

HOST = "YOUR_BROKER_IP"
got = []


def on_message(c, u, m):
    p = m.payload
    if len(p) < 12:
        print("too short:", len(p))
        return
    magic = p[0:2]
    ver, axes, n, seq = p[2], p[3], struct.unpack("<H", p[4:6])[0], struct.unpack("<H", p[6:8])[0]
    tick = struct.unpack("<I", p[8:12])[0]
    body = len(p) - 12
    print("=" * 46)
    print("topic     :", m.topic)
    print("total     : %d bytes" % len(p))
    print("magic     : %r  (expect b'MW')" % magic)
    print("ver/axes  : %d / %d" % (ver, axes))
    print("points    : %d  (expect 256)" % n)
    print("seq       : %d" % seq)
    print("tick      : %d ms" % tick)
    print("body      : %d bytes = %d axes x %d x int16" % (body, axes, n))
    if body == axes * n * 2:
        vals = struct.unpack("<%dh" % (axes * n), p[12:])
        for i, name in enumerate("xyz"):
            seg = vals[i * n:(i + 1) * n]
            print("  %s: min=%6d max=%6d mean=%7.1f" % (
                name, min(seg), max(seg), sum(seg) / len(seg)))
        got.append(seq)
    else:
        print("  !! body size mismatch")


c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="rawchk_%d" % int(time.time()))
c.on_message = on_message
c.connect(HOST, 1883, 30)
c.subscribe("motor/node1/raw", qos=0)
c.loop_start()
print("listening motor/node1/raw for 12s ...")
time.sleep(12)
c.loop_stop()
c.disconnect()
print("=" * 46)
print("frames received: %d  seqs=%s" % (len(got), got))
