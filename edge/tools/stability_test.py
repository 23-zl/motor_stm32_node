"""Stability test: subscribe MQTT for N minutes, report packet loss and gap stats.

Usage:
    python stability_test.py --minutes 30
    python stability_test.py --minutes 2 --host YOUR_BROKER_IP
"""

import argparse
import statistics
import time

import paho.mqtt.client as mqtt


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="YOUR_BROKER_IP")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--minutes", type=float, default=30.0)
    ap.add_argument("--topic", default="motor/+/feature")
    args = ap.parse_args()

    stamps = []
    t0 = time.time()

    c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="stab_%d" % int(t0))

    def on_connect(cl, u, flags, rc, props=None):
        print("[test] CONNACK rc=%s" % rc)
        if rc == 0:
            cl.subscribe(args.topic, qos=0)
            print("[test] subscribed %s" % args.topic)

    def on_message(cl, u, msg):
        stamps.append(time.time())

    c.on_connect = on_connect
    c.on_message = on_message
    c.connect(args.host, args.port, keepalive=30)
    c.loop_start()

    print("[test] collecting %.0f min from %s ..." % (args.minutes, args.host))
    try:
        while time.time() - t0 < args.minutes * 60:
            time.sleep(1)
    except KeyboardInterrupt:
        print("[test] interrupted, report partial data")

    c.loop_stop()
    c.disconnect()

    if len(stamps) < 3:
        print("[test] only %d msg received, check broker/board" % len(stamps))
        return

    gaps = [b - a for a, b in zip(stamps, stamps[1:])]
    dur = stamps[-1] - stamps[0]
    period = statistics.median(gaps)
    exp = dur / period + 1.0
    loss = (exp - len(stamps)) / exp * 100.0

    gs = sorted(gaps)

    print("")
    print("========== RESULT ==========")
    print("duration   : %6.1f min" % (dur / 60.0))
    print("received   : %6d" % len(stamps))
    print("expected   : %6.0f  (1 Hz)" % exp)
    print("loss       : %6.2f %%" % loss)
    print("avg gap    : %6.3f s" % statistics.mean(gaps))
    print("p95 gap    : %6.3f s" % gs[int(len(gs) * 0.95)])
    print("max gap    : %6.3f s" % max(gaps))
    print("gaps>2.5s  : %6d" % sum(1 for x in gaps if x > 2.5))
    print("verdict    : %s" % ("PASS" if (loss < 0.5 and max(gaps) < 2.5) else "FAIL"))


if __name__ == "__main__":
    main()
