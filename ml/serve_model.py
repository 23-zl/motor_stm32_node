#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""起一个网页服务，专门做轴承故障诊断：送来一段振动波形，告诉它哪里坏了。

网页上点"诊断"时，collector 会把一段 CWRU 数据集的 12kHz 波形转到这里。
这里提特征、交给随机森林投票，返回四种结论之一（正常/内圈/外圈/滚动体）
外加一个置信度。

有个细节很关键：提特征的代码直接复用 extract_features.py，跟训练时用的是
同一份。要是训练和推理各写一套，时间一长两边算出不一样的东西，模型就废了。

启动：python serve_model.py [--port 8100] [--selftest]
接口：GET /health 看状态；POST /predict 送波形拿诊断结论
"""
import argparse
import base64
import json
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import extract_features as ef                    # 与训练完全同源的特征算法
import train_model as tm

MODEL = os.path.join(HERE, "model.joblib")
DEFAULT_PORT = 8100
MAX_WIN = 12                                     # 一次请求最多平均多少个窗口

CN = {"normal": "正常", "inner": "内圈故障", "ball": "滚动体故障", "outer": "外圈故障"}
ADVICE = {
    "normal": "轴承状态良好，按常规周期巡检",
    "inner": "内圈滚道存在损伤特征，建议近期安排停机检查润滑与内圈",
    "ball": "滚动体存在损伤特征，早期易漏判，建议缩短监测间隔并复测",
    "outer": "外圈滚道存在明显损伤特征，建议尽快停机检修，避免二次损伤",
}

_STATE = {"clf": None, "names": None, "trained_at": None, "n_samples": 0}


def train_and_save():
    """用全部 608 个窗口训练最终模型并落盘"""
    import joblib
    X, y, _ = tm.load_data()
    clf = tm.make_clf().fit(X, y)
    joblib.dump({"clf": clf, "names": list(tm.NAMES), "labels": tm.LABELS}, MODEL)
    _STATE.update(clf=clf, names=list(tm.NAMES), trained_at=time.time(), n_samples=int(X.shape[0]))
    print("[model] 已训练并保存 %s（%d 样本 × %d 维）" % (MODEL, X.shape[0], X.shape[1]))
    return clf


# 有现成模型就直接加载，没有就现场训一个
def load_or_train():
    import joblib
    # 已经存过模型就直接读，省得每次启动都训一遍
    if os.path.exists(MODEL):
        d = joblib.load(MODEL)
        _STATE.update(clf=d["clf"], names=d["names"],
                      trained_at=os.path.getmtime(MODEL), n_samples=0)
        print("[model] 载入 %s" % MODEL)
        return d["clf"]
    return train_and_save()   # 没有就现场训一个并存下来


def signal_from_body(body):
    """把请求里带的波形取出来，兼容两种传法"""
    if "b64" in body:
        # 传的是 base64 编码的二进制：解码、按说好的数据类型读成数组、按量程缩放
        dt = body.get("dtype", "<f4")
        raw = np.frombuffer(base64.b64decode(body["b64"]), dtype=dt).astype(np.float64)
        scale = float(body.get("scale", 1.0)) or 1.0
        return raw / scale
    # 或者干脆就是一个数字数组，直接转成 numpy 数组
    arr = np.asarray(body["signal"], dtype=np.float64).ravel()
    return arr


def predict(sig, rpm):
    """一段长信号切成好几个窗口分别诊断，再投票，比只看一个窗口稳"""
    if sig.size < ef.WIN:
        raise ValueError("信号太短：需要至少 %d 点（%.2f s），收到 %d 点"
                         % (ef.WIN, ef.WIN / ef.FS, sig.size))
    fr = rpm / 60.0   # 转速换算成每秒转几圈，提特征时要用
    step = ef.WIN // 2   # 窗口一次挪半个窗，让相邻窗口有重叠
    starts = list(range(0, sig.size - ef.WIN + 1, step))[:MAX_WIN]
    # 每个窗口提一组特征，堆成一个矩阵交给模型
    X = np.array([ef.feats(sig[s:s + ef.WIN], fr) for s in starts])

    clf = _STATE["clf"]
    # 每个窗口各自给出四类概率，全部平均一下；概率最高的那类就是结论
    proba = clf.predict_proba(X).mean(axis=0)
    idx = int(np.argmax(proba))
    lab = clf.classes_[idx]
    # 顺便看每个窗口各自判的，统计多大比例同意最终结论（agree）
    per_win = clf.predict(X)
    agree = float((per_win == lab).mean())

    return {
        "label": lab,
        "cn": CN[lab],
        "confidence": round(float(proba[idx]), 4),
        "agree": round(agree, 4),
        "windows": len(starts),
        "rpm": rpm,
        "probs": {c: round(float(p), 4) for c, p in zip(clf.classes_, proba)},
        "advice": ADVICE[lab],
        "feat_rms": round(float(X[:, 0].mean()), 4),
        "feat_kurt": round(float(X[:, 2].mean()), 3),
        "feat_bpfo1": round(float(X[:, 6].mean()), 3),
        "feat_bpfi1": round(float(X[:, 9].mean()), 3),
        "feat_bsf1": round(float(X[:, 12].mean()), 3),
    }


class Handler(BaseHTTPRequestHandler):
    server_version = "MotorDiag/1.0"

    def _send(self, code, obj):
        data = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.end_headers()
        self.wfile.write(data)

    # 浏览器的跨域预检请求，直接回个 ok
    def do_OPTIONS(self):
        self._send(200, {"ok": True})

    # GET 请求：/health 报服务状态，其它路径 404
    def do_GET(self):
        # /health 就是报个平安：模型加载好没、有哪几类、特征多少维
        if self.path.split("?")[0] == "/health":
            self._send(200, {
                "ok": _STATE["clf"] is not None,
                "labels": list(tm.LABELS),
                "cn": CN,
                "n_features": len(tm.NAMES),
                "trained_at": _STATE["trained_at"],
                "fs": ef.FS,
                "window": ef.WIN,
            })
            return
        self._send(404, {"error": "not found"})

    # POST 请求：/predict 收波形、做诊断、返回结果
    def do_POST(self):
        # /predict 是诊断接口：接到波形 → 取出来 → 带上转速交给 predict
        if self.path.split("?")[0] != "/predict":
            self._send(404, {"error": "not found"})
            return
        try:
            n = int(self.headers.get("Content-Length") or 0)
            body = json.loads(self.rfile.read(n).decode("utf-8") or "{}")
            sig = signal_from_body(body)               # 取出波形数组
            rpm = float(body.get("rpm", 1797))         # 转速默认 1797（CWRU 常用值）
            self._send(200, predict(sig, rpm))         # 诊断并把结果发回去
        except Exception as e:
            self._send(400, {"error": "%s: %s" % (type(e).__name__, e)})

    def log_message(self, fmt, *args):
        print("[http] " + (fmt % args))


def selftest(port):
    """从 data/ 抽真实 CWRU 片段，走一遍 HTTP，验证端到端"""
    import glob
    import urllib.request
    import scipy.io as sio

    cases = [("97", "normal"), ("105", "inner"), ("118", "ball"), ("130", "outer")]
    print("\n=== 自检：真实 CWRU 片段 → HTTP → 诊断结果 ===")
    print("%-10s %-10s %-14s %8s %8s" % ("文件", "真实", "判为", "置信度", "窗口一致"))
    ok = 0
    for num, truth in cases:
        path = os.path.join(ef.DATA, num + ".mat")
        if not os.path.exists(path):
            print("%-10s 缺少文件" % num)
            continue
        m = sio.loadmat(path)
        raw = m["X%03d_DE_time" % int(num)].ravel().astype(np.float64)[: ef.WIN * 4]
        body = json.dumps({"rpm": ef.RPM_TABLE[num], "signal": raw.tolist()}).encode()
        req = urllib.request.Request("http://127.0.0.1:%d/predict" % port, data=body,
                                     headers={"Content-Type": "application/json"})
        r = json.load(urllib.request.urlopen(req, timeout=30))
        hit = "✅" if r["label"] == truth else "❌"
        ok += r["label"] == truth
        print("%-10s %-10s %-14s %8.3f %8.3f %s"
              % (num + ".mat", truth, r["cn"], r["confidence"], r["agree"], hit))
    print("自检：%d/%d 通过" % (ok, len(cases)))


# 程序入口：加载模型 → 起 HTTP 服务（可选自检或强制重训）
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--retrain", action="store_true", help="强制重新训练")
    ap.add_argument("--selftest", action="store_true", help="起服务后用真实数据自检")
    args = ap.parse_args()

    if args.retrain and os.path.exists(MODEL):
        os.remove(MODEL)
    load_or_train()

    srv = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    print("[serve] http://127.0.0.1:%d  (GET /health, POST /predict)" % args.port)
    if args.selftest:
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        time.sleep(0.8)
        selftest(args.port)
        srv.shutdown()
        return
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\n[serve] 停止")


if __name__ == "__main__":
    main()
