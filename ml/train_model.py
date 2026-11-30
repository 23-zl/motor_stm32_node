#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""用 CWRU 特征表训一个随机森林，把轴承故障分四类：正常/内圈/外圈/滚动体。

评估方式分两种，区别很大：
  A 随机划分——把 608 个窗口随机抽 30% 测。问题是同一段信号切出来的相邻窗口
    太像了，会同时出现在训练和测试里，模型等于"见过原题"，分数虚高，只作参考。
  B 按负载划分——拿 0/1/2 马力的训练，3 马力的测。模型从没见过这个负载，
    要蒙对就必须真学到故障的规律，这才是动真格的泛化检验（99.3% 就是这么来的）。

跑完打印一份报告，并画混淆矩阵图和特征重要性图。
"""
import csv
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from sklearn.ensemble import RandomForestClassifier
from sklearn.metrics import accuracy_score, classification_report, confusion_matrix
from sklearn.model_selection import train_test_split

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "cwru_env.csv")
PNG = os.path.join(HERE, "confusion_matrix.png")

NAMES = ("rms", "peak", "kurt", "crest", "shape", "bp_ratio",
         "bpfo1", "bpfo2", "bpfo3", "bpfi1", "bpfi2", "bpfi3",
         "bsf1", "bsf2", "bsf3", "env_kurt", "env_crest")

LABELS = ["normal", "inner", "ball", "outer"]

# 文件编号 -> 负载 HP（每类 4 个文件依次是 0/1/2/3 HP）
LOAD = {"97": 0, "98": 1, "99": 2, "100": 3,
        "105": 0, "106": 1, "107": 2, "108": 3,
        "118": 0, "119": 1, "120": 2, "121": 3,
        "130": 0, "131": 1, "132": 2, "133": 3}


# 读特征表，拆成三样：X=特征矩阵，y=故障类型，hp=负载马力
def load_data():
    # 读 extract_features.py 生成的特征表，拆成三样东西：
    # X = 特征矩阵（每行 17 个数）、y = 每条的故障类型、hp = 每条对应的负载马力
    with open(SRC, encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    X = np.array([[float(r[n]) for n in NAMES] for r in rows])
    y = np.array([r["label"] for r in rows])
    hp = np.array([LOAD[r["file"]] for r in rows])
    return X, y, hp


# 造一个随机森林分类器（参数都定好，训练留给调用方）
def make_clf():
    # 300 棵树投票；叶子至少 2 个样本防过拟合；每棵树只看部分特征让它们有差异；
    # 样本不均衡时自动加权；固定随机种子保证每次结果一样
    return RandomForestClassifier(
        n_estimators=300, min_samples_leaf=2, max_features="sqrt",
        class_weight="balanced", random_state=42, n_jobs=-1)


# 打印一份评估：准确率 + 混淆矩阵 + 各类精确率召回率
def report(tag, y_true, y_pred, clf):
    # 混淆矩阵：行是真实类别、列是模型判的类别，对角线上全对，别处就是判错的
    acc = accuracy_score(y_true, y_pred)
    cm = confusion_matrix(y_true, y_pred, labels=LABELS)
    print("\n" + "=" * 60)
    print("%s  准确率 %.3f" % (tag, acc))
    print("=" * 60)
    print("%-10s" % "真实\\预测" + "".join("%9s" % l for l in LABELS))
    for i, lab in enumerate(LABELS):
        print("%-10s" % lab + "".join("%9d" % v for v in cm[i]))
    print()
    print(classification_report(y_true, y_pred, labels=LABELS, digits=3, zero_division=0))
    return acc, cm


# 画两张混淆矩阵图（随机划分 vs 留出负载），存成图片
def plot_cm(cm_list, acc_list, path):
    fig, axes = plt.subplots(1, 2, figsize=(9.6, 4.2))
    titles = ["Random split (optimistic)", "Hold out 3 HP load (strict)"]
    for ax, cm, acc, title in zip(axes, cm_list, acc_list, titles):
        im = ax.imshow(cm, cmap="Blues")
        ax.set_xticks(range(4), LABELS, rotation=30, fontsize=9)
        ax.set_yticks(range(4), LABELS, fontsize=9)
        ax.set_xlabel("Predicted", fontsize=9)
        ax.set_ylabel("True", fontsize=9)
        ax.set_title("%s\naccuracy %.1f%%" % (title, acc * 100), fontsize=10)
        vmax = cm.max()
        for i in range(4):
            for j in range(4):
                ax.text(j, i, str(cm[i, j]), ha="center", va="center", fontsize=10,
                        color="white" if cm[i, j] > vmax * 0.55 else "#222")
    fig.colorbar(im, ax=axes, fraction=0.03, pad=0.03)
    fig.savefig(path, dpi=150, bbox_inches="tight")
    print("混淆矩阵已保存：%s" % path)

def plot_importance(clf, path):
    """严格模型（留出 3HP）的特征重要性横向柱状图"""
    imp = clf.feature_importances_
    order = np.argsort(imp)
    fig, ax = plt.subplots(figsize=(7.2, 6.0))
    ax.barh(np.array(NAMES)[order], imp[order], color="#4C72B0")
    for i, v in enumerate(imp[order]):
        ax.text(v + 0.002, i, "%.3f" % v, va="center", fontsize=8)
    ax.set_xlabel("Importance", fontsize=9)
    ax.set_title("RF feature importance (hold-out 3 HP model)", fontsize=10)
    fig.savefig(path, dpi=150, bbox_inches="tight")
    print("特征重要性图已保存：%s" % path)


# 主流程：训两套模型对比 → 打印特征重要性 → 画混淆矩阵和重要性图
def main():
    X, y, hp = load_data()
    print("样本 %d 个，特征 %d 维，类别 %d 个" % (X.shape[0], X.shape[1], len(LABELS)))
    for lab in LABELS:
        print("  %-7s %3d" % (lab, int((y == lab).sum())))

    # A. 随机划分 70/30：随便抽，分数好看但偏乐观，只作对照
    Xtr, Xte, ytr, yte = train_test_split(X, y, test_size=0.3, stratify=y, random_state=42)
    clf_a = make_clf().fit(Xtr, ytr)
    acc_a, cm_a = report("A. 随机划分 70/30（偏乐观）", yte, clf_a.predict(Xte), clf_a)

    # B. 按负载划分：拿 0/1/2 HP 的训，3 HP 的测。
    # 3 HP 模型完全没见过，能测对才算真学会了故障规律
    tr = hp <= 2
    Xtr, Xte, ytr, yte = X[tr], X[~tr], y[tr], y[~tr]
    clf_b = make_clf().fit(Xtr, ytr)
    acc_b, cm_b = report("B. 留出 3HP 负载（严格）", yte, clf_b.predict(Xte), clf_b)
    print("训练 %d 窗口（0/1/2 HP），测试 %d 窗口（3 HP）" % (tr.sum(), (~tr).sum()))

    # 特征重要性：看模型主要靠哪些特征做判断，用严格那套模型（没被同源样本污染）
    print("\n特征重要性（严格模型）:")
    order = np.argsort(clf_b.feature_importances_)[::-1]
    for i in order:
        bar = "#" * int(clf_b.feature_importances_[i] * 100)
        print("  %-10s %.3f  %s" % (NAMES[i], clf_b.feature_importances_[i], bar))

    plot_cm([cm_a, cm_b], [acc_a, acc_b], PNG)
    plot_importance(clf_b, os.path.join(HERE, "feature_importance.png"))



if __name__ == "__main__":
    main()
