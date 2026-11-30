# ml/ —— 轴承故障诊断（云端侧）

分工：边缘（STM32，500 Hz）做带宽内的振动烈度监测 + ISO 10816 分级；
云端/PC（12 kHz）做轴承故障四分类。**两者不在一层是物理约束，不是偷懒**：
轴承缺陷的冲击信息调制在 2~5 kHz 的结构共振带上，500 Hz 采样（奈奎斯特 250 Hz）
根本采不到这段信号，边缘端算不出包络谱特征。

## 文件

| 文件 | 说明 |
|---|---|
| `extract_features.py` | 包络谱特征提取：带通 2~5 kHz → Hilbert 包络 → 包络谱 → BPFO/BPFI/BSF 1X/2X/3X 幅值，共 17 维 |
| `cwru_env.csv` | 训练集，608 行（四类各 152），17 特征 |
| `train_model.py` | 训练 + 双评估（随机划分 / 留出 3 HP 负载）+ 混淆矩阵 |
| `confusion_matrix.png` | 两种划分的混淆矩阵（跨负载准确率 99.3%） |
| `serve_model.py` | 推理服务：`POST /predict` 输入一段 12 kHz 波形，返回类型 + 置信度 + 处置建议 |
| `model.joblib` | 训练好的随机森林（首次运行 `serve_model.py` 自动生成） |
| `features.csv` | 早期 500 Hz 降采样实验产物，保留作对比（结论：该路线不可行） |
| `data/` | CWRU 数据集（不入 git，见下方下载命令） |

## 下载数据集（16 个 .mat，约 55 MB）

```powershell
$dir = "D:\STM32_HAL_WORK\motor_stm32_node\ml\data"
New-Item -ItemType Directory -Force -Path $dir | Out-Null
$base = "https://engineering.case.edu/sites/default/files/"
$files = "97","98","99","100","105","106","107","108","118","119","120","121","130","131","132","133"
foreach($f in $files){
  if(-not (Test-Path (Join-Path $dir "$f.mat"))){
    Invoke-WebRequest -Uri ($base + "$f.mat") -OutFile (Join-Path $dir "$f.mat") `
      -UseBasicParsing -UserAgent "Mozilla/5.0" -TimeoutSec 90
  }
}
```

数据含义：97~100 正常；105~108 内圈故障(IR007)；118~121 滚动体故障(Ball007)；
130~133 外圈故障(OR007@6)。每组按 0/1/2/3 HP 四种负载（1797/1772/1750/1725 rpm）。

## 运行

```powershell
cd D:\STM32_HAL_WORK\motor_stm32_node\ml
python extract_features.py     # 生成 cwru_env.csv
python train_model.py          # 训练 + 混淆矩阵
python serve_model.py --port 8100   # 起推理服务（edge 仪表盘会调用它）
```

## 与边缘的连接

edge 仪表盘的「诊断模型」卡片按钮 → collector 的 `/api/diag?case=...`
→ 读 `edge/tools/demo_signals.json` 里的真实 CWRU 片段 → 转发给本服务 → 页面渲染结论。
该文件由 `data/*.mat` 生成，若缺失可用一行重建：

```powershell
cd D:\STM32_HAL_WORK\motor_stm32_node
python -c "import json,base64,os,numpy as np,scipy.io as sio;cases=[('97','normal','正常',1796),('105','inner','内圈故障',1797),('118','ball','滚动体故障',1796),('130','outer','外圈故障',1796)];out=[];[out.append(dict(file=n,label=l,cn=c,rpm=r,n=8192,dtype='<f4',b64=base64.b64encode(sio.loadmat('ml/data/%s.mat'%n)['X%03d_DE_time'%int(n)].ravel()[:8192].astype('<f4').tobytes()).decode())) for n,l,c,r in cases];json.dump(dict(fs=12000,cases=out),open('edge/tools/demo_signals.json','w',encoding='utf-8'))"
```
