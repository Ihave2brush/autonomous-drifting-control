# Autonomous Steady-State Drifting Control

針對 **D-segment 中型後驅房車（1,750 kg）** 於固定半徑 Skidpad 圓軌上的自主穩態甩尾控制研究。專案以單一物理真值來源（3-DOF 非線性單軌模型 ＋ Option B 精確靜載荷擬合 Pacejka MF52 `235/45R18` 輪胎 ＋ 含 5% 保護底限之摩擦圓 ＋ 旋轉不變 5D 極座標路徑誤差）同場評測四種代表性控制策略：**LQR-5D**、**LTI Linear MPC**、**Adaptive RTI-SQP NMPC** 與 **歷史堆疊域隨機化 PPO（RL-DR-Hist）**，並完成 MATLAB / Simulink / PyTorch GPU 機器精度對齊與官方 MathWorks Toolbox 交叉審計。

> **快速閱讀入口**：完整研究脈絡、嚴格定義、白話物理解釋、Exp 3 鞍點與 7 項前置可行依據、全實驗圖表與 17 篇實查 DOI 文獻，請直接閱讀 **[完整繁體中文研究報告](obsidian_workspace/06_Chinese_Full_Report.md)**（另附 **[一頁總覽與 Q&A](obsidian_workspace/01_Executive_Summary_and_QA.md)** 與 **[互動軌跡重播網頁](web/index.html)**）。
>
> **上傳範圍備註**：英文雙欄論文原稿與編譯 PDF（`paper/`、`obsidian_workspace/paper/`）目前暫不納入 GitHub 推送，本機保留原檔待後續整理發布。

---

## 核心成果速覽（R* = 25 m, V* = 15.0 m/s, Ts = 20 ms）

| 關鍵維度 | LQR-5D | Linear MPC | NMPC | RL-DR-Hist |
|---|---:|---:|---:|---:|
| **標稱追蹤精度**（Exp 4A Max `e_r` RMSE） | `0.0047 m` | `0.0047 m` | `0.0048 m` | `0.2183 m` |
| **2D 穩定域 RoA**（Exp 5A，169 點 / 梯形面積 `/144`） | `27/169 (16.0%, 22.75)` | `59/169 (34.9%, 50.25)` | **`146/169 (86.4%, 126.50)`** | `130/169 (76.9%, 115.00)` |
| **中段脈衝恢復**（Exp 5B B1 / B2 `T_rec`） | `5.96 / 8.30 s` | `5.20 / 5.42 s` | **`4.58 / 1.74 s`** | `6.56 / 8.48 s` |
| **未知低摩擦 μ = 0.85**（Exp 6A `e_r`） | `1.501 m` | `1.501 m` | `1.798 m` | **`0.058 m（主力四組唯一恢復）`** |
| **嚴重濕滑 μ = 0.70**（Exp 6A `e_r`） | `3.340 m` | `3.563 m` | 越界退出 (`t=3.2 s`) | **`1.020 m`** |
| **跨半徑泛化 R ∈ {20, 30} m**（Exp 8） | `16/20` | **`20/20`** | **`20/20`** | **`20/20（Zero-Shot）`** |
| **大脈衝轉向速率 RMS**（5B-B1 轉向角速率） | `24.41°/s` | `20.20°/s` | `31.20°/s` | **`13.06°/s（零飽和）`** |
| **單步 CPU 耗時**（Mean / P95） | **`0.0015 / 0.0020 ms`** | `0.321 / 0.678 ms` | `1.911 / 4.406 ms` | **`0.0072 / 0.0080 ms`** |

- **單元測試**：8 套 MATLAB 自動化測試 **63 / 63 PASS**（含邊界加權梯形 RoA 面積驗證）。
- **RL 嚴格獨立驗證選模**：早停與跨種子選模全程僅用與 Exp 4A–6C 零重疊之 161 點離網格驗證集，主表均為單盲測試結果（`RL-DR-Hist` 3 種子單盲 `75.5 ± 1.2%`、末輪未選模 `75.1 ± 1.7%`）。
- **跨平台等價**：Simulink 8D 差 `2.49e-13`；PyTorch RTX 5090 `float64` 差 `2.31e-13`；匯出 RL 策略 Simulink 閉迴路差 `6.66e-16`。
- **官方 Toolbox 審計（§4.7）**：LQR（`dlqr`）與 Linear MPC（`quadprog`）169 點 RoA 零差異、NMPC 內層 QP 替換 `quadprog` 零軌跡差、自寫即時求解快 `1.8×`–`120×`；另如實揭露開箱 `nlmpc`（`fmincon`, `MaxIter=40`）於 Exp 4B 恢復但於 Exp 4A 反例未恢復（`max |e_r| = 6.23 m`、`1,005 ms/step`）。

---

## 專案目錄與歸檔分類

```text
autonomous-drifting/
├── README.md                  # 專案入口與總覽（本檔）
├── AGENTS.md                  # 專案開發與驗證工作規則
│
├── obsidian_workspace/        # 【核心報告與總整理】Obsidian 知識庫（可直接於 GitHub 閱讀）
│   ├── 06_Chinese_Full_Report.md     # ★ 完整繁體中文研究報告（推薦從這篇開始）
│   ├── 00_Dashboard.md               # 總控台與圖表預覽
│   ├── 01_Executive_Summary_and_QA.md# 一頁總整理＋口試 7 大深度 Q&A
│   ├── 02_Master_Task_Plan.md        # DOC-01 總體任務計畫
│   ├── 03_Methodology_and_Decisions.md # DOC-02 方法論與架構決策日誌（ADR-001~018）
│   ├── 04_Verification_and_Experiment_Log.md # DOC-03 全實驗數據與檢核總帳
│   ├── 05_Verified_References.md     # 17 篇實查 DOI 參考文獻
│   └── figures/                      # 論文與報告使用之 6 張高解析 PNG 圖表（Fig. 1–6）
│
├── web/                       # 【互動展示網頁】純靜態 Skidpad 軌跡重播與 169 點 RoA 探測器
│   ├── index.html             # 雙擊即可本機開啟（免安裝相依套件）
│   └── data/showcase_data.js  # 9 組場景 37 條 25 Hz 實測軌跡資料
│
├── config/                    # 【凍結規格與參數檔】全實驗唯一數值基準
│   ├── vehicle_params.json    # D-segment 車體、Option B MF52 輪胎與致動器上下限
│   ├── equilibrium_spec.json  # Exp 3 平衡點、3D/5D 解析 Jacobian、特徵值與能控性
│   ├── test_protocol.json     # 500 Hz/50 Hz 節拍、失敗紅線、1.5 s 恢復帶與 Exp 2–7 規格
│   ├── tier1_weights.json     # 模型式三控制器共用凍結權重 (Q_5, R, P_5, N_p=25)
│   └── eval_schema.json       # 統一評估輸出格式
│
├── models/                    # 【物理 Plant 與分析模組】輪胎、3-DOF 動力學、5D 極座標、平衡求解與線性化
├── controllers/               # 【四大控制器】LQR、Linear MPC (ADMM+IPM)、Adaptive RTI-SQP NMPC、RL 推論
├── eval/                      # 【統一閉迴路評測台】500 Hz RK4 模擬器與 9 大類指標計算
├── simulink/                  # 【Simulink 驗證】drift_eval_harness.slx 建置與等價對齊腳本
├── python/                    # 【PyTorch GPU 訓練】RTX 5090 向量化環境、PPO 訓練與 .mat 權重匯出
│
├── experiments/               # 【實驗主入口 Exp 01–09】
│   ├── exp01_tire/            # S1 輪胎擬合與 Option B 精確靜載荷擬合
│   ├── exp02_plant/           # 3-DOF 開迴路 Power Oversteer 與步長收斂驗證
│   ├── exp03_equilibrium/     # 穩態平衡點、鞍結分岔掃描、鞍點與 5D 能控性分析
│   ├── exp04_lqr/             # LQR-3D / LQR-5D 全套評測
│   ├── exp05_linear_mpc/      # LTI Linear MPC 全套評測
│   ├── exp06_nmpc/            # Adaptive RTI-SQP NMPC 全套評測
│   ├── exp07_rl/              # 匯出 RL 策略（三組消融）於 MATLAB/Simulink 評測
│   ├── exp08_generalization/  # R = 20 m / 30 m 跨半徑泛化（含零樣本 RL）
│   └── exp09_toolbox_audit/   # §4.7 官方 MathWorks Toolbox 交叉審計
│
├── tests/                     # 【自動化測試套件】8 個 MATLAB 測試檔（63/63 PASS）
├── plotting/                  # 【出圖與自動製表】產生 Fig. 1–6 與零手抄 LaTeX 表格
├── utils/                     # 共用 IEEE 出圖樣式與匯出工具
├── results/                   # 【實驗文字證據】各實驗 JSON 摘要、CSV 軌跡與自動生成 .tex 表格
└── docs/                      # 【專案開發紀錄】研究計畫、S1 技術報告、進度／交接／決策與日期日誌
```

---

## 快速開始

### 1. 開啟互動式軌跡與 RoA 展示網頁（免 MATLAB）
直接以瀏覽器開啟 `web/index.html`，或在專案根目錄執行：
```bash
python3 -m http.server 8899 --bind 127.0.0.1 --directory web
# 瀏覽器開啟 http://localhost:8899/
```

### 2. 執行全部 62 項 MATLAB 自動化測試（MATLAB R2026a）
```bash
matlab -batch "results = runtests('tests'); disp(table(results)); assert(all([results.Passed]))"
```
> 僅需 Base MATLAB、Simulink 與 Symbolic Math Toolbox 即可執行全部主流程（`exp09_toolbox_audit` 另需 Control System / Optimization / MPC Toolbox）。

### 3. 重現各階段實驗（範例）
```bash
# Exp 3：平衡點求解、分岔掃描與 3D/5D 線性化
matlab -batch "addpath('experiments/exp03_equilibrium'); run_exp03"

# Exp 6：Adaptive RTI-SQP NMPC 全套評測（Exp 4A–6C）
matlab -batch "addpath('experiments/exp06_nmpc'); run_exp06_nmpc"

# Exp 7 (Python/PyTorch GPU)：於 Docker 容器中執行 PPO 訓練
docker run --rm --gpus all --user "$(id -u):$(id -g)" \
  -v "$PWD":/workspace -w /workspace \
  pytorch/pytorch:2.7.1-cuda12.8-cudnn9-runtime \
  python3 python/train_rl_ppo.py
```

---

## 環境與排除項目說明

- **已透過 `.gitignore` 排除**：`paper/` 與 `obsidian_workspace/paper/`（英文最終報告暫不推送，保留本機）、`obsidian_workspace/.obsidian/`、MATLAB/Simulink 暫存檔（`slprj/`、`*.slxc`）、大型 `.mat`/`.png`/`.pdf` 實驗二進位（`results/` 預設僅追蹤可審閱之 `.json`/`.csv`/`.tex`/`.md` 文字證據）與 `__pycache__/`。
- **歷史歸檔**：早期 S0 接手快照與 S1 輪胎驗證完整過程保留於 `docs/history/s0_intake/` 與 `docs/logs/` 供追溯。
