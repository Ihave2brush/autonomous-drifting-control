# Autonomous Steady-State Drifting Control

針對 **D-segment 中型後驅房車（1,750 kg）** 於固定半徑 Skidpad 圓軌上的自主穩態甩尾控制研究。專案以單一物理真值來源（3-DOF 非線性單軌模型 ＋ Option B 精確靜載荷擬合 Pacejka MF52 `235/45R18` 輪胎 ＋ 含 5% 保護底限之摩擦圓 ＋ 旋轉不變 5D 極座標路徑誤差）在統一 **Protocol v1.4 / Schema v1.1**（500 Hz RK4 子步邊界監控、嚴格終點持續整定 $\ge 1.5\thinspace \mathrm{s}$ 至 $t=20\thinspace \mathrm{s}$ 、含初始指令 $u_0$ 平滑度計算、30 欄分軸摩擦遙測）下同場評測四種代表性控制策略：**LQR-5D**、**LTI Linear MPC**（附無約束因果消融）、**Adaptive RTI-SQP NMPC** 與 **歷史堆疊域隨機化 PPO（RL-DR-Hist，完整 2×2 消融）**，並完成 MATLAB / Simulink / PyTorch GPU 精度分離驗證與官方 MathWorks Toolbox 真實後端交叉審計。

> **快速閱讀入口**：完整研究脈絡、嚴格定義、白話物理解釋、Exp 3 鞍點與 7 項前置檢查、全實驗圖表與 12 篇精簡核心實查 DOI 文獻，請直接閱讀 **[完整繁體中文研究報告](obsidian_workspace/06_Chinese_Full_Report.md)**；口試／匯報直接看 **[最終口頭報告指引](obsidian_workspace/07_Oral_Presentation_Guide.md)**（另附 **[一頁總覽與 Q&A](obsidian_workspace/01_Executive_Summary_and_QA.md)** 與 **[互動軌跡重播網頁](web/index.html)**）。
>
> **研究範疇說明**：本研究結果皆來自 3-DOF 單軌定圓模擬，部分大擾動軌跡使用了超出官方輪胎純側偏參考角域（ $|\alpha|>18.56^\circ$ ）之解析延伸模型；英文雙欄論文原稿與編譯 PDF（`paper/`、`obsidian_workspace/paper/`）暫不納入 GitHub 推送且待下輪依本版最新數據同步重編（已標注於 `docs/progress.md`）。

---

## 核心成果速覽（Protocol v1.4；R* = 25 m, V* = 15.0 m/s, Ts = 20 ms）

| 關鍵維度 | LQR-5D | Linear MPC | NMPC | RL-DR-Hist |
|---|---:|---:|---:|---:|
| **標稱追蹤精度**（Exp 4A Max `e_r` / `e_β` RMSE） | `0.0047 m / 0.0012°` | `0.0047 m / 0.0012°` | `0.0048 m / 0.0012°` | `0.1353 m / 0.0371°` |
| **2D 有限時間恢復域**（Exp 5A，169 點；域內/外插；面積 `/144`） | `27/169 (16.0%)`<br>`21/6 · 22.75` | `59/169 (34.9%)`<br>`31/28 · 50.25` | **`146/169 (86.4%)`**<br>**`87/59 · 126.50`** | `127/169 (75.1%)`<br>`74/53 · 113.50` |
| **無約束線性 MPC 因果對照**（Exp 5A） | `27/169` | 無約束 `27/169` → 有約束 `59/169` (`+32` 點) | — | — |
| **中段脈衝恢復**（Exp 5B B1 / B2 `T_rec`；B1 Max `|e_r|`） | `5.96 / 8.30 s` (`5.56 m`) | `5.20 / 5.42 s` (`4.84 m`) | **`4.58 / 1.74 s`** (`4.03 m`) | `10.36 / 12.08 s` (**`3.72 m`**) |
| **未知低摩擦 μ = 0.85**（Exp 6A `e_r` / `V` RMSE） | `1.501 m` / `0.84 m/s` | `1.501 m` / `0.84 m/s` | `1.798 m` / `0.76 m/s` | **`0.329 m` / `1.30 m/s`（唯一收斂）** |
| **未知高摩擦 μ = 1.15**（Exp 6A `e_r` / `V` RMSE） | `1.317 m` / `0.74 m/s` | `1.317 m` / `0.74 m/s` | `1.273 m` / `0.74 m/s` | **`0.074 m` / `1.16 m/s`（唯一收斂）** |
| **嚴重濕滑 μ = 0.70**（Exp 6A `e_r` / `V` RMSE） | `3.340 m` / `1.74 m/s` | `3.563 m` / `1.69 m/s` | 越界退出 (`t=3.19 s`) | **`1.050 m` / `2.47 m/s`（存活最低）** |
| **跨半徑泛化 R ∈ {20, 30} m**（Exp 8，給定平衡參考 `(x5*, u*)`） | `16/20`（`18/20` 存活） | **`20/20`** | **`20/20`** | `18/20` 嚴格整定（**`20/20` 存活**；凍結權重） |
| **平順度（含 `u_0`，4B +3 m / 5B-B1 轉向速率 RMS）** | `4.85 / 24.39 °/s` | `1.88 / 20.19 °/s` | `31.10 / 31.19 °/s` | **`1.73 / 12.32 °/s`（全場最柔和）** |
| **17 案同組桌面 CPU 耗時**（Mean / P95，Ryzen 9 9950X） | **`0.0016 / 0.0020 ms`** | `0.0872 / 0.6110 ms` | `2.300 / 5.988 ms` (`0%` 超時) | `0.0070 / 0.0080 ms` |
| **186 案全套桌面 CPU 耗時**（Mean / P95 / Max） | **`0.0015 / 0.0020 / 0.198 ms`** | `0.339 / 0.717 / 4.311 ms` | `2.016 / 4.622 / 21.14 ms` (`0.001%` 超時) | `0.0071 / 0.0080 / 0.046 ms` |

- **自動化測試與乾淨 Clone 重現性**：8 套 MATLAB 單元測試於**完全不含 gitignored `.mat` 權重檔之純 JSON 乾淨環境下全數 `65 / 65 PASS`**（`run_exp07_rl.m`、`rl_policy_controller.m` 與 `test_rl_policy.m` 優先載入已納入版本控制的 `_policy.json`）；Python 端另附 `tests/test_ppo_truncation_bootstrap.py` **5 / 5 PASS**（驗證 PPO 逾時截斷非共享張量與 500 Hz 子步終止）。
- **RL 完整 2×2 消融與嚴格獨立驗證選模**：早停與跨種子選模全程僅用與 Exp 4A–6C 及 Exp 8 零重疊之 161 點離網格驗證集，於修復 PPO 逾時重設緩衝區覆寫缺陷後重訓四組（`RL-Base` / `RL-Hist` / `RL-DR` / `RL-DR-Hist` × 3 種子）：加入 6 步歷史窗後，本次 3 個種子的表現較穩定（`RL-Hist` 3/3 未崩潰、單盲 5A `75.3 ± 1.7%`，但 `μ=0.85/1.15` 仍 `0` 收斂）；無歷史 `RL-DR` 陷入記憶缺失對沖（`0.6 ± 0.8%` 嚴格終點恢復）；僅 `RL-DR-Hist` 同時達 `75.7 ± 1.7%` 單盲 5A、驗證選中代表種子達 **5/6 常數 $\mu$ 恢復**（3 種子為 `4, 5, 4 / 6`；含 `0.85` 與 `1.15`）與最高域內恢復點（`74` vs. `RL-Hist` `44`）。
- **跨平台分精度分通道對齊**：Simulink 8D 開迴路差 `2.49e-13`；PyTorch `float64` 物理差 `2.31e-13`；`RL-DR-Hist` 匯出精度 `f64` 差 $\delta = 2.8\times 10^{-17}\thinspace \mathrm{rad}$ 、 $F_{x,r} = 9.1\times 10^{-13}\thinspace \mathrm{N}$ ，訓練推論 `f32` 差 $\delta = 5.4\times 10^{-9}\thinspace \mathrm{rad}$ 、 $F_{x,r} = 3.3\times 10^{-5}\thinspace \mathrm{N}$ ；Simulink 重播相同 RL 控制命令之 8D 軌跡差 **`1.44e-15`**。
- **官方 Toolbox 真實後端審計（§4.7）**：LQR（`dlqr`）與 Linear MPC（`quadprog`）169 點恢復域零差異（`27/27`, `59/59`，`roa_recomputed: true`）；修正 `nmpc_controller.m` 內層後端傳遞並於執行期斷言實際求解器後，NMPC 內層 QP 替換官方 `quadprog` 在 Exp 4 產生 `max_er_rmse_diff = 0.00174 m`、**最大徑向軌跡差 `8.19 mm`（`0.00819 m`）**，自寫 `solve_qp_base`（`1.611 ms`）較官方 `quadprog`（`7.171 ms`）快 **`4.45×`**；官方 `nlmpc`（`fmincon`, `MaxIter=40`）於 Exp 4B 較慢整定（`8.02 s` vs. `2.70 s`，`226.15 ms`），且於 Exp 4A 反例 `4A_p3deg_p05m` 未恢復（`max |e_r| = 6.006 m`、`987.68 ms/step`）。
- **量測雜訊與固定致動延遲敏感度（Exp 10，2,480 次完整矩陣）**：於統一 Protocol v1.4 下掃描 OXTS RT3000 v4 換算雜訊 `{0×, 1×, 10×, 40×}` × 固定延遲 `{0, 20, 40 ms}` × 名義模型補償 `{off, on}`，總存活 `1,913/2,480`、恢復 `922/2,480`。RTK 等級 `1×` 影響輕微；未補償 `40 ms` 延遲使 `Linear-MPC` 於名義三工況（`4B, B1, B2`，`0×–10×`）由 `63/63` 崩跌至 `0/63`（全期含 `40×` 為 `0/124`），開啟名義前推補償後皆救回 **`63/63`**（全配對 `20 ms` `137→255/496`、`40 ms` `38→227/496`），甚至在未知低摩擦 `6A_mu_085` 亦將 `RL-DR-Hist` 於 `40 ms`（`0×+1×`）由 `0/11` 救回 `11/11`；`40×` 無濾波白雜訊因 50 Hz 高頻修盤（中位數 `49.5–79.0 °/s`）無法連續維持終點 `1.5 s` 帶而全數 `0/200` 恢復（仍各有 `95–147/200` 存活）；NMPC `16/620` 試次警告步經官方 `quadprog` 重播後存活與恢復判定 **0 次改變**。見 [Exp 10 完整紀錄](docs/logs/2026-12-14_exp10_full_matrix.md) · [REPORT.md](results/exp10_sensing_delay/20261214T060001Z_full_matrix_a9d73443/REPORT.md) · [熱圖](obsidian_workspace/figures/exp10_recovery_matrix.png)。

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
│   ├── 03_Methodology_and_Decisions.md # DOC-02 方法論與架構決策日誌（ADR-001~020）
│   ├── 04_Verification_and_Experiment_Log.md # DOC-03 全實驗數據與檢核總帳
│   ├── 05_Verified_References.md     # 12 篇精簡核心實查 DOI 參考文獻與範疇界定
│   └── figures/                      # 論文與報告使用之 6 張高解析 PNG 圖表（Fig. 1–6）
│
├── web/                       # 【互動展示網頁】純靜態 Skidpad 軌跡重播與 169 點恢復域探測器
│   ├── index.html             # 雙擊即可本機開啟（免安裝相依套件）
│   └── data/showcase_data.js  # 9 組場景 37 條 25 Hz 實測軌跡資料
│
├── config/                    # 【凍結規格與參數檔】全實驗唯一數值基準
│   ├── vehicle_params.json    # D-segment 車體、Option B MF52 輪胎與致動器上下限
│   ├── equilibrium_spec.json  # Exp 3 平衡點、3D/5D 解析 Jacobian、特徵值與能控性
│   ├── test_protocol.json     # Protocol v1.4：500 Hz 子步監控、嚴格終點 1.5 s 恢復帶與 Exp 2–7 規格
│   ├── tier1_weights.json     # 模型式三控制器共用凍結權重 (Q_5, R, P_5, N_p=25)
│   └── eval_schema.json       # Schema v1.1：30 欄時序 CSV 與完整求解／穩態視窗遙測格式
│
├── models/                    # 【物理 Plant 與分析模組】輪胎、3-DOF 動力學、5D 極座標、平衡求解與線性化
├── controllers/               # 【四大控制器】LQR、Linear MPC (含無約束選項)、Adaptive RTI-SQP NMPC、RL JSON 推論
├── eval/                      # 【統一閉迴路評測台】500 Hz RK4 子步監控模擬器與 9 大類指標計算
├── simulink/                  # 【Simulink 驗證】drift_eval_harness.slx 建置與等價對齊腳本
├── python/                    # 【PyTorch GPU 訓練】RTX 5090 向量化環境、PPO 訓練（2×2 消融）與 JSON/MAT 匯出
│
├── experiments/               # 【實驗主入口 Exp 01–10】
│   ├── exp01_tire/            # S1 輪胎擬合與 Option B 精確靜載荷擬合
│   ├── exp02_plant/           # 3-DOF 開迴路 Power Oversteer 與步長收斂驗證
│   ├── exp03_equilibrium/     # 穩態平衡點、存在視窗掃描、鞍點與 5D 能控性分析
│   ├── exp04_lqr/             # LQR-3D / LQR-5D 全套評測
│   ├── exp05_linear_mpc/      # LTI Linear MPC 全套評測＋無約束 169 點消融
│   ├── exp06_nmpc/            # Adaptive RTI-SQP NMPC 全套評測
│   ├── exp07_rl/              # 匯出 RL 策略（2×2 四組消融，直接讀取已追蹤 JSON）評測
│   ├── exp08_generalization/  # R = 20 m / 30 m 跨半徑泛化（含凍結權重 RL）
│   ├── exp09_toolbox_audit/   # §4.7 官方 MathWorks Toolbox 真實後端交叉審計
│   └── exp10_sensing_delay/   # 量測雜訊、固定致動延遲與名義模型補償
│
├── tests/                     # 【自動化測試套件】既有 8 個 MATLAB 測試檔、Exp 10 包裝器測試與 Python PPO 測試
├── plotting/                  # 【出圖與自動製表】產生 Fig. 1–6 與零手抄 LaTeX 表格
├── utils/                     # 共用 IEEE 出圖樣式與匯出工具
├── results/                   # 【實驗文字證據】各實驗 JSON 摘要、30 欄 CSV 軌跡、RL 策略 JSON 與 .tex 表格
└── docs/                      # 【專案開發紀錄】研究計畫、S1 技術報告、進度／交接／決策與日期日誌
```

---

## 快速開始

### 1. 開啟互動式軌跡與 2D 恢復域展示網頁（免 MATLAB）
直接以瀏覽器開啟 `web/index.html`，或在專案根目錄執行：
```bash
python3 -m http.server 8899 --bind 127.0.0.1 --directory web
# 瀏覽器開啟 http://localhost:8899/
```

### 2. 執行 MATLAB 自動化測試（含 Exp 10 包裝器）
```bash
matlab -batch "addpath(genpath(pwd)); results = runtests('tests'); disp(table(results)); assert(all([results.Passed]))"
```
> 僅需 Base MATLAB、Simulink 與 Symbolic Math Toolbox 即可執行全部主流程與 Exp 7（`exp09_toolbox_audit` 另需 Control System / Optimization / MPC Toolbox）。

### 3. 重現各階段實驗（範例）
```bash
# Exp 3：平衡點求解、存在視窗掃描與 3D/5D 線性化
matlab -batch "addpath(genpath(pwd)); run_exp03"

# Exp 5：Linear MPC 全套評測＋無約束因果消融
matlab -batch "addpath(genpath(pwd)); run_exp05_lmpc"

# Exp 6：Adaptive RTI-SQP NMPC 全套評測（Exp 4A–6C）
matlab -batch "addpath(genpath(pwd)); run_exp06_nmpc"

# Exp 7 (MATLAB 端)：直接讀取倉庫內已追蹤之 4 組 _policy.json 執行評測
matlab -batch "addpath(genpath(pwd)); run_exp07_rl"

# Exp 7 (Python/PyTorch GPU)：於 Docker 容器執行 PPO 截斷單元測試與 2×2 消融重訓
docker run --rm --gpus all --user "$(id -u):$(id -g)" \
  -e PYTHONPATH=/workspace -v "$PWD":/workspace -w /workspace \
  pytorch/pytorch:2.7.1-cuda12.8-cudnn9-runtime \
  bash -lc "python3 tests/test_ppo_truncation_bootstrap.py && python3 python/train_rl_ppo.py --ablation all && python3 python/export_rl_policy.py --ablation all"

# Exp 10：量測雜訊、固定致動延遲與補償之 2,480 次完整版協調執行與後處理驗證
python3 experiments/exp10_sensing_delay/run_full_matrix.py
python3 experiments/exp10_sensing_delay/verify_full_matrix.py && python3 experiments/exp10_sensing_delay/report_full_matrix.py
```

---

## 環境與排除項目說明

- **已透過 `.gitignore` 排除**：`paper/` 與 `obsidian_workspace/paper/`（英文最終論文原稿與 PDF 暫不推送、且本輪尚未同步重編，詳見 `docs/progress.md`）、`obsidian_workspace/.obsidian/`、MATLAB/Simulink 暫存檔（`slprj/`、`*.slxc`）、大型 `.mat`/`.pt`/`.png`/`.pdf` 二進位（`results/` 追蹤可審閱之 `.json`/`.csv`/`.tex`/`.md` 文字證據與 RL `_policy.json` 權重）與 `__pycache__/`。
- **歷史歸檔**：早期 S0 接手快照與 S1 輪胎驗證完整過程保留於 `docs/history/s0_intake/` 與 `docs/logs/` 供追溯。
