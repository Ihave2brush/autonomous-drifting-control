# Autonomous Steady-State Drifting Control

針對 **D-segment 中型後驅房車（1,750 kg）** 於定圓 Skidpad（`R* = 25 m, V* = 15.0 m/s`）上的自主穩態甩尾控制研究。全案基於同一套物理真值模型（3-DOF 單軌 ＋ MF52 `235/45R18` Option B 靜載荷輪胎 ＋ 5D 旋轉不變極座標誤差）與統一評測標準 **Protocol v1.4 / Schema v1.1**（500 Hz RK4 子步邊界監控、終點連續整定 ≥ 1.5 s 至 20 s），同場對比 **LQR-5D**、**LTI Linear MPC**、**Adaptive RTI-SQP NMPC** 與 **RL-DR-Hist（PPO）**，並完成官方 MathWorks Toolbox 審計與 **Exp 10（2,480 次）** 雜訊／致動延遲敏感度分析。

> **快速入口**：[完整繁體中文報告](obsidian_workspace/06_Chinese_Full_Report.md) · [最終口頭報告指引](obsidian_workspace/07_Oral_Presentation_Guide.md) · [一頁總覽與 Q&A](obsidian_workspace/01_Executive_Summary_and_QA.md) · [Obsidian 總控台](obsidian_workspace/00_Dashboard.md) · [互動展示網頁](web/index.html)

---

## 核心成果總覽（Protocol v1.4）

| 評估維度 | LQR-5D | Linear MPC | NMPC (RTI-SQP) | RL-DR-Hist (PPO) |
|---|---:|---:|---:|---:|
| **標稱追蹤精度** (`Exp 4A` 最大 `e_r / e_β` RMSE) | `0.0047 m / 0.0012°` | `0.0047 m / 0.0012°` | **`0.0048 m / 0.0012°`** | `0.1353 m / 0.0371°` |
| **2D 有限時間恢復域** (`Exp 5A`, `169` 點；域內數) | `27/169 (16.0%, 21)` | `59/169 (34.9%, 31)`¹ | **`146/169 (86.4%, 87)`** | `127/169 (75.1%, 74)` |
| **中段大脈衝恢復時間** (`Exp 5B`: `B1 / B2 T_rec`) | `5.96 / 8.30 s` | `5.20 / 5.42 s` | **`4.58 / 1.74 s`** | `10.36 / 12.08 s` (`B1` 過衝 **`3.72 m`**) |
| **未知摩擦 `μ = 0.85 / 1.15 / 0.70`** (`Exp 6A e_r` RMSE) | `1.501 / 1.317 / 3.340 m` | `1.501 / 1.317 / 3.563 m` | `1.798 / 1.273 / 出界 (3.19 s)` | **`0.329 / 0.074 / 1.050 m`**（`0.85/1.15` 唯一收斂） |
| **跨半徑泛化 `R ∈ {20, 30} m`** (`Exp 8`, 給平衡參考) | `16/20` (`18/20` 存活) | **`20/20`** | **`20/20`** | `18/20` 嚴格整定（**`20/20` 存活**） |
| **平順度與桌面算力** (`4B / 5B-B1 δ̇` RMS；17 案 Mean) | `4.85 / 24.39 °/s` (`0.0016 ms`) | `1.88 / 20.19 °/s` (`0.0872 ms`) | `31.10 / 31.19 °/s` (`2.300 ms`) | **`1.73 / 12.32 °/s`** (`0.0070 ms`) |
| **雜訊與延遲 `Exp 10`** (`2,480` 次，各 `620`；`40 ms` 補償前後) | `467` 活 / `201` 復 (`14→44`) | `460` 活 / `219` 復 (**`0→63`**) | **`496` 活** / `236` 復 (`11→60`) | `490` 活 / **`266` 復** (`13→60`, `6A 60/155`) |

<sub>¹ 無約束 Linear MPC 消融為 `27/169`（與 `LQR-5D` 零差），證實 `+32` 點增益完全源自顯式約束。</sub>

- **關鍵洞察**：名義環境由 **NMPC** 奪下最大恢復域與毫米精度；未知路面摩擦下唯有具備「域隨機化＋6 步歷史窗」的 **RL-DR-Hist** 透過車速縮放自適應取得代表種子 `5/6` 常數 `μ` 恢復（3 種子 `4, 5, 4 / 6`）；**Exp 10** 則證明未補償 `20–40 ms` 延遲比一般 RTK 雜訊更具破壞力（名義補償可將 40 ms 總恢復由 `38 → 227/496`），而極端 `40×` 未濾波白雜訊雖有 `95–147/200` 存活，卻因高頻修盤中斷 `1.5 s` 終點保持，指引實車必須搭配狀態濾波器。
- **獨立驗證與工具箱審計**：純 JSON 乾淨環境下通過 **65/65 MATLAB** ＋ **5/5 Python PPO** 測試；Simulink／PyTorch 等價誤差 `< 3×10⁻¹³`（重播 `1.44×10⁻¹⁵`）；§4.7 `dlqr`/`quadprog` 169 點零差，NMPC 內層替換 `quadprog` 最大軌跡差 `8.19 mm`；Exp 10 NMPC `16/620` 警告步經 `quadprog` 重播零翻盤。詳見 [Exp 10 完整報告](results/exp10_sensing_delay/20261214T060001Z_full_matrix_a9d73443/REPORT.md) · [熱圖](obsidian_workspace/figures/exp10_recovery_matrix.png)。

---

## 專案架構

| 目錄 | 內容與用途 |
|---|---|
| [obsidian_workspace/](obsidian_workspace/00_Dashboard.md) | 中文完整研究報告（`06`）、最終口頭報告指引（`07`）、總結 Q&A（`01`）、圖表 `figures/` 與參考文獻 |
| [web/](web/index.html) | 免伺服器純靜態互動網站：9 場景 Skidpad 回放、169 點 2D RoA、Exp 10 320 組探索器與 Table I–V |
| [config/](config/README.md) | 全實驗唯一數值基準：`vehicle_params.json`、`equilibrium_spec.json`、`test_protocol.json`、`tier1_weights.json`、`eval_schema.json`、`exp10_sensing_delay.json` |
| `models/` · `controllers/` · `eval/` | 3-DOF 單軌動力學與 MF52 輪胎、四大控制器實作、500 Hz 閉迴路評測台與感測／延遲包裝器 |
| `simulink/` · `python/` | Simulink 8D 等價模型、`RTX 5090` 向量化 PPO 訓練（2×2 消融）與 JSON 匯出 |
| `experiments/` | 主實驗入口 `exp01_tire` ～ `exp10_sensing_delay`（含工具箱審計與雜訊延遲協調器） |
| `tests/` · `plotting/` · `utils/` | 自動化測試套件、IEEE Fig. 1–6 與 LaTeX Table II–IV 自動生成工具 |
| [results/](results/README.md) · `docs/` | 各實驗可審閱文字證據（`.json/.csv/.md/.tex`）、RL 策略權重與開發紀錄（`progress` / `handoff` / `decisions` / `logs`） |

---

## 快速開始

```bash
# 1. 開啟互動展示網站（或直接雙擊 web/index.html）
python3 -m http.server 8899 --bind 127.0.0.1 --directory web   # http://localhost:8899/

# 2. 執行 MATLAB 全套自動化測試（需 Base MATLAB + Simulink + Symbolic Math；exp09 另需 Control/Optimization/MPC）
matlab -batch "addpath(genpath(pwd)); results = runtests('tests'); disp(table(results)); assert(all([results.Passed]))"

# 3. 重現實驗範例（Exp 3 / Exp 5 / Exp 6 / Exp 7 MATLAB / Exp 10 驗證報告）
matlab -batch "addpath(genpath(pwd)); run_exp07_rl"
python3 experiments/exp10_sensing_delay/verify_full_matrix.py && python3 experiments/exp10_sensing_delay/report_full_matrix.py

# 4. PyTorch PPO 測試與 2×2 消融訓練（Docker）
docker run --rm --gpus all --user "$(id -u):$(id -g)" -e PYTHONPATH=/workspace -v "$PWD":/workspace -w /workspace \
  pytorch/pytorch:2.7.1-cuda12.8-cudnn9-runtime \
  bash -lc "python3 tests/test_ppo_truncation_bootstrap.py && python3 python/train_rl_ppo.py --ablation all && python3 python/export_rl_policy.py --ablation all"
```

---

## 範疇與排除說明

- **模擬前提**：量化結果皆來自 3-DOF 單軌定圓模擬（含 `|α| > 18.56°` 解析延伸段與不含動態載重轉移／四輪煞車之限制）；桌機計時不可直接宣稱車規硬即時。
- **Git 排除項目**（詳見 [.gitignore](.gitignore)）：英文論文原稿與 PDF（`paper/`、`obsidian_workspace/paper/`，暫留本機且待依最新數據重編）、大型 `.mat`/`.pt`/`.png` 暫存與 Exp 10 單試次分塊 `blocks/`。
