# 計畫檢查與實驗結果紀錄（含成果認定標準與 IEEE 圖表總帳）

> **文件編號**：DOC-03（Verification Checklist & Experiment Log）  
> **版本／更新日期**：v1.9（2026-12-02，ADR-020 完成 Protocol v1.4 / Schema v1.1 與 25 項審查修正：無約束 LMPC 消融、2×2 RL 重訓、真實 NMPC `quadprog` 審計、乾淨 clone 65/65 MATLAB＋5/5 PPO 測試全過；**註：英文 IEEE PDF `paper/main.pdf` 待下輪同步重編**）  
> **配套文件**：[02_Master_Task_Plan](02_Master_Task_Plan.md)（任務計畫）、[03_Methodology_and_Decisions](03_Methodology_and_Decisions.md)（設計決策與工具選型）

---

## 一、成果定義與審稿級宣稱標準（Evidence-to-Claim Rubric）

為延續團隊既有實驗紀錄的嚴謹度、避免過度宣稱，本專案對每一項實驗結果統一分為四個成果等級，**僅達 Level 3 以上之數據可直接作為 IEEE 論文主結論依據**：

| 成果等級 | 定義標準 | 論文中使用方式 |
|---|---|---|
| **L0 — 探索／未驗證** | 單次試跑、參數尚未鎖定、或測試腳本未通過重現性檢查 | 僅供內部除錯，不寫入報告 |
| **L1 — 前導診斷證據** | 獨立重跑可重現，但屬於不同車型／物理引擎／舊規格（例如 WheeledLab MuSHR 實驗） | 可於 Introduction / Discussion 或 RL 設計動機中引用作為「經驗啟發與邊界對照」，**不可**放入主對照表 |
| **L2 — 單點功能驗證** | 使用凍結參數檔通過數值檢查與單一工況測試，但尚未完成跨控制器同條件對照 | 可作為模組驗證圖（如實驗一輪胎曲線、實驗二開迴路現象） |
| **L3 — 論文級對照成果** | 在鎖定的固定數值與通訊格式（`vehicle_params.json` + `test_protocol.json`）下完成多組／網格定量評估、獨立重跑零差異（確定性控制）或多種子統計（RL），並完整記錄九項指標與失效邊界 | **可直接寫入 IEEE 主表與主結論** |

---

## 二、專案總進度檢核看板（Gate Tracker）

| 階段 | 對應任務 | 目前狀態 | 成果等級 | 關鍵阻擋／下一步動作 |
|---|---|---|---|---|
| **S1（實驗一）** | MF52 235/45R18 簡化 Pacejka 與摩擦圓擬合 | **已簽核結案**（14/14 通過、SHA256 一致） | `L2` | 4,300 N 基準原封保留並完成 `Fig. 1` |
| **前導線（WheeledLab）** | MuSHR 單向／泛化／反向／雙向 PPO 實驗 | **已完成並歸檔** | `L1`（前導診斷） | 經驗已轉化為 P5 RL 設計規格；不再於主線期中擴增 MuSHR 訓練 |
| **P0** | S1 簽核＋Option B 前後輪擬合＋3 份 JSON 固定數值與通訊格式凍結 | **已通過（Gate P0）** | `L2` | `vehicle_params.json` (`v1.0`)、`eval_schema.json` (`v1.0`) 凍結； $\lvert 2D_w - \mu_{\mathrm{nom}}F_z\rvert = 0.0\text{ N}$ |
| **P1（實驗二）** | S2 3-DOF 整車模型＋開迴路 Power Oversteer 驗證 | **已通過（Gate P1）** | `L2` | `test_vehicle_model.m` 11/11 通過；步驟收斂誤差 `2.173e-8`、極座標等價誤差 `< 1.2e-10` |
| **P2（實驗三＆雙平台等價）** | S3 平衡點求解、3D/5D 線性化＋Simulink 評測台＋PyTorch RTX 5090 複刻 | **已通過（Gate P2）** | `L3` | `test_equilibrium.m` 6/6、Simulink 8D 誤差 `2.487e-13`、`test_eval_harness.m` 8/8、PyTorch `float64` 誤差 `2.309e-13`（332k steps/s） |
| **P3（Tier 1）** | **LQR (3D/5D) vs Linear MPC（含無約束消融）** 完成實驗四～六 | **已通過（Protocol v1.4 更新）** | `L3` | 恢復域由 `27/169`（無約束 LMPC 亦精確 `27/169`）擴張至 `59/169`（`+32` 點全源自約束）；17 案同組耗時 `0.0016 / 0.0872 ms` |
| **P4（Tier 2）** | **NMPC** 完成實驗四～六與模型式三方對比 | **已通過（Protocol v1.4 更新）** | `L3` | `test_nmpc.m` 7/7 通過；恢復域 **146/169 (86.4%，域內 87)**；`163,282` 步嚴格收斂 `99.994%`（`20` MaxIter、`2` 重試、`0` 無解／備援）；17 案 `2.300 ms` / 186 案 `2.016 ms`（Max `21.14 ms`） |
| **P5（Tier 3）** | **RL（實驗七，完整 2×2 消融）** RTX 5090 重訓＋純 JSON 匯出驗證 | **已通過（Protocol v1.4 更新）** | `L3` | 乾淨 clone 純 JSON **65/65 MATLAB＋5/5 PPO 測試通過**；`RL-DR-Hist` 3 種子單盲 `75.7 ± 1.7%`（選中 **127/169, 域內 74**），選中代表種子 Exp 6A `5/6` 恢復（3 種子 `4,5,4`；`0.85: 0.329 m`, `1.15: 0.074 m`），Simulink 重播相同命令 8D 軌跡差 `1.44e-15`，桌面推論 `0.0070 ms` |
| **P6 & §4.7** | 中文完整報告、互動網頁與官方 Toolbox 真實後端審計（**英文 PDF 待下輪同步**） | **§4.7 / 報告 / 網頁已完成；英文 PDF 待辦** | `L3` | §4.7 `fsolve`/`dlqr`/`quadprog`（含 NMPC 內層真切換 `1.74 mm` 差且快 `4.45×`）/`nlmpc` 審計全數更新；**本機 `paper/main.tex` / `paper/main.pdf` 目前為 ADR-019 舊版，已標注待下輪依最新數據同步重編** |

---

## 三、已達成實驗結果盤點與歸納

### 3.1 MATLAB 主線｜實驗一（S1 輪胎模型驗證，2026-11-17 執行／11-19 報告）
- **測試條件與來源**：位於 `/data/autonomous-drifting/`（正式 run `20261117T160612199Z_58c6a8a6`，詳見 [tire_parameters.m](../config/tire_parameters.m) 與 [s1_technical_report.md](../docs/s1_technical_report.md)）。採用本機 MATLAB R2026a 官方 `Mid-size passenger car 235/45R18`（MF52 輸出），固定單輪垂向載荷 $F_{z,w} = 4{,}300\text{ N}$ 、 $V_x = 27.78\text{ m/s}$ 、零外傾、 $|\alpha| \le 0.3239\text{ rad}$（ $\pm 18.56^\circ$ ）。
- **已鎖定四係數與衍生值**： $B = 14.398374\text{ rad}^{-1}$ 、 $C = 1.464007$ 、 $D_w = 4679.9875\text{ N}$ 、 $E = -1.627093$ ；等效峰值摩擦 $\mu_{\mathrm{eff}} = D_w/4300 = 1.088369$ ；原點側偏剛度 $C_\alpha = 98{,}650.96\text{ N/rad}$ ；峰值側偏角 $\alpha_{\mathrm{peak}} = 5.002^\circ$ 。
- **已量測結果**：

| 驗證項目 | 量測結果 | 工程判讀 |
|---|---|---|
| 簡化側向力對官方模型 RMSE | **130.29 N** | 約佔單輪峰值側向力（~3,500–4,500 N）之 3%–4%，對 3-DOF 控制研究已具足夠精度 |
| 最大側向力誤差 | **204.92 N** | 人工驗收時須確認此誤差未造成 15°–40° 大側滑角段之錯誤斜率符號 |
| 原點側偏剛度相對誤差 | **≈ 0.244%** | 線性區準度極高，有利於正常過彎基準與小角度線性化 |
| 自動數值測試與重跑一致性 | **14／14 通過**；兩次獨立 MATLAB 工作階段 14 項指標與 7 組陣列差異為 **0** | 具備完整數值重現性 |
| 輸出圖表 | 純側偏、合成滑移、摩擦圓共 3 張圖 | 經字體／欄寬微調即可作為 IEEE `Fig. 1` |

- **可定義之成果與答案歸納**：
  - **可宣告（簽核後）**：已建立來源明確、可完全重現的 4 係數簡化 Pacejka 與摩擦圓模型，能以 < 4% RMSE 近似官方中型房車輪胎純側偏行為，並定量描述後輪縱向驅動力對側向抓地力的壓縮效應。
  - **不可過度宣稱**：尚未包含完整 MF52 之左右不對稱／偏移項、垂向載荷敏感性（固定 4,300 N）與輪胎弛豫長度（Relaxation Length），此項限制須明寫於論文 Section II 與 VI。

---

### 3.2 前導研究線｜本機 WheeledLab（MuSHR）RL 甩尾基準實驗（2026-10-30）
> **成果定位**：`L1 — 前導技術與設計教訓驗證`。來源檔案為外部獨立 WheeledLab 專案歸檔（`project_status_20261030.md` 及各子批次報告）。

| 實驗批次 | 核心量化結果 | 來源報告（外部前導歸檔） | 歸納出的關鍵答案與對本專題 P5（實驗七）的直接指導 |
|---|---|---|---|
| **單向 MuSHR PPO 完整訓練**（1024 env × 5000 updates，103.3 分鐘） | 3 種子合計 0 → **1,082 圈**；越界 1,022 → **105 次（−89.7%）**；有效側滑 ~41.5%；單彎最大 $\lVert\beta\rVert = 39.40^\circ$ 、反打 98.65% | `reproduction_report.md`、`analysis.md` | **證實**：GPU 平行 PPO 確實能從零學出大側滑反打控制。<br>**警訊**：油門飽和率達 **99.86%**（未裁切 raw 輸出達 ±100–350，見 `states_50hz.csv`），顯示**無界高斯＋硬裁切＋無平滑懲罰會導致 Bang-Bang 失真** → 本專題 P5 必須強制使用 `tanh` 有界增量動作與變化率懲罰。 |
| **9 組彎道半徑零樣本泛化**（0.6 / 0.8 / 1.2 m） | 0.8 m 重現；0.6 m 實際彎道半徑仍為 **0.794 m**；1.2 m 僅 **3 圈、3,445 次越界**、側滑掉至 2.75% | `curve_generalization/report.md` | **歸納原因**：輸入世界座標 `(x, y, yaw)` 會使策略背誦固定幾何而非學習回饋控制 → 本專題 P5 **全面禁止絕對 `(X, Y, ψ)` 輸入**，改用旋轉不變 5 維極座標誤差 `[v_x, v_y, r, e_r, e_χ]`。 |
| **順時針反向出生測試**（凍結單向模型） | 順時針 **0 圈**、逆時針 **758 圈**、越界 703 次（10–30 s 有 >96% 轉回逆時針） | `reverse_direction/report.md` | **歸納原因**：無方向／對稱性條件化時，策略完全鎖死在訓練方向。 |
| **雙向 PPO 完整訓練與獨立驗證**（5000 updates，110.7 分鐘） | 逆／順時針 434／448 圈（獨立測 284／296 圈）、錯向整圈 **0**；但路徑誤差 **0.58–0.62 m**、受控側滑僅 **1.4%–4.9%**、油門飽和 82–87%、轉向速率 ~3.7 rad/s | `bidirectional/report.md`、`direction_validation/report.md` | **歸納原因**：獎勵項（`turn_energy` 與線性 `cross_track`）互相拉扯會誘發「大圓衝速不貼線」，且直接訓雙向會稀釋精度 → 本專題 P5 改採**以貼圓門控之平衡點高斯核獎勵**，未來若需雙向直接採**輸入／輸出鏡像對稱化（Mirroring）**。 |

---

## 四、待執行實驗紀錄卡（Exp 2 – Exp 7 填報模板）

> 每完成一組實驗，將凍結數據填入對應紀錄卡並標註成果等級（`L2`/`L3`）與證據檔案路徑。

### 4.1 實驗二｜3-DOF 非線性車輛開迴路動態驗證（P1）
- **狀態**：`[x] 已通過（Gate P1）` ｜ **成果等級**：`L2`
- **測試條件**： $V_0 = 12.0\text{ m/s}$ ，固定 $\delta = +8.0^\circ$ ，掃描 $F_{x,r} / (\mu_{\mathrm{nom},r} F_{z,r}) \in \lbrace 0.10, 0.40, 0.70, 0.90\rbrace$（名義 $\mu_{\mathrm{nom},r} F_{z,r} = 9{,}198.48\text{ N}$ ），模擬 $10.0\text{ s}$（`dt = 0.002 s`）。證據檔：[exp02_summary.json](../results/exp02_plant/exp02_summary.json)。
- **紀錄表**：

| 工況 $F_{x,r}/(\mu_r F_{z,r})$ | 峰值 $\lVert\beta\rVert$ (deg) | 峰值 $r$ (rad/s) | 後輪可用 $F_{y,r,\mathrm{cap}}$ (N) | 動態分類（正常／臨界／Spin-out） |
|---:|---:|---:|---:|---|
| 0.10 (`919.85 N`) | 2.24 | 0.667 | 9,152.37 | Stable Cornering |
| 0.40 (`3,679.39 N`) | 176.03 | 1.648 | 8,430.54 | Delayed Power Oversteer → Spin-out ($t_{\lvert\beta\rvert\ge 70^\circ}=3.582\text{ s}$) |
| 0.70 (`6,438.93 N`) | 177.86 | 2.754 | 6,569.03 | Rapid Power Oversteer → Spin-out ($t_{\lvert\beta\rvert\ge 70^\circ}=1.692\text{ s}$) |
| 0.90 (`8,278.63 N`) | 179.96 | 3.684 | 4,009.52 | Immediate Violent Spin-out ($t_{\lvert\beta\rvert\ge 70^\circ}=1.172\text{ s}$) |

- **歸納答案**：確認當後軸驅動力達 $0.40\thinspace \mu_r F_{z,r}$ 以上時即壓縮 $F_{y,r,\mathrm{cap}}$ 並觸發 Power Oversteer 進而 Spin-out；`dt = 0.002 s` vs `0.0005 s` 步長收斂最大 8D 狀態誤差 **`2.173e-8`**，極座標 ODE 與全域座標誤差 **`1.197e-10 m` / `4.856e-12 rad`**；Simulink `drift_eval_harness.slx` 開迴路 8D 等價誤差 **`2.487e-13`**、PyTorch `float64` 等價誤差 **`2.309e-13`**。

---

### 4.2 實驗三｜穩態甩尾平衡點與局部穩定性分析（P2）
- **狀態**：`[x] 已通過（Gate P2，已依 ADR-012 更新至 V*=15.0 m/s）` ｜ **成果等級**：`L3`
- **基準工況（ADR-009 / ADR-012）**： $R^{\ast} = 25.0\text{ m}$ 、 $V^{\ast} = 15.0\text{ m/s}$ 、 $\mu = \mu_{\mathrm{nom}}$ 、CCW（ $r^{\ast} = +0.600\text{ rad/s}$ 、 $a_c = 9.00\text{ m/s}^2 = 0.917g$ 、 $a_c/(\mu_r g) = 0.841$ ）。證據檔：[exp03_equilibrium_summary.json](../results/exp03_equilibrium/exp03_equilibrium_summary.json)、[equilibrium_spec.json](../config/equilibrium_spec.json)。
- **平衡點與特徵值紀錄表**：

| 平衡點類型 | $\beta^{\ast}$ (deg) | $\delta^{\ast}$ (deg) | $F_{x,r}^{\ast}$ (N) | $F_{x,r}^{\ast}/(\mu_r F_{z,r})$ | 殘差 $\lVert\dot{x}\rVert_\infty$ | 3D 狀態矩陣特徵值 $\lambda(A_3)$ | 穩定性判定 | 5D 能控性 |
|---|---:|---:|---:|---:|---:|---|---|---|
| 正常過彎平衡點 | `+0.609` | `+6.566` | 755.00 | 0.0821 | `1.90e-15` | `-0.1591, -7.6622, -8.2157` | 開迴路穩定 | 滿秩 5/5 (`cond=4.15e3`) |
| **目標甩尾平衡點** | **`-12.416`** | **`-6.602`** | **2,480.69** | **0.2697** | **`3.16e-15`** | **`-12.6089, +0.0507, +4.2644`** | **鞍點不穩定（2 正實部）** | **滿秩 5/5 (`cond=1.46e4`)** |

- **歸納答案**：揭示 Option B 乾地輪胎之精確鞍結分岔窗口為 $a_c / (\mu_r g) \in [0.805, 0.900]$（於 $R^{\ast}=25\text{ m}$ 對應 $V \in [14.70, 15.55]\text{ m/s}$ 、於 $V^{\ast}=15.0\text{ m/s}$ 對應 $R \in [23.50, 26.00]\text{ m}$ 與 $\mu_{\mathrm{scale}} \in [0.930, 1.040]$ ；而 $V=12\text{ m/s}$ 則須濕滑路面 $\mu_{\mathrm{scale}} \in [0.600, 0.670]$ 方存在甩尾解）。在名義工作點 $V^{\ast}=15.0\text{ m/s}$ 下， $\alpha_f^{\ast}=+2.646^\circ$ 、 $\alpha_r^{\ast}=+15.618^\circ$ 皆嚴格落於官方 MF52 $\pm 18.56^\circ$ 域內（距上限具 `2.94°` 餘裕），同 $a_c$ 泛化組 `(20 m, 13.42 m/s)` 與 `(30 m, 16.43 m/s)` 之 $\alpha_r^{\ast}$ 亦為 `15.22° / 15.90°` 全數落於官方域內；5D 開迴路特徵值除 3D 鞍點外另含中性圓軌跡對 $\pm 0.6000i$ ，Symbolic vs 有限差分 Jacobian 最大誤差 `2.035e-8`，且具備 5/5 完全能控性，直接證成閉迴路回授之必要性。

---

### 4.3 實驗四｜穩態甩尾控制與圓周偏離修正（全四控制器已填）
- **狀態**：`[x] Tier 1 (LQR & Linear MPC)` ｜ `[x] Tier 2 (NMPC)` ｜ `[x] Tier 3 (RL-DR-Hist)` ｜ **成果等級**：`L3`
- **子測試 4A（4 組小偏差 $t \in [5, 20]\text{ s}$ 範圍值）＆ 子測試 4B（大徑向偏離 $e_{r,0} = \pm 3.0\text{ m}$ 修正）**：證據檔：[lqr_tier1_summary.json](../results/exp04_lqr/lqr_tier1_summary.json)、[lmpc_tier1_summary.json](../results/exp05_linear_mpc/lmpc_tier1_summary.json)、[nmpc_tier2_summary.json](../results/exp06_nmpc/nmpc_tier2_summary.json)、[rl_tier3_summary.json](../results/exp07_rl/rl_tier3_summary.json)。

| 控制器 | 穩態 RMSE $e_\beta$ (deg) | 穩態 RMSE $e_r$ (m) | 穩態 RMSE $e_{\dot\psi}$ (rad/s) | $e_{r,0}=+3\text{ m}$ 整定時間 $T_{\mathrm{rec}}$ (s) | $e_{r,0}=-3\text{ m}$ 整定時間 $T_{\mathrm{rec}}$ (s) | 完整控制變化量 RMS（含 $u_0$，4B +3/-3 m） | 17 案同組 / 186 案全套 Mean (ms) |
|---|---:|---:|---:|---:|---:|---:|---:|
| **LQR-3D（對照組）** | `0.0000` | `0.287–0.452` (4A)；**`2.083 / 2.086` (4B 漂移)** | `0.0000` | N/A（不收斂回圓） | N/A（不收斂回圓） | `0.00°/s, 0.0 N/s` | `0.0018 / —` |
| **LQR-5D** | `0.0009–0.0012` (4A)；`0.0060 / 0.0103` (4B) | `0.0037–0.0047` (4A)；`0.0283 / 0.0279` (4B) | `0.0001–0.0002` (4A)；`0.0010 / 0.0016` (4B) | `2.74` | `3.46` | `4.85 / 5.59 °/s`, `2,199.5 / 3,006.0 N/s` | **`0.0016 / 0.0015`** |
| **Linear MPC (5D)** | `0.0009–0.0012` (4A)；`0.0060 / 0.0076` (4B) | `0.0037–0.0047` (4A)；`0.0282 / 0.0248` (4B) | `0.0001–0.0002` (4A)；`0.0010 / 0.0011` (4B) | `2.74` | **`2.38`** | `1.88 / 2.97 °/s`, `2,106.2 / 2,831.0 N/s` | `0.0872 / 0.3394` |
| **NMPC (5D)** | `0.0008–0.0012` (4A)；**`0.0045 / 0.0064`** (4B) | **`0.0027–0.0048`** (4A)；**`0.0226 / 0.0200`** (4B) | `0.0001–0.0002` (4A)；**`0.0007 / 0.0010`** (4B) | **`2.70`** | `2.40` | `31.10 / 16.54 °/s`, `3,417.2 / 2,834.2 N/s` | `2.300 / 2.016` |
| **RL-DR-Hist (5D)** | `0.0330–0.0371` (4A)；`0.0568 / 0.0432` (4B) | `0.0997–0.1353` (4A)；`0.2777 / 0.1994` (4B) | `0.0016–0.0033` (4A)；`0.0086 / 0.0051` (4B) | `6.54` | `6.18` | **`1.73 / 0.55 °/s`, `1,299.8 / 1,199.5 N/s`** | `0.0070 / 0.0071` |

- **歸納答案（Protocol v1.4）**：(1) Exp 4B 實證 LQR-3D 永久圓心漂移，全部四組 5D 控制器均穩定回歸 $R^{\ast}=25\text{ m}$ ；(2) 補算首步控制變化 $u_0 \to u_1$ 後，`RL-DR-Hist` 於 Exp 4B（`+3 / -3 m`）同時在轉向速率（`1.73 / 0.55 °/s`）與驅動力變化率（`1,300 / 1,200 N/s`）雙通道超越 Linear MPC（`1.88 / 2.97 °/s`）拿下最平順第一名；(3) 17 案同組計時中，`RL-DR-Hist`（`0.0070 ms`）較 Linear MPC（`0.0872 ms`）快 `12.5×`、較 NMPC（`2.300 ms`）快 `329×`。

---

### 4.4 實驗五｜擾動恢復能力與 2D 有限時間恢復域（全四控制器＋無約束 LMPC 消融）
- **狀態**：`[x] Tier 1 (LQR & Linear MPC + Unconstrained)` ｜ `[x] Tier 2 (NMPC)` ｜ `[x] Tier 3 (RL 2×2 消融)` ｜ **成果等級**：`L3`
- **子測試 5A**：13×13 初始擾動切片（ $\Delta\beta_0 \in [-30^\circ, +30^\circ]$ × $\Delta r_0 \in [-1.2, +1.2]\text{ rad/s}$ ，169 點，Protocol v1.4 嚴格終點持續 1.5 s 整定＋500 Hz 子步終止）。
- **子測試 5B**： $t = 5.0\text{ s}$ 中段脈衝（Case B1 加劇自旋 $-12^\circ, +0.5\text{ rad/s}$ ；Case B2 打散側滑 $+12^\circ, -0.4\text{ rad/s}$ ）。

| 控制器 | 5A 嚴格終點恢復率（域內 / 外插） | 5A 二維梯形恢復面積 ($/144\thinspace \text{deg}\cdot\text{rad/s}$) | 5B-B1（加劇自旋） $T_{\mathrm{rec}}$ / Max $\lvert e_r\rvert$ | 5B-B2（打散側滑） $T_{\mathrm{rec}}$ / Max $\lvert e_r\rvert$ | 186 案求解遙測（嚴格收斂 / MaxIter / 備援） | 主要失效模式 |
|---|---:|---:|---:|---:|---:|---|
| **LQR-5D** | `27/169` (`15.98%`；`21 / 6`) | `22.75` (存活 `130`) | `5.96 s` / `5.56 m` | `8.30 s` / `5.98 m` | `100% / 0 / 0` | `beta=25`, `e_r=14`, `unsettled=103` |
| **Linear MPC（無約束消融）** | `27/169` (`15.98%`；`21 / 6`) | `22.75` (存活 `130`) | —（對照隔離） | —（對照隔離） | 解析無約束解 | 與 LQR-5D 100% 一致（因果對照） |
| **Linear MPC（受限）** | `59/169` (`34.91%`；`31 / 28`) | `50.25` (存活 `135`) | `5.20 s` / `4.84 m` | `5.42 s` / `2.02 m` | `154,159/154,163 (99.997%) / 4 / 0` | `beta=24`, `e_r=10`, `unsettled=76` |
| **NMPC** | **`146/169` (`86.39%`；`87 / 59`)** | **`126.50`** (存活 `146`) | **`4.58 s`** / `4.03 m` | **`1.74 s` / `0.99 m`** | `163,273/163,282 (99.994%) / 20 / 0`（SQP 重試 `2`） | `beta=17`, `e_r=1`, `vx=5`, `unsettled=0` |
| **RL-DR-Hist** | `127/169` (`75.15%`；`74 / 53`) | `113.50` (存活 `127`) | `10.36 s` / **`3.72 m`** | `12.08 s` / `2.68 m` | `100% / 0 / 0`（轉向飽和 `0.04%`） | `beta=20`, `e_r=22`, `vx=0`, `unsettled=0` |

- **歸納答案（Protocol v1.4）**：四階層 2D 有限時間恢復域清晰遞增：**LQR-5D (`27/169`) ＝ 無約束 Linear MPC (`27/169`) → 受限 Linear MPC (`59/169`, 全 `+32` 點源自約束) → RL-DR-Hist (`127/169`, 域內 `74`, 3 種子單盲 `75.7 ± 1.7%`) → NMPC (`146/169`, 域內 `87`)**。

---

### 4.5 實驗六｜路面摩擦係數變化與模型失配強健性（Protocol v1.4，並列 $V$ RMSE）
- **狀態**：`[x] 全四主力控制器＋2×2 RL 消融完畢` ｜ **成果等級**：`L3`
- **子測試 6A（固定倍率失配，基於 $\mu_{\mathrm{nom}}\approx 1.09$ ）**：主工況 $\mu / \mu_{\mathrm{nom}} \in \lbrace 0.70, 0.85, 1.00, 1.15\rbrace$ ＋ 診斷點 $\lbrace 0.95, 1.05\rbrace$ 。註：固定 $R^{\ast}=25\text{ m}$ 下物理可行車速必隨 $\sqrt{\mu_{\mathrm{scale}}}$ 縮放，故下表並列 $e_r$ 與 $V$ RMSE。
- **子測試 6B（全車低 μ 斑塊）** 與 **子測試 6C（3-DOF 分軸摩擦降損，不含垂向懸吊衝擊）**：30 欄時序 CSV 均已完整輸出 `mu_scale_f` 與 `mu_scale_r`。

| 控制器 | 6A: $\mu=0.70$ ($e_r$ / $V$ RMSE) | 6A: $\mu=0.85$ & $1.15$ ($e_r$ / $V$ RMSE) | 6A 恢復數 (`/6`) | 6B 低 μ 斑塊（ $T_{\mathrm{rec}}$ / Max $\lvert e_r\rvert$ ） | 6C-1 分軸延遲（ $T_{\mathrm{rec}}$ / Max $\lvert e_\beta\rvert$ ） | 6C-2 純後軸（ $T_{\mathrm{rec}}$ / Max $\lvert e_r\rvert$ ） |
|---|---|---|---:|---|---|---|
| **LQR-5D** | `3.340 m / 1.74 m/s` | `0.85`: `1.501 / 0.84`；`1.15`: `1.317 / 0.74` | `3/6` | `5.08 s / 3.39 m` | **`2.50 s / 1.29°`** | `3.02 s / 1.17 m` |
| **Linear MPC** | `3.563 m / 1.69 m/s` | `0.85`: `1.501 / 0.84`；`1.15`: `1.317 / 0.74` | `3/6` | **`5.06 s / 3.37 m`** | `2.68 s / 1.64°` | `3.00 s / 1.16 m` |
| **NMPC** | **提早退出**（`t=3.190 s`, `6.001 m`, `ss_window_complete=false`） | `0.85`: `1.798 / 0.76`；`1.15`: `1.273 / 0.74`（`0.95` `0.539 m` 未過） | `2/6` | `5.24 s / 3.56 m` | `3.28 s / 4.49°` | **`2.92 s`** / `1.19 m` |
| **RL-Hist（無 DR, $K=6$）** | `1.319 m / 2.52 m/s` | `0.85`: `0.806 / 1.12`；`1.15`: `1.101 / 0.96` | `3/6` | `8.36 s / 3.74 m` | `4.78 s / 5.12°` | `3.24 s / 1.33 m` |
| **RL-DR-Hist（DR + $K=6$）** | **`1.050 m`** / `2.47 m/s` | **`0.85`: `0.329 / 1.30`（收斂）；`1.15`: `0.074 / 1.16`（收斂）** | **`5/6`** | `11.02 s / 3.45 m` | `4.68 s / 2.34°` | `4.80 s` / **`1.12 m`** |

---

### 4.6 實驗七專屬｜完整 2×2 RL 消融、分精度對齊與純 JSON 乾淨重現（P5）
- **狀態**：`[x] 已通過（ADR-020 修復 PPO 逾時截斷覆寫缺陷並補齊 RL-Hist 重訓）` ｜ **成果等級**：`L3`
- **證據檔**：[training_summary.json](../results/exp07_rl/training_summary.json)、[rl_tier3_summary.json](../results/exp07_rl/rl_tier3_summary.json)、[simulink_rl_parity.json](../results/exp07_rl/simulink_rl_parity.json)、[test_ppo_truncation_bootstrap.py](../tests/test_ppo_truncation_bootstrap.py)（5/5 PASS）。

| 2×2 消融版本 | RTX 5090 耗時 / 種子 | 3 種子獨立驗證 (144 點) | 3 種子單盲 5A (末輪未選模) | 選中種子 MATLAB 5A (域內 / 面積) | Exp 4A Max $e_r$ / $e_\beta$ | Exp 5B / 6A / 6B / 6C | PyTorch↔MATLAB `f64` ($\delta$ rad / $F_x$ N) & `f32` | 17c / 186c CPU (ms) |
|---|---:|---:|---:|---:|---:|---|---:|---:|
| `RL-Base`（無 DR, $K=1$） | `240.5±0.5 s` | `49.5±35.0%` | `47.3±33.5%` (`47.3%`) | `118/169` (`31` / `106.0`) | `0.122 m / 0.16°` | `2/2` · `2/6` · Fail · `2/2` | `5.6e-17 / 1.8e-12`<br>`f32`: `7.5e-09 / 3.7e-05` | `0.0065 / 0.0061` |
| `RL-Hist`（無 DR, $K=6$） | `256.0±5.7 s` | **`79.6±2.3%`** | `75.3±1.7%` (**`76.1%`**) | `124/169` (`44` / `111.0`) | **`0.042 m`** / `0.05°` | `2/2` · `3/6` · Pass · `2/2` | `5.6e-17 / 9.1e-13`<br>`f32`: `5.1e-09 / 5.6e-05` | `0.0070 / 0.0070` |
| `RL-DR`（有 DR, $K=1$） | `262.2±2.0 s` | `0.5±0.7%` | `0.6±0.8%` (`2.2%`) | `3/169` (`0` / `2.5`) | `0.739 m / 0.40°` | `0/2` · `2/6` · Fail · `0/2` | `2.8e-17 / 9.1e-13`<br>`f32`: `4.6e-09 / 4.5e-05` | `0.0064 / 0.0063` |
| **`RL-DR-Hist`（有 DR, $K=6$）** | `261.3±10.3 s` | `79.2±1.0%` | **`75.7±1.7%`** (`75.7%`) | **`127/169` (`74` / `113.5`)** | `0.135 m` / **`0.04°`** | **`2/2` · `5/6`（代表種子；3 種子 `4,5,4`） · Pass · `2/2`** | `2.8e-17 / 9.1e-13`<br>`f32`: `5.4e-09 / 3.3e-05`<br>Simulink 重播 8D: **`1.44e-15`** | `0.0070 / 0.0071` |

---

### 4.7 求解器交叉驗證｜自寫 Base MATLAB vs 官方 MathWorks Toolbox 真實後端審計（P6.3）
- **狀態**：`[x] 已完成（ADR-020 修復 NMPC 內層後端覆寫與 skip_lmpc_roa 硬寫後重跑）` ｜ **成果等級**：`L3`
- **證據檔**：[run_exp09_toolbox_audit.m](../experiments/exp09_toolbox_audit/run_exp09_toolbox_audit.m)、[toolbox_audit_summary.json](../results/exp09_toolbox_audit/toolbox_audit_summary.json)。

| 比較項目 | Base MATLAB 自寫方案 | 官方 MathWorks Toolbox | 增益／輸入／代價最大差 | 實驗四軌跡／恢復對照 | 169 點恢復域對照 | 單步／求解計算時間比較（自寫 vs 官方） | 結論判讀 |
|---|---|---|---|---:|---:|---:|---|
| 平衡點求解（S3） | 阻尼牛頓法＋Symbolic | `fsolve` (Optimization) | $\lVert\Delta x^{\ast}\rVert_\infty = 1.06\times 10^{-12}$ | N/A | N/A | **`10.84` vs `20.76 ms`** | **完全一致（ $<10^{-11}$ ）**；自寫快 `1.9×` 且殘差小 3 個量級 |
| LQR 增益（S4） | Base MATLAB SDA DARE | `dlqr` (Control System) | $\mathrm{rel}\lvert\Delta K\rvert = 8.33\times 10^{-14}$ | `4.48e-13 m` | **27 vs 27（0 差）** | DARE: **`0.120` vs `2.287 ms`** | **機器精度等價**；自寫 DARE 快 **`19.1×`** |
| Linear MPC（S5） | ADMM+IPM QP (`solve_qp_base`) | `quadprog`（快取設定） | $\lvert\Delta\delta\rvert = 1.97\times 10^{-5\circ}$ | **`2.04e-5 m`** | **59 vs 59（0 差，`roa_recomputed: true`）** | **`0.0405` vs `5.668 ms`** | **169 點零差異**；自寫 QP 快 **`140×`** |
| **NMPC 內層 QP（真切換）** | RTI-SQP＋`solve_qp_base`（`base_matlab`） | RTI-SQP＋官方 `quadprog`（`mathworks_toolbox`） | 暫態 $\lvert\Delta\delta\rvert = 5.089^\circ$<br>$\lvert\Delta F_x\rvert = 678.7\text{ N}$ | **最大軌跡差 `8.19 mm`**<br>RMSE 差 `1.74 mm` | —（內層真切換驗證） | **`1.611` vs `7.171 ms`**（P95 `2.538` vs `8.874`） | **執行期斷言確認雙後端獨立運行**；自寫內層 QP 快 **`4.45×`**（`solve_qp_base.m` 已補齊 `quadprog` 達迭代上限約束檢查） |
| NMPC 整題對照（S6） | Symbolic 變分 RK4 + 自適應 RTI-SQP | `nlmpc` (`fmincon`, `MaxIter=40`, 含縮放與解析 Jacobian) | 9 點單步中位數代價差 `4.11%` | **4B `+3 m` 皆恢復**（`2.70` vs `8.02 s`；`0.023` vs `0.246 m`）<br>**4A 反例**：自寫恢復、`nlmpc` **越界失敗（`6.006 m`）** | 未跑 169 點（單步過慢） | 4B: **`1.83` vs `226.15 ms`**<br>4A: **`1.54` vs `987.68 ms`**<br>合併快 **`158.8×`** | 內建 Jacobi 縮放與 LM 阻尼較 `fmincon` (`MaxIter=40`) 更穩定且快兩個量級 |

---

### 4.8 補強 A（實驗八）｜同向心加速度跨半徑泛化測試（R* = 20 m 與 30 m，Protocol v1.4）
- **狀態**：`[x] 已完成（四控制器 80 回合重測完畢）` ｜ **成果等級**：`L3`
- **測試設計**：固定名義向心加速度 $a_c = 9.00\text{ m/s}^2$（`(20 m, 13.42 m/s)` 與 `(30 m, 16.43 m/s)`），模型組更新平衡點與矩陣；`RL-DR-Hist` 凍結 $R^{\ast}=25\text{ m}$ 權重並由外部給定新半徑之預先求解平衡參考 $(x_5^{\ast}, u^{\ast})$ 。證據檔：[exp08_radius_generalization_summary.json](../results/exp08_generalization/exp08_radius_generalization_summary.json)、[table4_radius_generalization.tex](../results/ieee_tables/table4_radius_generalization.tex)。

| 半徑／車速 | 控制器 | 嚴格整定（存活） | 4A 最大 $e_r$ (m) | 4B `+3 / -3 m` $T_{\mathrm{rec}}$ (s) | 5B B1 / B2 $T_{\mathrm{rec}}$ & Max $\lvert e_r\rvert$ | 6B 低 μ 斑塊 | 6C-2 純後軸降 μ |
|---|---|---:|---:|---:|---|---|---|
| **$R^{\ast}=20\text{ m}$**<br>($V^{\ast}=13.42\text{ m/s}$) | **LQR-5D** | `8/10` (`10/10`) | `0.0031` | `2.72 / 2.36` | **Fail / Fail** (`4.70 / 4.20 m`) | `4.88 s` (`3.09 m`) | `2.82 s` (`1.12 m`) |
| | **Linear MPC** | **`10/10`** (`10/10`) | `0.0031` | `2.72 / 2.38` | `4.84 / 5.10 s` (`3.92 / 1.75 m`) | `4.86 s` (`3.08 m`) | `2.78 s` (`1.10 m`) |
| | **NMPC** | **`10/10`** (`10/10`) | `0.0032` | **`2.48`** / `2.42` | **`3.98 / 1.82 s`** (`3.36 / 0.79 m`) | **`4.70 s`** (`3.24 m`) | **`2.70 s`** (`1.13 m`) |
| | **`RL-DR-Hist`（凍結權重）** | **`10/10`** (`10/10`) | `0.0951` | `5.56 / 2.52` | `6.86 / 8.84 s` (**`3.01`** / `2.92 m`) | `7.68 s` (`3.18 m`) | `4.12 s` (**`1.07 m`**) |
| **$R^{\ast}=30\text{ m}$**<br>($V^{\ast}=16.43\text{ m/s}$) | **LQR-5D** | `8/10` (`8/10`) | `0.0062` | `2.70 / 2.40` | **Fail / Fail** (`6.00 / 6.00 m` 越界) | `5.24 s` (`3.65 m`) | `3.22 s` (`1.23 m`) |
| | **Linear MPC** | **`10/10`** (`10/10`) | `0.0062` | `2.70 / 2.36` | `5.48 / 5.82 s` (`5.68 / 2.28 m`) | **`5.20 s`** (`3.62 m`) | `3.18 s` (`1.21 m`) |
| | **NMPC** | **`10/10`** (`10/10`) | `0.0061` | `3.14 / 2.36` | **`4.84 / 1.66 s`** (`4.66` / **`1.04 m`**) | `5.40 s` (`3.85 m`) | **`3.10 s`** (`1.25 m`) |
| | **`RL-DR-Hist`（凍結權重）** | `8/10` (**`10/10` 存活**) | `0.1821` | `9.94 / 7.12` | 未整定 / `13.34 s` (**`4.38`** / `2.44 m`) | 未整定 (`3.71 m`) | `10.26 s` (**`1.19 m`**) |

- **歸納答案**：`Linear MPC` 與 `NMPC` 均達成 `20/20` 嚴格整定；凍結權重 `RL-DR-Hist` 於給定平衡參考下達成 **`20/20` 全部存活、`18/20` 嚴格終點整定**（`R=20 m` `10/10`、`R=30 m` `8/10`，在 `R=30 m` B1 與 6B 之峰值外偏 `4.38 / 3.71 m` 均小於 NMPC 之 `4.66 / 3.85 m`，惟 20 s 內尚未完成 1.5 s 嚴格終點入帶）；`LQR-5D` 則在 `R=30 m` 雙雙越界出局（`16/20`）。

---

### 4.9 關鍵機制診斷與論文撰寫重點筆記（Protocol v1.4 更新）

1. **完整控制平順度（含 $u_0 \to u_1$ ）**：補算首步控制變化後，`RL-DR-Hist` 在 Exp 4B（`+3 m`：`1.73°/s`、`1.30 kN/s`）與 Exp 5B-B1（`12.32°/s`、`2.72 kN/s`）雙雙拿下轉向與推力全場最平順排名（Linear MPC 於 4B 為 `1.88°/s`；NMPC 為 `31.10°/s` / `31.19°/s`）。
2. **`Exp 6A (μ = 0.70 / 0.85 / 1.15)` 物理機理**：固定半徑下物理可行車速必隨 $V^{\ast}\sqrt{\mu_{\mathrm{scale}}}$ 縮放；`RL-DR-Hist` 於 `0.70 / 0.85 / 1.00 / 1.15` 自然收斂至 `12.61 / 13.71 / 14.97 / 16.16 m/s`（精準吻合 $15\sqrt{\mu}$ ），在 `0.85` 與 `1.15` 達成唯一雙向路徑–姿態收斂，於 `0.70` 全程收油（`0 kN`, `V=11.37 m/s`）險守 `5.969 m` 外牆；反觀 NMPC 因乾地模型過早補油（`1.70 kN`, `V=12.12 m/s`）於 `t=3.190 s`（500 Hz 子步）觸發 `+6.001 m` 越界退出。
3. **英文 IEEE 論文同步狀態（待辦提醒）**：所有自動生成 LaTeX 表格（`results/ieee_tables/table{2,3,4}_*.tex`）與向量圖（`results/ieee_figures/fig{4,5,6}_*.{pdf,png}`）已更新至 Protocol v1.4 / ADR-020；惟本機 `paper/main.tex` 與 `paper/main.pdf`（含 `obsidian_workspace/paper/main.pdf`）依使用者指示先跳過本輪重編，仍保留 ADR-019 舊版，待下輪同步正文並重編 PDF。

---

## 五、IEEE 雙欄論文圖表總控表（Figure & Table Registry）

> 每一項實驗結果都預先對齊論文版位，避免做出「用不到」或「欄寬塞不下」的圖表。

| IEEE 編號 | 版面規格 | 內容說明 | 數據來源階段 | 核心論證任務（對應老師建議） |
|---|---|---|---|---|
| **Table I** | 單欄（`table`） | 基準 D-segment 中型後驅房車與 235/45R18 輪胎完整參數、單位與出處 | `P0` (`vehicle_params.json`) | 直接回應「補齊參數來源」 |
| **Fig. 1** | 單欄（`3.5 in`） | (a) MF52 官方 vs Option B 簡化 Pacejka 純側偏曲線；(b) 後軸含底限摩擦圓 Combined-Slip 曲線 | `P0`（**已產出** [fig1_tire.png](figures/fig1_tire.png) / [PDF](../web/assets/fig1_tire.pdf)） | 驗證輪胎非線性飽和與縱橫向耦合 |
| **Fig. 2** | 雙欄（`7.16 in`） | (a) Skidpad 5 維極座標誤差幾何示意圖；(b–c) $(V, R, \mu)$ 平衡點存在曲線與 3D 特徵值分布 | `P2`（**已產出** [fig2_equilibrium.png](figures/fig2_equilibrium.png) / [PDF](../web/assets/fig2_equilibrium.pdf)） | 解釋平衡點鞍點特性與圓軌誤差幾何定義 |
| **Fig. 3** | 單欄（`3.5 in`） | $e_{r,0} = \pm 3\text{ m}$ 偏離回歸軌跡對比：**LQR-3D（圓心漂移）vs LQR-5D & Linear MPC（精準回歸定圓）** | `P3`（**已產出** [fig3_circle_correction.png](figures/fig3_circle_correction.png) / [PDF](../web/assets/fig3_circle_correction.pdf)） | 直接回應「偏離圓形路線如何修正」與「基本控制器比較」 |
| **Fig. 4** | 雙欄（`7.16 in`） | 全四控制器 Exp 4B（ $e_{r,0}=+3\text{ m}$ ）與 Exp 5B（B1 加劇自旋）時域波形對比（ $\beta, r, e_r, \delta, F_{x,r}$ ） | `P3–P5`（**已產出並視覺驗證** [fig4_all_waveforms.png](figures/fig4_all_waveforms.png) / [PDF](../web/assets/fig4_all_waveforms.pdf)） | 視覺化四控制器之穩態精度、反打／控力協同與控制平滑度 |
| **Fig. 5** | 雙欄（`7.16 in`） | **四控制器 2D `(Δβ₀, Δr₀)` 有限時間恢復域熱圖（含 $\lvert\alpha_r\rvert>18.56^\circ$ 白點外插標記）＋邊界疊圖＋169 點失效分類條圖** | `P3–P5`（**已產出並視覺驗證** [fig5_all_roa.png](figures/fig5_all_roa.png) / [PDF](../web/assets/fig5_all_roa.pdf)） | 展現四階層擴張的 2D 有限時間恢復域（27 → 59 → 127 → 146 / 169，含域內點數） |
| **Fig. 6** | 雙欄（`7.16 in`） | 四控制器摩擦強健性對比：(a) Exp 6A 固定 $\mu_{\mathrm{scale}}$ 掃描（標註 NMPC `0.70` 於 `3.19 s` 退出與 RL `0.85` `0.329 m` / `V RMSE 1.30 m/s` 及 `1.15` `0.074 m` 恢復）；(b) Exp 6B 中途斑塊；(c) Exp 6C-2 純後軸 `-50%` 降 $\mu$ | `P3–P5`（**已產出並視覺驗證** [fig6_robustness.png](figures/fig6_robustness.png) / [PDF](../web/assets/fig6_robustness.pdf)） | 呈現固定參數模型與歷史感知 DR-RL 之強健性權衡 |
| **Table II** | 雙欄（`table*`） | **四控制器九大類控制性能量化指標總對照表**（Protocol v1.4：域內/外插、 $V$ RMSE、含 $u_0$ 平順度、求解遙測、17 案 vs. 186 案計時） | `P3–P5`（**自動生成** [table2_controller_comparison.tex](../results/ieee_tables/table2_controller_comparison.tex)） | 零手抄直出 JSON 總表，完整回應原計畫全部評估指標 |
| **Table III** | 單欄（`table`） | RL 訓練成本、完整 2×2 消融（`RL-Base / RL-Hist / RL-DR / RL-DR-Hist`）、3 種子統計與分精度對齊誤差 | `P5`（**自動生成** [table3_rl_ablation.tex](../results/ieee_tables/table3_rl_ablation.tex)） | 補齊第 9 項指標「RL 訓練成本」與 2×2 消融因果嚴謹性 |
| **Table IV** | 雙欄（`table*`） | **跨半徑泛化測試總表**（ $R^{\ast}=20\text{ m}, 30\text{ m}$ ，`RL-DR-Hist` 凍結權重給定平衡參考達 `18/20` 嚴格整定、`20/20` 存活） | `Exp 8`（**自動生成** [table4_radius_generalization.tex](../results/ieee_tables/table4_radius_generalization.tex)） | 實測 5D 極座標於匹配 $a_c$ 跨半徑之表現與邊界 |

---

## 六、審稿防禦檢查清單（撰寫報告前必核）

- [x] **公平性核對（全四控制器已達成）**：LQR-3D、LQR-5D、Linear MPC（含無約束消融）、NMPC 及 2×2 四組 RL 消融全部使用相同 50 Hz 控制週期、相同 $(\delta, \dot\delta, F_{x,r}, \dot F_{x,r})$ 限制、相同 500 Hz RK4 子步監控 Plant（`eval/run_closed_loop_sim.m`），且模型式三者嚴格共享同一份 `config/tier1_weights.json` 權重 $(Q_5, R, P_5, N_p=25)$ 。
- [x] **物理自洽核對（P0 已達成）**： $D_i(\mu_{\mathrm{nom}})$ 與摩擦圓 $\mu_{\mathrm{nom}} F_{z,i}$ 誤差為 `0.0 N`，前後單輪分別依精確靜載荷（4,367.2 N / 4,216.6 N）獨立擬合，零載荷外推。
- [x] **計算時間與跨平台對齊核對（ADR-020 已更新）**：所有桌面單步計算時間均於同一 CPU（AMD Ryzen 9 9950X, MATLAB R2026a）實測並分列 17 案同組與 186 案全套；RL 匯出策略通過 3 種子統計、PyTorch↔MATLAB 分精度分通道驗證（`f64`: `2.8e-17 rad / 9.1e-13 N`；`f32`: `5.4e-09 rad / 3.3e-05 N`）與 Simulink 重播相同控制命令之 8D 軌跡比對（`1.44e-15`）。
- [x] **宣稱界線核對**：全文已明示所有結果皆來自 3-DOF 單軌定圓模擬、部分大擾動恢復軌跡使用超出官方輪胎純側偏參考角域（ $|\alpha|>18.56^\circ$ ）之解析延伸模型，且不混用 WheeledLab MuSHR 數據。

---

## 七、Batch 1 → Batch 2 交接總結（Gate P3 停靠點）

### 7.1 Batch 1 已凍結並驗證之交付物
1. **固定數值與通訊格式**：`config/vehicle_params.json` (`v1.0`)、`config/test_protocol.json` (`v1.3`, ADR-009 / ADR-012 / ADR-013, `V* = 15.0 m/s`＋Exp 6C)、`config/eval_schema.json` (`v1.0`)、`config/equilibrium_spec.json` (`v1.0`)、`config/tier1_weights.json` (`v1.0`, ADR-010)。
2. **雙平台高精等價 Plant 與評測台**：MATLAB `models/`（11/11 測試通過，含前後分軸 $[\mu_f, \mu_r]$ 支援）、Simulink `simulink/drift_eval_harness.slx`（開迴路 8D 誤差 `2.487e-13`、閉迴路 `3.553e-15`、LQR-5D 閉迴路 `7.105e-15`、`test_eval_harness.m` 9/9 通過）、PyTorch GPU `python/drift_env_torch.py`（RTX 5090 `float64` 誤差 `2.309e-13`，4,096 環境達 **332,437 ctrl env-steps/s**，同步支援分軸 $[\mu_f, \mu_r]$ ）。
3. **Tier 1 控制器、測試與向量圖**：`controllers/{solve_dare_base,lqr_controller,prep_qp_base,solve_qp_base,linear_mpc}.m` 與全部 6 個 MATLAB 測試套件 **51/51 通過**；Exp 4A–6C 全數完成；IEEE `Fig. 1–5` 向量 PDF 與高解析度 PNG 已全數修正並視覺驗證通過，存放於 `results/ieee_figures/`。

### 7.2 Batch 2 下一步執行指令（已完成，見第八節）
1. **P4（Tier 2 NMPC）**：已完成 Symbolic 變分 RK4 + 自適應 RTI/SQP NMPC 與全套 Exp 4A–6C（`Gate P4` 通過）。
2. **P5（Tier 3 RL 實驗七）**：已完成 RTX 5090 三組消融 3 種子訓練、無依賴 Level-5 `.mat` 匯出、Simulink 對齊與全套 Exp 4A–6C（`Gate P5` 通過）。
3. **§4.7（官方 Toolbox 交叉比較）**：留待後續補裝 MathWorks Control / Optimization / MPC Toolbox 後執行。

---

## 八、Batch 2 → Batch 3 交接總結（Gate P5 停靠點）

### 8.1 Batch 2 獨立驗收結果（Gate P4 + Gate P5 全部通過）
1. **單元測試 100% 通過**：單一全新 MATLAB R2026a 批次工作階段執行全部 8 套單元測試（`test_tire_model` 14 + `test_vehicle_model` 11 + `test_equilibrium` 6 + `test_eval_harness` 9 + `test_lqr` 5 + `test_linear_mpc` 6 + `test_nmpc` 6 + `test_rl_policy` 5），總計 **62 / 62 PASS，0 Failed，0 Incomplete**。
2. **完整性與合規稽核**：
   - 既有 S1 檔案（`config/tire_parameters.m`、`models/{pacejka_lateral,combined_slip,linear_tire}.m`、`tests/test_tire_model.m`）與 5 份凍結 JSON（`config/{vehicle_params,test_protocol,equilibrium_spec,tier1_weights,eval_schema}.json`）**零修改**。
   - 無任何 `__pycache__`、`.pyc` 或暫存垃圾檔；無任何未授權 Toolbox 呼叫（僅 `solve_qp_base.m` 與 `nmpc_controller.m` 保留 `'mathworks_toolbox'` 介面並拋出 `'drift:ToolboxUnavailable'`）；所有新增與編輯檔案禁止用語檢查為 **0 筆命中**。
3. **Tier 2 NMPC（P4）交付物**：
   - `controllers/generate_nmpc_dynamics.m`、`controllers/generated/nmpc_{ct_dyn_gen,ct_dyn_jac_gen,disc_step,disc_step_jac}.m`、`controllers/nmpc_controller.m`、`experiments/exp06_nmpc/run_exp06_nmpc.m`、`tests/test_nmpc.m`、`results/exp06_nmpc/nmpc_tier2_summary.json`。
   - 關鍵指標：RoA **146/169 (86.39%)**、163,282 步 0 無解 / 0 備援、CPU Mean `1.911 ms` / P95 `4.406 ms` / Max `51.76 ms`（超時比例 `0.0006%`）；Exp 6A `μ=0.70` 提早退出（`t=3.20 s`）已如實呈現。
4. **Tier 3 RL（P5）交付物**：
   - `python/train_rl_ppo.py`、`python/export_rl_policy.py`、`controllers/rl_policy_controller.m`、`experiments/exp07_rl/run_exp07_rl.m`、`tests/test_rl_policy.m`、`results/exp07_rl/{training_summary,rl_tier3_summary,simulink_rl_parity}.json`、`results/exp07_rl/policies/*.{mat,json}`。
   - 關鍵指標（歷史 Batch 2 初版快照，已於 2026-12-02 依 ADR-020 升級為 Protocol v1.4 與 2×2 完整消融並更新於上方 §4.6）：最新單盲 `RL-DR-Hist` 3 種子 5A 為 `75.7% ± 1.7%`（末輪同 `75.7% ± 1.7%`；選中種子 **127/169, 域內 74**），驗證選中代表種子 Exp 6A `5/6` 恢復（3 種子 `4,5,4`；`μ=0.85` `0.329 m`、`μ=1.15` `0.074 m`）、`μ=0.70` 存活（`1.050 m`），`f64` 差 `2.8e-17 rad / 9.1e-13 N`、Simulink 重播相同命令 8D 軌跡差 `1.44e-15`、桌面 CPU 推論 17 案 Mean `0.0070 ms` / P95 `0.0080 ms`。
5. **IEEE 向量圖與自動生成 LaTeX 表格**：
   - `plotting/{plot_fig4_all_waveforms,plot_fig5_all_roa,plot_fig6_robustness,generate_ieee_tables}.m`
   - `results/ieee_figures/{fig4_all_waveforms,fig5_all_roa,fig6_robustness}.{pdf,png}`（已全數高解析度視覺檢查無重疊／無裁切；既有 `fig1–fig3`、`fig4_tier1_waveforms`、`fig5_tier1_roa` 完好保留）
   - `results/ieee_tables/{table2_controller_comparison,table3_rl_ablation}.tex`（100% 由凍結 JSON 自動生成，零手抄）

### 8.2 Batch 3 下一步動作（待人工審閱後啟動）
1. **P6（IEEE 雙欄論文撰寫）**：直接引用已就緒的 `Fig. 1–6`（向量 PDF）與 `Table I–III`（`vehicle_params.json` + 自動生成 `.tex`）撰寫 `IEEEtran` 6–8 頁雙欄論文，並落實 §6 審稿防禦清單（含 3-DOF 單車邊界與 WheeledLab 數據隔離說明）。
2. **§4.7（官方 MathWorks Toolbox 交叉審計，選用）**：待本機安裝 Control / Optimization / MPC Toolbox 後，透過已預留之 `opts.solver_backend = 'mathworks_toolbox'` 介面同場比較 `fsolve` / `dlqr` / `quadprog` / `nlmpc`。
3. **Git 提交管理**：Batch 2 依規範停於未提交狀態（未執行 `git commit` / `git push`），請人工審閱 diff、PNG 圖表與活文件後再決定提交。
