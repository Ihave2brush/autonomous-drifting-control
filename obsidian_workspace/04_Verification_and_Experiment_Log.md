# 計畫檢查與實驗結果紀錄（含成果認定標準與 IEEE 圖表總帳）

> **文件編號**：DOC-03（Verification Checklist & Experiment Log）  
> **版本／更新日期**：v1.8（2026-12-02，ADR-019 完成 RL 161 點獨立驗證集重訓、邊界加權梯形 RoA 面積修正、§4.7 `nlmpc` 反例補充與 63/63 單元測試全通過）  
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
| **P3（Tier 1）** | **LQR (3D/5D) vs Linear MPC** 完成實驗四～六（含 6C） | **已通過（Gate P3 簽核結案）** | `L3` | 全套 6 個 MATLAB 測試套件 **51/51 通過**；`V*=15.0 m/s` 下 RoA 由 `27/169 (15.98%)` 擴張至 `59/169 (34.91%)`（2.19×）；Exp 6C 實測完成；`Fig. 1–5` 視覺驗證通過 |
| **P4（Tier 2）** | **NMPC** 完成實驗四～六與模型式三方對比 | **已通過（Gate P4 簽核結案）** | `L3` | `test_nmpc.m` 6/6 通過；RoA 達 **146/169 (86.39%)**（5.41× LQR）；163,282 步 0 無解／0 備援；Mean `1.911 ms` / P95 `4.406 ms` |
| **P5（Tier 3）** | **RL（實驗七）** RTX 5090 訓練＋獨立驗證選模＋消融＋匯入 Simulink 決戰 | **已通過（Gate P5 簽核結案）** | `L3` | `test_rl_policy.m` 5/5（全套 8 套件 **63/63 通過**）；嚴格 161 點獨立驗證選模後 `RL-DR-Hist` 3 種子單盲 RoA `75.5% ± 1.2%`（驗證選中 **130/169, 76.92%**），Exp 6A `μ=0.85` 主表唯一恢復（`e_r=0.058 m`），Simulink 閉迴路 8D 誤差 `6.66e-16`，推論 `0.0072 ms` |
| **P6 & §4.7** | IEEE 雙欄論文完稿＋官方 MathWorks Toolbox 交叉審計 | **已完成（全數結案）** | `L3` | 10 頁英文 `IEEEtran` 雙欄 PDF（`paper/main.pdf`，0 Warning / 0 Overfull）＋ §4.7 `fsolve`/`dlqr`/`quadprog`/`nlmpc` 交叉審計全數通過 |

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

| 控制器 | 穩態 RMSE $e_\beta$ (deg) | 穩態 RMSE $e_r$ (m) | 穩態 RMSE $e_{\dot\psi}$ (rad/s) | $e_{r,0}=+3\text{ m}$ 整定時間 $T_{\mathrm{rec}}$ (s) | $e_{r,0}=-3\text{ m}$ 整定時間 $T_{\mathrm{rec}}$ (s) | 控制變化量 RMS $(\dot\delta, \dot F_{x,r})$ (4B +3/-3 m) | 單步計算時間 Mean / P95 (ms) |
|---|---:|---:|---:|---:|---:|---:|---:|
| **LQR-3D（對照組）** | `0.0000` | `0.287–0.452` (4A)；**`2.083 / 2.086` (4B 漂移)** | `0.0000` | N/A（不收斂回圓） | N/A（不收斂回圓） | `0.00°/s, 0.0 N/s` | `0.0018 / 0.0020` |
| **LQR-5D** | `0.0009–0.0012` (4A)；`0.0060 / 0.0103` (4B) | `0.0037–0.0047` (4A)；`0.0283 / 0.0279` (4B) | `0.0001–0.0002` (4A)；`0.0010 / 0.0016` (4B) | `2.74` | `3.46` | `3.93 / 4.82 °/s`, `2,148.9 / 2,969.8 N/s` | **`0.0015 / 0.0020`** |
| **Linear MPC (5D)** | `0.0009–0.0012` (4A)；`0.0060 / 0.0076` (4B) | `0.0037–0.0047` (4A)；`0.0282 / 0.0248` (4B) | `0.0001–0.0002` (4A)；`0.0010 / 0.0011` (4B) | `2.74` | **`2.38`** | **`0.71 / 2.07 °/s`**, `2,053.1 / 2,792.4 N/s` | `0.3215 / 0.6780` (全集) |
| **NMPC (5D)** | `0.0008–0.0012` (4A)；**`0.0045 / 0.0064`** (4B) | **`0.0027–0.0048`** (4A)；**`0.0226 / 0.0200`** (4B) | `0.0001–0.0002` (4A)；**`0.0007 / 0.0010`** (4B) | **`2.70`** | `2.40` | `31.01 / 16.30 °/s`, `3,385.8 / 2,795.6 N/s` | `1.9108 / 4.4059` (全集) |
| **RL-DR-Hist (5D)** | `0.1085–0.1283` (4A)；`0.1693 / 0.1088` (4B) | `0.2007–0.2183` (4A)；`0.2157 / 0.1983` (4B) | `0.0027–0.0029` (4A)；`0.0036 / 0.0026` (4B) | `5.18` | `2.56` | `1.07 / 2.46 °/s`, **`1,770.8 / 1,509.6 N/s`** | **`0.0072 / 0.0080`** (全集) |

- **歸納答案（全四控制器）**：(1) Exp 4B 實證 LQR-3D 發生永久圓心漂移（`final e_r = +2.58 / -2.47 m`），而全部四組 5D 控制器均穩定回歸 $R^{\ast}=25\text{ m}$ ；(2) 模型式三控制器（LQR-5D / Linear MPC / NMPC）在名義工況下穩態精度達 `0.003–0.028 m`，其中 NMPC 在 Exp 4B 達成最低穩態誤差（`0.0226 / 0.0200 m`）與最快 `+3 m` 整定（`2.70 s`）；(3) `RL-DR-Hist` 存在預期中的微幅穩態殘差（`e_r ≈ 0.20–0.22 m`、`e_β ≈ 0.11°–0.17°`，完全落於協議容許帶內），但展現極佳平順度（4B 油門變化率 RMS 最低 `1,510–1,771 N/s`、零轉向飽和與零速率飽和）且單步推論僅 `0.0072 ms`（比 NMPC 快 **264×**）。

---

### 4.4 實驗五｜擾動恢復能力與 2D 穩定控制範圍 RoA（全四控制器已填）
- **狀態**：`[x] Tier 1 (LQR & Linear MPC)` ｜ `[x] Tier 2 (NMPC)` ｜ `[x] Tier 3 (RL-DR-Hist)` ｜ **成果等級**：`L3`
- **子測試 5A**：13×13 初始擾動網格（ $\Delta\beta_0 \in [-30^\circ, +30^\circ]$ × $\Delta r_0 \in [-1.2, +1.2]\text{ rad/s}$ ，169 點）。
- **子測試 5B**： $t = 5.0\text{ s}$ 中段脈衝（Case B1 加劇自旋 $-12^\circ, +0.5\text{ rad/s}$ ；Case B2 打散側滑 $+12^\circ, -0.4\text{ rad/s}$ ）。

| 控制器 | 5A 成功恢復率 (點數 / 169) | 5A 二維梯形恢復面積 ($/144\thinspace \text{deg}\cdot\text{rad/s}$) | 5B-B1（加劇自旋） $T_{\mathrm{rec}}$ / Max $\lvert e_\beta\rvert$ | 5B-B2（打散側滑） $T_{\mathrm{rec}}$ / Max $\lvert e_\beta\rvert$ | 飽和／無解次數 | 主要失效模式 |
|---|---:|---:|---:|---:|---:|---|
| **LQR-5D** | `27 / 169` (`15.98%`) | `22.75` (存活 `130/169`) | `5.96 s` / `24.14°` (max $\lvert e_r\rvert$ `= 5.56 m`) | `8.30 s` / `14.82°` (max $\lvert e_r\rvert$ `= 5.98 m`) | `0` 無解 | `beta_exceeded=25`, `e_r_exceeded=14`, `not_settled=103` |
| **Linear MPC** | `59 / 169` (`34.91%`) | `50.25` (存活 `135/169`) | `5.20 s` / `24.14°` (max $\lvert e_r\rvert$ `= 4.84 m`) | `5.42 s` / **`13.36°`** (max $\lvert e_r\rvert$ `= 2.02 m`) | `0` 無解 / `0` 備援 | `beta_exceeded=24`, `e_r_exceeded=10`, `not_settled=76` |
| **NMPC** | **`146 / 169` (`86.39%`)** | **`126.50`** (存活 `146/169`) | **`4.58 s`** / **`23.92°`** (max $\lvert e_r\rvert$ `= 4.03 m`) | **`1.74 s`** / `13.45°` (**max $\lvert e_r\rvert$ `= 0.99 m`**) | **`0` 無解 / `0` 備援** (`163,282` 步) | `beta_exceeded=17`, `e_r_exceeded=1`, `vx_too_low=5`, `not_settled=0` |
| **RL-DR-Hist** | **`130 / 169` (`76.92%`)** | **`115.00`** (存活 `130/169`) | `6.56 s` / `26.28°` (**max $\lvert e_r\rvert$ `= 3.30 m`**) | `8.48 s` / `13.46°` (max $\lvert e_r\rvert$ `= 3.41 m`) | `0` 無解 / **`0.00%` 轉向飽和** | `beta_exceeded=23`, `e_r_exceeded=15`, `vx_too_low=1`, `not_settled=0` |

- **歸納答案（全四控制器）**：呈現清晰的四階層 RoA 遞增曲線：**LQR-5D (`27/169, 15.98%`, 梯形面積 `22.75/144`) → Linear MPC (`59/169, 34.91%`, `50.25/144`, 2.19×) → RL-DR-Hist (`130/169, 76.92%`, `115.00/144`, 4.81×；3 種子單盲平均 `75.54% ± 1.22%`, 末輪未選模 `75.15% ± 1.74%`) → NMPC (`146/169, 86.39%`, `126.50/144`, 5.41×)**。NMPC 與 RL-DR-Hist 均徹底消除了線性控制器大量「存活但無法整定（`not_settled` 103 / 76 點）」的瓶頸（雙雙降至 `0` 點）；在 Exp 5B 中，NMPC 於 B2 達成極速 `1.74 s` 救回與 `0.99 m` 超緊縮過衝，而 `RL-DR-Hist` 於 B1 加劇自旋衝擊中達成全場最低徑向偏移（`3.30 m` vs NMPC `4.03 m` / LQR `5.56 m`）且零轉向飽和。

---

### 4.5 實驗六｜路面摩擦係數變化與模型失配強健性（全四控制器已填）
- **狀態**：`[x] Tier 1 (LQR & Linear MPC)` ｜ `[x] Tier 2 (NMPC)` ｜ `[x] Tier 3 (RL 消融全套)` ｜ **成果等級**：`L3`
- **子測試 6A（固定失配）**：主工況 $\mu / \mu_{\mathrm{nom}} \in \lbrace 0.70, 0.85, 1.00, 1.15\rbrace$ ＋ 診斷點 $\lbrace 0.95, 1.05\rbrace$（控制器皆只知 $\mu_{\mathrm{nom}}$ ）。
- **子測試 6B（全車中途低 μ 斑塊）**： $t \in [6.0, 7.5]\text{ s}$ 期間全車 $\mu$ 降至 $0.70\thinspace \mu_{\mathrm{nom}}$ 後恢復。
- **子測試 6C（前後分軸局部坑洞／伸縮縫降 μ，ADR-013）**：
  - `6C-1 (staggered_pothole)`：前軸 $t \in [6.00, 6.20]\text{ s}$ 驟降 `-50%`（`0.50`），經軸距延遲 $\Delta t = L/V^{\ast} = 0.19\text{ s}$ 後，後軸 $t \in [6.19, 6.39]\text{ s}$ 驟降 `-50%`。
  - `6C-2 (rear_axle_drop)`：前軸維持 `1.00`，純後軸 $t \in [6.00, 6.30]\text{ s}$ 驟降 `-50%`（模擬後驅軸局部踩坑／油漬失抓）。

| 控制器 | 6A: $\mu=0.70\mu_{\mathrm{nom}}$ | 6A: $\mu=0.85$ / $1.15\thinspace \mu_{\mathrm{nom}}$ | 6B 全車低 μ 斑塊（成功 / $T_{\mathrm{rec}}$ / Max $\lvert e_r\rvert$ / Max $\lvert e_\beta\rvert$ ） | 6C-1 分時坑洞（ $T_{\mathrm{rec}}$ / Max $\lvert e_r\rvert$ / Max $\lvert e_\beta\rvert$ ） | 6C-2 純後軸降 μ（ $T_{\mathrm{rec}}$ / Max $\lvert e_r\rvert$ / Max $\lvert e_\beta\rvert$ ） |
|---|---|---|---|---|---|
| **LQR-5D** | 存活未整定 / `e_b=4.20°, e_r=3.340 m` | 存活未整定 / `e_r=1.501 / 1.317 m` | **成功** / `5.08 s` / `3.385 m` / `6.23°` | **成功** / **`2.50 s`** / **`0.739 m`** / **`1.29°`** | **成功** / `3.02 s` / `1.174 m` / `4.79°` |
| **Linear MPC** | 存活未整定 / `e_b=4.30°, e_r=3.563 m` | 存活未整定 / `e_r=1.501 / 1.317 m` | **成功** / **`5.06 s`** / **`3.370 m`** / **`4.46°`** | **成功** / `2.68 s` / `0.819 m` / `1.64°` | **成功** / `3.00 s` / `1.159 m` / `4.73°` |
| **NMPC** | **提早退出**（`e_r_exceeded`, `t=3.20 s`, max $\lvert e_r\rvert$ `= 6.011 m`） | 存活未整定 / `e_r=1.798 / 1.273 m` | **成功** / `5.24 s` / `3.559 m` / `4.52°` | **成功** / `3.28 s` / `1.368 m` / `4.49°` | **成功** / **`2.92 s`** / `1.194 m` / **`4.66°`** |
| **RL-Base（固定 μ）** | 存活未整定 / `e_b=8.35°, e_r=1.133 m` | 存活未整定 / `e_r=0.489 / 1.293 m` | **成功** / `7.72 s` / `3.290 m` / `10.67°` | **成功** / `6.82 s` / `1.584 m` / `5.17°` | **成功** / `6.10 s` / **`0.935 m`** / `6.18°` |
| **RL-DR-Hist（隨機 μ＋歷史）** | **存活最低偏圓** / **`e_b=2.77°, e_r=1.020 m`** | **0.85 主力四組唯一恢復 (`0.058 m`)** / `1.15` **`0.960 m`** | **成功** / `7.04 s` / `3.398 m` / `7.50°` | **成功** / `5.20 s` / `0.990 m` / `2.72°` | **成功** / `5.04 s` / **`1.025 m`** / `5.35°` |

- **歸納答案（全四控制器，最具論文價值的核心權衡）**：
  1. **未知固定低摩擦失配（Exp 6A）是模型式 NMPC 與歷史感知 DR-RL 的決戰分水嶺**：NMPC 雖於名義 RoA 居冠（86.4%），但因內部採用固定名義 $\mu=1.0$ 非線性預測，在 $\mu=0.70$ 時過度自信高估可用抓地力而於 `t=3.20 s` 觸發 `|e_r| > 6.0 m` 越界退出；反之 **`RL-DR-Hist` 憑藉 6 步歷史窗隱式辨識路面摩擦**，在 `μ=0.70` 穩定存活且將 `e_r` RMSE 壓至 `1.020 m`（較 LQR/LMPC 降 **3.3×–3.5×**），更在 `μ=0.85` 成為**四組主力控制器中唯一達成協議恢復**之控制器（`e_r = 0.0575 m`，較模型式三者 `1.501–1.798 m` 降 **26×–31×**），且在 `μ=1.15` 亦取得最低 `e_r`（`0.960 m`）。
  2. **中途突發低 μ 斑塊與分軸坑洞（Exp 6B & 6C）**：四組主力控制器 100% 救回；6C-2 純後軸 `-50%` 單軸失抓下，`RL-DR-Hist` 展現最小徑向偏圓（`1.025 m`），NMPC 則展現最快恢復時間（`2.92 s`）。

---

### 4.6 實驗七專屬｜RL 訓練成本、消融比較與數值對齊檢核（P5）
- **狀態**：`[x] 已通過（Gate P5 簽核結案）` ｜ **成果等級**：`L3`
- **證據檔**：[training_summary.json](../results/exp07_rl/training_summary.json)、[rl_tier3_summary.json](../results/exp07_rl/rl_tier3_summary.json)、[simulink_rl_parity.json](../results/exp07_rl/simulink_rl_parity.json)。

| 消融版本 | 訓練環境數 × 總步數（每種子） | RTX 5090 訓練耗時（每種子 / 3 種子合計） | PyTorch↔MATLAB / Simulink 最大誤差 | 實驗四 A 最大穩態 $e_r$ (m) | 3 種子單盲 RoA（末輪未選模 / 驗證選中種子） | 實驗六 A 恢復數（ $\mu=0.85$ $e_r$ ）/ 6B 通過否 | 平均飽和率 $(\delta / F_{x,r})$ (%) | CPU 推論 Mean / P95 (ms) |
|---|---:|---:|---:|---:|---:|---|---:|---:|
| `RL-Base`（固定 μ、 $K=1$ ） | `4,096 × 19.66M` | `229.6 ± 0.4 s` / `688.9 s` | `4.55e-13` / — | `0.335` | `34.9 ± 26.1%` (`34.9%` / `71/169`) | `2/6` (`0.489 m`) / **Pass** | `0.08 / 4.73` | `0.0064 / 0.0080` |
| `RL-DR`（隨機 μ、 $K=1$ ） | `4,096 × 19.66M` | `230.8 ± 0.6 s` / `692.4 s` | `9.09e-13` / — | `0.630` | `35.7 ± 10.3%` (`18.5%` / `36/169`) | `3/6` (`0.305 m`) / **Fail** | `0.21 / 13.30` | `0.0066 / 0.0080` |
| **`RL-DR-Hist`（隨機 μ、 $K=6$ ）** | `4,096 × 19.66M` | `230.4 ± 0.4 s` / `691.3 s` | **`4.55e-13` / `6.66e-16`** | **`0.218`** | **`75.5 ± 1.2%` (`75.1%` / `130/169`)** | **`4/6` (`0.058 m`) / Pass** | **`0.00 / 3.43`** | `0.0072 / 0.0080` |

- **消融核心結論（嚴格 161 點獨立驗證集選模，與 Exp 4A–6C 零重疊）**：對比 `RL-Base` → `RL-DR` → `RL-DR-Hist` 嚴格證實：(1) 僅開 Domain Randomization 卻缺乏歷史觀測（`RL-DR`）陷入部分可觀測 POMDP 保守對沖，末輪未選模 RoA 崩跌至 `18.5 ± 12.8%`、驗證選中種子僅 `36/169 (21.3%)`、3 種子全數在 Exp 5B `0/2` 失敗與 Exp 6B 未恢復，且名義 Exp 4A 偏圓高達 `0.630 m`；(2) 加入 6 步觀測歷史堆疊（`RL-DR-Hist`）後，策略能從近期狀態－動作演變隱式辨識路面摩擦係數，使 3 種子獨立驗證 RoA 達 `78.9 ± 1.4%`、單盲 Exp 5A 穩定跳升至 **`75.5 ± 1.2%`**（末輪未選模亦達 `75.1 ± 1.7%`，種子標準差較 `RL-Base` 縮小逾 20×）、全數通過 Exp 4A/4B/5B/6B/6C，且在 Exp 6A `μ=0.85` 實現 `0.058 m` 高精度恢復；(3) 純 Level-5 `.mat` 匯出與 Simulink `drift_eval_harness.slx` 達成機器精度等級對齊（`6.66e-16`），完全解決前導 MuSHR 99.86% 飽和失真問題（轉向飽和 `0.00%`、速率飽和 `0.00%`）。

---

### 4.7 求解器交叉驗證｜自寫 Base MATLAB vs 官方 MathWorks Toolbox 差異測試（P6.3）
- **狀態**：`[x] 已完成（MATLAB R2026a 實測，四項全數完成）` ｜ **成果等級**：`L3（求解器可信度佐證）`
- **目的**：在相同 `vehicle_params.json`、`test_protocol.json`、`equilibrium_spec.json` 與相同權重 $(Q_5, R, P_5, N_p=25)$ 下，驗證做法一（Base MATLAB + Symbolic Math Toolbox）與官方 Toolbox（Control System / Optimization / Model Predictive Control Toolbox）在數值解、閉迴路軌跡、169 點 RoA 與單步計算時間上的實際差異。證據腳本與結果：[run_exp09_toolbox_audit.m](../experiments/exp09_toolbox_audit/run_exp09_toolbox_audit.m)、[toolbox_audit_summary.json](../results/exp09_toolbox_audit/toolbox_audit_summary.json)。

| 比較項目 | Base MATLAB 自寫方案 | 官方 MathWorks Toolbox | 增益／輸入最大差 | 實驗四軌跡最大差 | 實驗五 A RoA 恢復率差 | 單步／求解計算時間比較（自寫 vs 官方） | 結論判讀 |
|---|---|---|---:|---:|---:|---:|---|
| 平衡點求解（S3） | 阻尼牛頓法＋Symbolic Jacobian | `fsolve` (Optimization) | $\lVert\Delta x^{\ast}\rVert_\infty = 1.06\times 10^{-12}$<br>（ $\Delta\beta = 4.16\times 10^{-12\circ}$ ） | N/A | N/A | **`10.57 ms` vs `19.23 ms`**<br>（殘差 `3.16e-15` vs `3.47e-12`） | **完全一致（ $<10^{-11}$ ）**；自寫快 1.8× 且殘差小 3 個量級 |
| LQR 增益（S4） | Base MATLAB SDA DARE | `dlqr` (Control System) | $\mathrm{rel}\lvert\Delta K\rvert = 8.33\times 10^{-14}$<br>$\mathrm{rel}\lvert\Delta P\rvert = 2.06\times 10^{-14}$ | `4.48e-13 m`（Exp 4A+4B） | **27 vs 27 / 169（0 差異）** | DARE: **`0.172 ms` vs `1.853 ms`**<br>線上單步: `0.0015` vs `0.0015 ms` | **機器精度等價**；自寫 DARE 快 **10.8×** |
| Linear MPC（S5） | Base MATLAB ADMM+IPM QP (`solve_qp_base`) | `quadprog` (Optimization，已快取 `optimoptions`) | $\lvert\Delta\delta\rvert = 1.97\times 10^{-5\circ}$<br>$\lvert\Delta F_x\rvert = 0.128\text{ N}$ | **`2.04e-5 m`**（0.02 mm，Exp 4A+4B） | **59 vs 59 / 169（0 差異）** | Exp 4 Mean/P95:<br>**`0.041/0.047 ms` vs `5.071/6.177 ms`** | **169 點 RoA 零差異**；自寫 QP 比官方 `quadprog` 快 **~120×** |
| NMPC 內層 QP 替換（S6） | Adaptive RTI-SQP（內層 `solve_qp_base`） | Adaptive RTI-SQP（內層替換官方 `quadprog`） | Exp 4 $\lvert\Delta\delta\rvert = 0^\circ$ | **`0 m`（完全一致）** | —（內層等價驗證） | Exp 4 Mean: `1.627` vs `1.611 ms` | **確認自寫內層 QP 無數值偏差** |
| NMPC 整題對照（S6） | Symbolic 變分 RK4 + 自適應 RTI-SQP | `nlmpc` (MPC Toolbox / `fmincon` SQP，含 `MV.ScaleFactor=[0.6,8500]`、解析 Jacobian、`MaxIter=40`) | 9 點 RoA 單步中位數相對代價差 `4.11%`（max $\lvert\Delta\delta\rvert = 3.60^\circ$ ） | **4B `+3 m` 皆恢復**（`2.70` vs `2.82 s`；SS $e_r$ `0.0226` vs `0.2459 m`）<br>**4A `4A_p3deg_p05m` 反例**：自寫 `0.44 s` 恢復，官方 `nlmpc` **未恢復（max $\lvert e_r\rvert = 6.229\text{ m}$ ）** | 未跑 169 點（`nlmpc` 過慢）；9 點單步代價差 `4.11%` | 4B: **`1.89`** vs `223.93 ms`<br>4A: **`1.57`** vs `1,005.15 ms`<br>9 點: **`9.07`** vs `587.76 ms` | **自寫 RTI-SQP 快 65×–118×** 且內建 Jacobi 縮放與 LM 阻尼較開箱 `fmincon` (`MaxIter=40`) 更能抵抗高條件數 $P_5$ ；「169 點 RoA 零差」嚴格限於 LQR 與 Linear MPC |

---

### 4.8 補強 A（實驗八）｜同向心加速度跨半徑泛化測試（R* = 20 m 與 30 m，含 RL 零樣本驗證）
- **狀態**：`[x] 已完成（四控制器 80 回合全測完畢）` ｜ **成果等級**：`L3`
- **測試設計**：固定名義向心加速度 $a_c = 9.00\text{ m/s}^2$（對應 $(R=20\text{ m}, V=13.42\text{ m/s}, \beta^{\ast}=-11.21^\circ, \delta^{\ast}=-4.57^\circ)$ 與 $(R=30\text{ m}, V=16.43\text{ m/s}, \beta^{\ast}=-13.24^\circ, \delta^{\ast}=-7.97^\circ)$ ），於兩組新半徑各測 10 組代表情境（4× Exp 4A、2× Exp 4B、2× Exp 5B、Exp 6B、Exp 6C-2）。模型式三控制器採用相同凍結 $(Q_5, R, N_p=25)$ 與對應半徑之平衡點／線性化；**`RL-DR-Hist` 則以 `R* = 25 m` 訓練完成之凍結權重直接零樣本（Zero-Shot，完全不重練）遷移測試**。證據檔：[exp08_radius_generalization_summary.json](../results/exp08_generalization/exp08_radius_generalization_summary.json)、[table4_radius_generalization.tex](../results/ieee_tables/table4_radius_generalization.tex)。

| 半徑／車速 | 控制器 | 總通過數 | 4A 最大 $e_r$ RMSE (m) | 4B `+3 / -3 m` $T_{\mathrm{rec}}$ (s) | 5B B1 / B2 $T_{\mathrm{rec}}$ (s) & Max $\lvert e_r\rvert$ (m) | 6B 低 μ 斑塊 $T_{\mathrm{rec}}$ / Max $\lvert e_r\rvert$ | 6C-2 純後軸降 μ $T_{\mathrm{rec}}$ / Max $\lvert e_r\rvert$ |
|---|---|---:|---:|---:|---|---|---|
| **$R^{\ast}=20\text{ m}$**<br>($V^{\ast}=13.42\text{ m/s}$) | **LQR-5D** | `8/10` | `0.0031` | `2.72 / 2.36` | **Fail / Fail** (`4.70 / 4.20 m`) | `4.88 s` / `3.09 m` | `2.82 s` / `1.12 m` |
| | **Linear MPC** | **`10/10`** | `0.0031` | `2.72 / 2.38` | `4.84 / 5.10 s` (`3.92 / 1.75 m`) | `4.86 s` / `3.08 m` | `2.78 s` / `1.10 m` |
| | **NMPC** | **`10/10`** | `0.0032` | **`2.48`** / `2.42` | **`3.98 / 1.82 s`** (**`3.36 / 0.79 m`**) | **`4.70 s`** / `3.24 m` | **`2.70 s`** / `1.13 m` |
| | **`RL-DR-Hist` (Zero-Shot)** | **`10/10`** | `0.1809` | `4.86 / 2.48` | `6.86 / 8.00 s` (`3.80 / 3.73 m`) | `6.72 s` / `3.12 m` | `4.48 s` / **`1.01 m`** |
| **$R^{\ast}=30\text{ m}$**<br>($V^{\ast}=16.43\text{ m/s}$) | **LQR-5D** | `8/10` | `0.0062` | `2.70 / 2.40` | **Fail / Fail** (`6.02 / 6.02 m` 越界) | `5.24 s` / `3.65 m` | `3.22 s` / `1.23 m` |
| | **Linear MPC** | **`10/10`** | `0.0062` | `2.70 / 2.36` | `5.48 / 5.82 s` (`5.68 / 2.28 m`) | **`5.20 s`** / `3.62 m` | `3.18 s` / `1.21 m` |
| | **NMPC** | **`10/10`** | `0.0061` | `3.14 / 2.36` | **`4.84 / 1.66 s`** (`4.66` / **`1.04 m`**) | `5.40 s` / `3.85 m` | **`3.10 s`** / `1.25 m` |
| | **`RL-DR-Hist` (Zero-Shot)** | **`10/10`** | `0.2536` | `5.56 / 2.66` | `7.00 / 8.86 s` (**`3.98 m`** / `2.88 m`) | `7.48 s` / **`3.58 m`** | `5.58 s` / **`1.04 m`** |

- **歸納答案（跨半徑核心發現）**：(1) **旋轉不變 5D 極座標誤差＋增量動作徹底解決前導 WheeledLab 無法換半徑的瓶頸**：僅在 $R^{\ast}=25\text{ m}$ 訓練的 `RL-DR-Hist` **完全不重練即可在 $R=20\text{ m}$ 與 $30\text{ m}$（±20% 半徑變化）達成 20/20 零樣本滿分通關**，且於 $R=30\text{ m}$ B1 自旋衝擊（`3.98 m`）、Exp 6B（`3.58 m`）及兩半徑 Exp 6C-2（`1.01 / 1.04 m`）皆拿下全場最小徑向峰值；(2) `LQR-5D` 於非名義半徑遭遇 Exp 5B 大衝擊時全面失守（ $R=30\text{ m}$ 雙雙衝破 `6 m` 越界線），而 `Linear MPC` 與 `NMPC` 皆達 **20/20**，其中 `NMPC` 保持全場最快恢復速度（B2 僅 `1.66–1.82 s`）。

---

### 4.9 關鍵機制診斷與論文撰寫重點筆記（Section IV Discussion & Section VI Limitations 素材）

> 本節記錄針對既有實驗數據深度檢視後歸納出的四項關鍵工程與理論洞見，供 P6 論文撰寫與口試答辯直接引用（所有數值均取自凍結 JSON / `Table II` 與 `web/data/showcase_data.js` 實測軌跡）。

1. **控制平穩性與致動器負荷取捨（Smoothness & Actuator Effort — `Table II` 第 7–8 欄）**
   - **量測現象**：在 `Exp 4B (+3 m)` 中，`Linear MPC`（ $\dot{\delta}$ RMS `0.71°/s`）與 `RL-DR-Hist`（`1.07°/s`、油門變化率 `1.77 kN/s` 全場最平順）均相當柔和；反觀 **`NMPC` 的 $\dot{\delta}$ RMS 高達 `31.01°/s`**。檢視實測軌跡確認其穩態段（ $t \ge 5\text{ s}$ ）完全平穩（`0.01°/s`），但於 $t = 1.9\text{–}3.1\text{ s}$ 進圓貼線暫態出現劇烈來回修盤（`-7.7° → +13.5° → -7.7° → +5.3° → -6.9°`，短暫觸及 `90°/s` 速率上限）。在 `Exp 5B-B1` 大脈衝下亦同：**`RL-DR-Hist` 轉向角速率 RMS 僅 `13.06°/s`**（不到 `NMPC` `31.20°/s` 之一半，且低於 `Linear MPC` `20.20°/s` 與 `LQR-5D` `24.41°/s`），且 17 組工況平均方向盤飽和率為 **`0.00%`**（唯一微幅代價為穩態段有 `0.18°/s` 連續微調，遠低於人手體感門檻）。
   - **成因與論文建議**：模型控制組（`LQR-5D / Linear MPC / NMPC`）為維持統一基準，嚴格共享純狀態與輸入幅值二次型代價 $(Q_5, R, P_5)$ ，**未加入顯式控制變化率罰項 $R_{\dot u}\lVert\Delta u_k - \Delta u_{k-1}\rVert^2$**，致使 SQP 優化器為搶快 `0.04 s` 收斂而充分利用 `90°/s` 轉速天花板；相對地，`RL-DR-Hist` 因獎勵函數明確加入二階平滑與急動懲罰 `p_smooth`（`0.015||a||² + 0.030||a - a_prev||²`）搭配增量 `tanh` 動作輸出，展現最佳實車轉向馬達（EPS）親和度。論文 Section IV 須專節討論「精度／RoA vs. 致動器平穩性」之取捨，並於 Section VI 指出實車部署 NMPC 時應增列顯式輸入變化率權重 $R_{\dot u}$ 。

2. **`Exp 6A (μ = 0.70)` NMPC 退出之物理機理與無煞車 2-Input 模型特性**
   - **非打轉失控，而是車速過高推出 `+6.0 m` 外牆**：`NMPC` 於 `t = 3.20 s` 觸發統一規格強制終止（`e_r_exceeded`：`e_r = +6.011 m > 6.0 m`），當下姿態為 $\beta = -18.88^\circ, \delta = -12.67^\circ$ ，並未翻轉失控。
   - **無煞車設定下的減速關鍵**：本研究採標準後驅 2-input 規格（ $F_{x,r} \in [0, 8500\text{ N}]$ ，不含負煞車力），遭遇突發低摩擦時僅能依賴「完全收油（ $F_{x,r}=0$ ）＋大側滑角橫滑阻力（Scrubbing Drag）」主動降速。於 `t = 3.2 s` 時，`RL-DR-Hist` 全程收光油門（`0.00 kN`）將車速壓至 `11.08 m/s`，險守 `5.717 m` 後成功拉回穩態 `1.020 m`；`LQR-5D`（`11.16 m/s`, `max |e_r|=5.621 m`）與 `Linear MPC`（`11.59 m/s`, `5.709 m`）亦險守外牆；唯獨 `NMPC` 因內部 $\mu=1.0$ 乾地模型高估 30% 抓地力而過早補油（`1.70 kN`），導致當下車速仍高達 **`12.12 m/s`**（離心力 $V^2/R$ 較 RL 高約 20%），多外漂約 `0.3 m` 即壓過 `+6.0 m` 賽道邊界。

3. **LTI-MPC、LTV-MPC 與 Adaptive RTI-SQP NMPC 之設計光譜定位**
   - `Linear MPC` 刻意採用平衡點單次線性化之 **LTI-MPC**，並將終端權重 $P_5$ 設為離散 DARE 解：故在未觸及約束區與 `LQR-5D` 數學嚴格等價（驗證 `Table II` 中 Exp 4A `0.0047 m`、Exp 6A `μ=0.85` `1.501 m`、`μ=1.15` `1.317 m` 數值一致），而在大擾動約束啟動區呈分段線性（Piecewise Affine）動態重分配，純粹隔離出「顯式約束」將 RoA 由 `16.0%` 翻倍至 `34.9%` 之效益。
   - `NMPC`（[nmpc_controller.m](../controllers/nmpc_controller.m)）採 **Adaptive RTI-SQP**：於小中誤差（`scaled_err < 0.5`）執行單次沿軌跡線性化＋單次 QP，數學上即等價於軌跡型 **LTV-MPC**；於大擾動（`scaled_err ≥ 2.0`）則自動擴展至 2–4 輪 Gauss-Newton SQP。因此本研究四控制器已正交涵蓋 `LQR → LTI-MPC → LTV-MPC / NMPC → RL`，無需重複單列一欄固定單步 LTV-MPC。

4. **Cost Blending（代價平滑混合）界線與未來延伸方向**
   - 本研究聚焦單一穩態 Skidpad 分支，模型控制組為維持橫向控制變因刻意不使用 Cost Blending（全程採凍結常數 $(Q_5, R, P_5)$ ）；而 RL 組則於獎勵設計中採用連續高斯門控（`g_beta`, `g_er`），實現類似「大偏離先保姿態 → 貼圓後精細鎖點」之連續軟混合。
   - 明確列入論文 Section VI Future Work：未來推廣至**變曲率賽道（直線抓地 ↔ 入彎甩尾 ↔ 出彎拉正）**與極端低附著工況時，可結合「**線上摩擦估測器 $\hat{\mu}$ ＋ 姿態/路徑 Cost Blending ＋ 顯式輸入變化率懲罰 $R_{\dot u}$ ＋ 含煞車之四輪載重轉移模型**」。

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
| **Fig. 5** | 雙欄（`7.16 in`） | **四控制器 2D `(Δβ₀, Δr₀)` 穩定恢復區域（RoA）熱圖＋邊界疊圖＋169 點失效分類堆疊條圖** | `P3–P5`（**已產出並視覺驗證** [fig5_all_roa.png](figures/fig5_all_roa.png) / [PDF](../web/assets/fig5_all_roa.pdf)） | 展現四階層擴張的 RoA（27 → 59 → 130 → 146 / 169） |
| **Fig. 6** | 雙欄（`7.16 in`） | 四控制器摩擦強健性對比：(a) Exp 6A 固定 $\mu_{\mathrm{scale}}$ 掃描（標註 NMPC `0.70` 退出與 RL `0.85` `0.058 m` 恢復）；(b) Exp 6B 中途斑塊；(c) Exp 6C-2 純後軸 `-50%` 降 $\mu$ | `P3–P5`（**已產出並視覺驗證** [fig6_robustness.png](figures/fig6_robustness.png) / [PDF](../web/assets/fig6_robustness.pdf)） | 呈現固定參數模型與歷史感知 DR-RL 之強健性權衡 |
| **Table II** | 雙欄（`table*`） | **四控制器九大類控制性能量化指標總對照表**（Exp 4A/4B、5A RoA、5B、6A/6B/6C、平滑度、飽和與可行性、CPU 計算耗時與離線訓練成本） | `P3–P5`（**自動生成** [table2_controller_comparison.tex](../results/ieee_tables/table2_controller_comparison.tex)） | 零手抄直出 JSON 總表，完整回應原計畫全部評估指標 |
| **Table III** | 單欄（`table`） | RL 訓練成本、三組消融（`RL-Base` / `RL-DR` / `RL-DR-Hist`）、3 種子 RoA 統計與 PyTorch↔MATLAB / Simulink 對齊精度 | `P5`（**自動生成** [table3_rl_ablation.tex](../results/ieee_tables/table3_rl_ablation.tex)） | 補齊第 9 項指標「RL 訓練成本」與消融嚴謹性 |
| **Table IV** | 雙欄（`table*`） | **跨半徑泛化測試總表**（ $R^{\ast}=20\text{ m}, 30\text{ m}$ ，含 `RL-DR-Hist` 零樣本 20/20 通關實測） | `Exp 8`（**自動生成** [table4_radius_generalization.tex](../results/ieee_tables/table4_radius_generalization.tex)） | 直接回應前導 WheeledLab 換半徑失敗之教訓，證實 5D 極座標泛化力 |

---

## 六、審稿防禦檢查清單（撰寫 IEEE 論文前必核）

- [x] **公平性核對（全四控制器已達成）**：LQR-3D、LQR-5D、Linear MPC、NMPC 及三組 RL 消融全部使用相同 50 Hz 控制週期、相同 $(\delta, \dot\delta, F_{x,r}, \dot F_{x,r})$ 限制、相同 500 Hz RK4 Plant（`eval/run_closed_loop_sim.m`），且模型式三者（LQR-5D / Linear MPC / NMPC）嚴格共享同一份 `config/tier1_weights.json` 權重 $(Q_5, R, P_5, N_p=25)$ 。
- [x] **物理自洽核對（P0 已達成）**： $D_i(\mu_{\mathrm{nom}})$ 與摩擦圓 $\mu_{\mathrm{nom}} F_{z,i}$ 誤差為 `0.0 N`，前後單輪分別依精確靜載荷（4,367.2 N / 4,216.6 N）獨立擬合，零載荷外推。
- [x] **計算時間與跨平台等價核對（P3–P5 已達成）**：所有單步計算時間均於同一 CPU（AMD Ryzen 9 9950X, MATLAB R2026a）實測並同時報告 Mean / Median / P95 / Max；RL 匯出策略通過 3 種子統計、PyTorch↔MATLAB（`4.55e-13`）與 Simulink 8D 閉迴路（`6.66e-16`）精確驗證。
- [ ] **宣稱界線核對**：撰寫論文 Section VI 時須誠實說明固定載荷 3-DOF 單車假設限制（不含左右輪距與左右單側輪非對稱偏航力矩 $\Delta M_z$ ，單軸坑洞測試為 Exp 6C，四輪獨立坑洞列為未來延伸），且不混用 WheeledLab MuSHR 數據。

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
   - 關鍵指標（歷史 Batch 2 初版快照，2026-12-02 已依 ADR-019 改採 161 點獨立驗證集重訓並更新上方 §4.6）：最新單盲 `RL-DR-Hist` 3 種子 RoA `75.5% ± 1.2%`（末輪未選模 `75.1% ± 1.7%`；驗證選中種子 **130/169, 76.92%**），Exp 6A `μ=0.85` 主表唯一恢復（`e_r=0.058 m`）、`μ=0.70` 存活最低偏圓（`1.020 m`），PyTorch↔MATLAB 誤差 `4.55e-13`、Simulink 8D 閉迴路誤差 `6.66e-16`、CPU 推論 Mean `0.0072 ms` / P95 `0.0080 ms`。
5. **IEEE 向量圖與自動生成 LaTeX 表格**：
   - `plotting/{plot_fig4_all_waveforms,plot_fig5_all_roa,plot_fig6_robustness,generate_ieee_tables}.m`
   - `results/ieee_figures/{fig4_all_waveforms,fig5_all_roa,fig6_robustness}.{pdf,png}`（已全數高解析度視覺檢查無重疊／無裁切；既有 `fig1–fig3`、`fig4_tier1_waveforms`、`fig5_tier1_roa` 完好保留）
   - `results/ieee_tables/{table2_controller_comparison,table3_rl_ablation}.tex`（100% 由凍結 JSON 自動生成，零手抄）

### 8.2 Batch 3 下一步動作（待人工審閱後啟動）
1. **P6（IEEE 雙欄論文撰寫）**：直接引用已就緒的 `Fig. 1–6`（向量 PDF）與 `Table I–III`（`vehicle_params.json` + 自動生成 `.tex`）撰寫 `IEEEtran` 6–8 頁雙欄論文，並落實 §6 審稿防禦清單（含 3-DOF 單車邊界與 WheeledLab 數據隔離說明）。
2. **§4.7（官方 MathWorks Toolbox 交叉審計，選用）**：待本機安裝 Control / Optimization / MPC Toolbox 後，透過已預留之 `opts.solver_backend = 'mathworks_toolbox'` 介面同場比較 `fsolve` / `dlqr` / `quadprog` / `nlmpc`。
3. **Git 提交管理**：Batch 2 依規範停於未提交狀態（未執行 `git commit` / `git push`），請人工審閱 diff、PNG 圖表與活文件後再決定提交。
