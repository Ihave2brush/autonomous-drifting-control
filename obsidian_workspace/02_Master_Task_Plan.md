# 全新完整任務計畫：自主穩態圓周甩尾控制與多策略比較

> **文件編號**：DOC-01（Master Task Plan）  
> **版本／更新日期**：v1.2（2026-12-02，ADR-020 完成 Protocol v1.4 / Schema v1.1 與 25 項外部審查修正，含無約束 LMPC 消融、2×2 RL 重訓、真實 `quadprog` 審計與乾淨 clone 65/65 測試；**註：英文 IEEE PDF `paper/main.pdf` 暫標為待辦，待下輪同步最新數據重編**）  
> **配套文件**：[03_Methodology_and_Decisions](03_Methodology_and_Decisions.md)（設計決策與工具選型）、[04_Verification_and_Experiment_Log](04_Verification_and_Experiment_Log.md)（檢核與實驗結果紀錄）<br>
> **原始提案基準**：[期中 Proposal](https://docs.google.com/document/d/105x4QwPlom8lIR9vvY2FoRgpiQHwlPHifSbhc5qGNUY/edit)、[提案簡報](https://docs.google.com/presentation/d/1PaFHqtHJpo1MB81JVLEVwuG0R9qcJrlj/edit)  
> **最終交付形式**：繁體中文完整研究報告（[06_Chinese_Full_Report](06_Chinese_Full_Report.md)）＋ 互動式實測軌跡網站（`web/`）＋ 純 JSON 可重現 MATLAB/Simulink/PyTorch 程式碼與 65/65 MATLAB＋5/5 PPO 測試套件（英文雙欄 `paper/main.pdf` 待下輪同步重編）

---

## 一、回應指導老師建議的核心調整對照

針對老師對期中提案的四點核心建議，本新版任務計畫逐項落地如下：

| 老師建議重點 | 原提案缺口 | 本計畫具體落地位置 |
|---|---|---|
| **1. 補齊參數來源** | 僅寫「合理物理依據」，尚未鎖定車體質量、慣量、軸距與單輪轉車軸規則 | `P0` 凍結共用固定數值檔 `vehicle_params.json`：車體對標真實 D-segment 中型後驅房車（BMW G20 330i RWD ＋駕駛與測試設備）與 MathWorks Vehicle Dynamics Blockset 預設中型房車參數；輪胎採 MathWorks 官方 `235/45R18` MF52（GCAPS 實測基礎），並確保單輪靜載荷與 S1 的 4,300 N 工況誤差在 ±2% 以內（詳見 [DOC-02 §二](03_Methodology_and_Decisions.md)）。 |
| **2. 補齊具體測試條件** | 實驗四～七僅描述定性項目，缺控制頻率、半徑、車速、擾動幅度與恢復判定標準 | `P0` 凍結 `test_protocol.json`（現為 `v1.3`）：統一 500 Hz 物理積分／50 Hz 控制週期、Skidpad 基準半徑 R* = 25 m（另測 20 / 30 m 匹配車速）、名義甩尾車速 V* = 15.0 m/s（由實驗三鞍結分岔於 ADR-009/ADR-012 正式定案；V = 12 m/s 保留為實驗二開迴路與濕滑對照）、統一轉向與驅動力幅值／速率限制、以及實驗五 2D `(Δβ, Δr)` 網格掃描與實驗六固定／階躍／前後軸分時坑洞降 μ（6A/6B/6C）測試矩陣。 |
| **3. 說明偏離圓形路線時如何修正** | 平衡點僅定義在 3 維車體動態 `(v_x, v_y, r)`，未定義圓周軌跡誤差如何回授修正 | `P2`–`P3` 採用**旋轉不變 5 維極座標誤差狀態** `[v_x, v_y, r, e_r, e_χ]`，先驗證 3 維純姿態穩態，再接入 `(e_r, e_χ)` 耦合修正（明確交代外拋 $e_r > 0$ 與內切 $e_r < 0$ 時前輪反打角與後輪推力如何協調，詳見 [DOC-02 §三](03_Methodology_and_Decisions.md)）。 |
| **4. 先完成基本控制方法比較，再擴充複雜控制器** | 原規劃容易把 NMPC、RL 與第 9 節物理擴充同時展開，造成主線延宕 | 實施**嚴格分層過關制（Tiered Gate）**：**Tier 1（LQR vs Linear MPC 完整完成實驗四～六）** → 過關後才開 **Tier 2（NMPC）** → 過關後才開 **Tier 3（RTX 5090 同源 PyTorch RL 匯入 Simulink）**；第 9 節物理擴充列為 **Tier 4（選擇性延伸）**，絕不阻擋主線交付。 |

---

## 二、專案結案與最新升級現況總覽（2026-12-02 更新，ADR-020）

- **全主線 P0–P5、補強實驗與 25 項外部審查修正已完成（位於 `/data/autonomous-drifting/`）**：
  - **P0–P2（S1–S3）**：Option B 前後輪精確靜載荷 MF52 純側偏擬合（零載荷外推）、3-DOF + 5D 極座標 Plant、Simulink 8D 等價（`2.49e-13`）、PyTorch RTX 5090 `float64` 等價（`2.31e-13`, `332k env-steps/s`）、數值平衡存在視窗 $a_c/(\mu_r g)\in[0.805, 0.900]$ 鎖定 $V^{\ast}=15.0\text{ m/s}$ 。
  - **P3–P5（Exp 4A–7，Protocol v1.4 / Schema v1.1）**：LQR-3D/5D、LTI Linear MPC（含無約束 169 點消融證實 `27 → 59` 全 `+32` 點源自顯式約束）、Adaptive RTI-SQP NMPC（含嚴格收斂／MaxIter／重試分離遙測）、以及修復 PPO 逾時截斷覆寫缺陷後重訓之**完整 2×2 消融**（`RL-Base / RL-Hist / RL-DR / RL-DR-Hist` × 3 seeds，161 點獨立驗證選模）全數重跑完成；8 組 MATLAB 測試於**純 JSON 乾淨 clone 環境下 `65/65 PASS`**，Python 端 `test_ppo_truncation_bootstrap.py` `5/5 PASS`。
  - **Exp 8（跨半徑泛化）**： $R^{\ast}\in\lbrace 20, 30\rbrace \text{ m}$ （給定目標平衡參考 $(x_5^{\ast}, u^{\ast})$ ）實測完畢，`Linear MPC` 與 `NMPC` 達 `20/20`，凍結權重 `RL-DR-Hist` 達 `18/20` 嚴格終點整定（`20/20` 存活，`R=20 m` `10/10`、`R=30 m` `8/10`），`LQR-5D` `16/20`（`18/20` 存活）。
  - **§4.7（官方 MathWorks Toolbox 真實後端審計）**：修復 `nmpc_controller.m` 內層後端覆寫與 `skip_lmpc_roa` 硬寫問題後完成實測；LQR（`27/27`）與 Linear MPC（`59/59`, `roa_recomputed: true`）達 169 點零差且快 `19.1×`–`140×`；NMPC 內層真切換 `quadprog` 差 `1.74 mm`（RMSE）／`8.19 mm`（軌跡）且自寫快 `4.45×`；官方 `nlmpc` 於 Exp 4B 恢復較慢（`8.02 s`）且於 Exp 4A 反例越界（`max |e_r|=6.006 m`）。
  - **P6 與展示交付**：完成繁體中文完整研究報告（[06_Chinese_Full_Report.md](06_Chinese_Full_Report.md)）、自動生成 `Fig. 4–6` 與 `Table II–IV`（LaTeX）、互動式靜態網頁（`web/`）與 Obsidian 知識庫；**待辦：本機英文 `IEEEtran` 雙欄論文（`paper/main.tex` / `paper/main.pdf`，目前仍為 ADR-019 舊版）待下輪同步 Protocol v1.4 數據後重編**。
- **前導 RL 技術驗證（WheeledLab MuSHR）**：僅作為 `L1` 前導設計教訓參考，嚴格不混入主線 3-DOF 乘用車對照表。

---

## 三、分階段任務總表（P0 – P6）

> **原則**：每個階段結束都有明確的 **Go / No-Go 檢核門檻**，前階段未通過不進入下一層控制複雜度。

### Phase P0｜S1 簽核與全域固定數值／通訊格式凍結（預計 0.5–1 天）
- **核心目標**：結束 S1 停滯狀態，將「參數、符號約定、致動器限制、測試協議」凍結成機器可讀的固定數值與通訊格式檔，讓後續 MATLAB 與 Python/RL 平行開發零分歧。
- **任務清單**：
  1. **P0.1 S1 人工驗收與選項 B 前後輪專屬擬合**：核對 [s1_technical_report.md](../docs/s1_technical_report.md) 既有單輪 4,300 N 基準並簽核 S1；依已拍板之 **選項 B（50.9/49.1 配重， $m=1{,}750\text{ kg}$ 、 $l_f=1.400\text{ m}$ 、 $l_r=1.450\text{ m}$ ）**，於本機 MATLAB R2026a 使用既有 `fit_official_lateral.m` 針對**前單輪 4,367.2 N** 與**後單輪 4,216.6 N** 各自擬合一組無載荷外推之四係數 Pacejka（保留 S1 原始 4,300 N 檔案與 14/14 測試不動），並明定大甩尾角（ $|\alpha|>18.56^\circ$ ）之解析延伸紀錄規範。
  2. **P0.2 凍結共用參數檔（`config/vehicle_params.json`）**：寫入經核定的前後輪各組 `(B, C, D_w, E)`、對應 $\mu_{\mathrm{nom},f}, \mu_{\mathrm{nom},r}$ 、以及 D-segment 中型 RWD 房車參數（ $m=1{,}750\text{ kg}$ 、 $I_z=2{,}875\text{ kg}\cdot\text{m}^2$ 、 $l_f=1.400\text{ m}$ 、 $l_r=1.450\text{ m}$ 、致動器上限與速率限制）。
  3. **P0.3 凍結測試協議檔（`config/test_protocol.json`）**：明定實驗四、五 A/B、六 A/B 的初始狀態、擾動向量、μ 序列、時長（20 s）、50 Hz 控制採樣與恢復整定帶門檻。
  4. **P0.4 統一數據輸出格式（`config/eval_schema.json`）**：規定所有控制器模擬結果皆輸出統一結構（時序 CSV + 9 項指標 JSON），供統一繪圖與 IEEE 表格腳本直接讀取。
- **必檢驗收項目（Gate P0）**：
  - [ ] S1 輪胎模型於 0°–40° 區間峰值誤差與斜率符號經人工確認並簽核。
  - [ ] 確認 $D_i(\mu_{\mathrm{nom}}) = \mu_{\mathrm{nom}} F_{z,i}$ 與摩擦圓上限完全一致（無 $D > \mu F_z$ 矛盾）。
  - [ ] 四份 JSON 規格檔完成版本號標記（`v1.0`）並寫入 [DOC-03](04_Verification_and_Experiment_Log.md)。

---

### Phase P1｜S2 3-DOF 非線性整車模型建立與開迴路驗證（對應實驗一、二，預計 1–2 天）
- **核心目標**：建立可同時用於 MATLAB 數值分析與 Simulink 閉迴路的 3-DOF 整車＋5 維極座標運動學模型，驗證 Power Oversteer 物理行為正確。
- **任務清單**：
  1. **P1.1 實作整車狀態方程模組**：包含 `(v_x, v_y, r)` 動力學、全域 `(X, Y, ψ)` 及圓周極座標 `(e_r, e_χ)`，前後輪側偏角強制使用精確 `atan2`，後輪側向力採含底限摩擦圓縮放。
  2. **P1.2 完成實驗二（開迴路動態驗證）**：固定前輪轉向角（例如 $\delta = +8^\circ$ 左轉），掃描不同階躍後輪驅動力 $F_{x,r} \in \lbrace 0.1, 0.4, 0.7, 0.9\rbrace \thinspace \mu F_{z,r}$ ，記錄 $(\beta, r, v_x, X, Y)$ 與後輪可用側向力變化。
  3. **P1.3 建立獨立數值檢查腳本**：驗證無轉向直線加速、低速穩態過彎（轉向不足特性）、高速大驅動力過度轉向與自旋（Spin-out）、步長收斂性（`dt = 0.002 s` vs `0.0005 s` 誤差 `< 1e-4`）。
- **必檢驗收項目（Gate P1）**：
  - [ ] 座標符號自洽檢查通過：左轉（CCW）時 $r > 0$ 、穩態甩尾時 $\beta < 0$ 、反打時 $\delta < 0$ 。
  - [ ] 開迴路明確觀察到：隨 $F_{x,r}$ 增加，後輪可用側向力下降並從穩定過彎轉變為 Oversteer 乃至 Spin-out。
  - [ ] 確認全域座標 `(X, Y, ψ)` 算出的 $(e_r, e_{\chi})$ 與極座標 ODE 積分結果完全吻合（誤差 `< 1e-6`）。

---

### Phase P2｜S3 穩態甩尾平衡點求解、局部線性化與平行基礎建設（對應實驗三，預計 2 天）
- **核心目標**：找出物理可達的穩態甩尾工作點與穩定性結構，同時平行搭好 Simulink 評測台與 PyTorch 同源環境骨架。
- **任務清單**：
  1. **P2.1 穩態平衡點求解（實驗三主體）**：固定主工況（ $R^{\ast} = 25\text{ m}$ 、 $V^{\ast} = 12\text{ m/s}$ 、 $\mu = \mu_{\mathrm{nom}}$ ），以多初值 `fsolve` 求出**正常抓地平衡點**與**大側滑反打甩尾平衡點** $(\beta^{\ast}, \delta^{\ast}, F_{x,r}^{\ast})$ 。
  2. **P2.2 參數地圖掃描**：分別掃描車速 $V \in [8, 16]\text{ m/s}$ 、半徑 $R \in [15, 35]\text{ m}$ 、摩擦係數 $\mu \in [0.5, 1.1]\thinspace \mu_{\mathrm{nom}}$ ，繪製可行甩尾平衡點分岔／存在區間圖。
  3. **P2.3 雙層局部線性化與特徵值分析**：
     - 針對 **3 維姿態系統** $x_3 = [v_x, v_y, r]^T$ 求 $(A_3, B_3)$ 與特徵值，驗證開迴路甩尾平衡點具正實部特徵值（鞍點不穩定）且能控矩陣滿秩。
     - 針對 **5 維極座標系統** $x_5 = [v_x, v_y, r, e_r, e_{\chi}]^T$ 求 $(A_5, B_5)$ 與特徵值，驗證 5 維增廣系統亦完全可控制，匯出 `config/equilibrium_spec.json`。
  4. **P2.4（可平行）建立統一 Simulink 閉迴路評測架構**：統一 Plant、致動器限幅＋速率限制器（統一放在控制器輸出與 Plant 之間，確保 LQR 也被施加相同物理限制）、擾動注入器與 9 項指標自動計分腳本。
  5. **P2.5（可平行）建立 PyTorch GPU 向量化 3-DOF Pacejka 環境並做數值等價驗收**：讀取同一份 `vehicle_params.json`，與 MATLAB 執行相同開迴路輸入序列，驗證全狀態軌跡誤差 `< 1e-5`（此時**尚未開始練 RL**，只先驗通數值一致性）。
- **必檢驗收項目（Gate P2）**：
  - [ ] 平衡點殘差 $\lVert \dot{x}(x^{\ast}, u^{\ast}) \rVert_\infty < 10^{-8}$ ，且滿足反打條件（ $r^{\ast} > 0, \beta^{\ast} < 0, \delta^{\ast} < 0$ ）與 $F_{x,r}^{\ast} \le 0.90\thinspace \mu F_{z,r}$（預留控制裕度）。
  - [ ] 3 維與 5 維系統之開迴路特徵值均確認至少有一個不穩定模態（ $\mathrm{Re}(\lambda) > 0$ ），且能控性矩陣條件數合理、滿秩。
  - [ ] 固定輸入開迴路下，Simulink 評測台與 MATLAB ODE 誤差 `< 1e-6`；PyTorch 複刻環境與 MATLAB 誤差 `< 1e-5`。

---

### Phase P3｜Tier 1 基本控制器完整比較：LQR vs Linear MPC（對應實驗四～六初版，預計 3–4 天）
> **🔒 老師指定之第一道強制關卡**：必須先把基本模型式控制器（LQR 與 Linear MPC）的「姿態穩定 + 圓周偏離修正 + 實驗四～六」完整做完並產出對照數據，才准進入 NMPC 與 RL。

- **任務清單**：
  1. **P3.1 階段式 LQR 設計（先 3-state 再 5-state）**：
     - **LQR-3D（純姿態基準）**：使用 $(A_3, B_3)$ 求解離散無限時域 DLQR（50 Hz），驗證可將開迴路不穩定甩尾平衡點穩定化，同時**刻意記錄**：純 3-state 控制在受到擾動後「姿態恢復但圓心漂移」的現象（作為導入 5 維修正的直接對照證據！）。
     - **LQR-5D（含圓周偏離修正）**：使用 $(A_5, B_5)$ 求解 5 維 DLQR，驗證外拋（ $e_r = +3\text{ m}$ ）與內切（ $e_r = -3\text{ m}$ ）皆可平順拉回 $R^{\ast} = 25\text{ m}$ 。
  2. **P3.2 Linear MPC（5-state）設計**：
     - 使用與 LQR-5D **完全相同的 $(A_5, B_5)$ 與相同對齊基準權重 $(Q, R)$**，加入顯式約束： $|\delta| \le \delta_{\max}$ 、 $|\Delta \delta| \le \dot \delta_{\max} T_s$ 、 $0 \le F_{x,r} \le F_{x,\max}$ 、 $|\Delta F_{x,r}| \le \dot F_{x,\max} T_s$ ，預測時域 $N_p = 20$ – $30$（0.4–0.6 s）。
  3. **P3.3 執行 Tier 1 全套實驗（實驗四、五 A/B、六 A/B）**：
     - 跑完 LQR-3D（僅作圓心漂移對照）、LQR-5D、Linear MPC 三組於同一測試協議下的完整數據、9 項指標與 2D `(Δβ, Δr)` 恢復熱圖。
     - 量化分析：顯式輸入與速率約束在飽和邊界附近究竟讓 Linear MPC 比 LQR 擴大多少穩定恢復區間，以及在何種大 $\Delta \beta$ 下線性化預測開始失效（為引入 NMPC 建立清晰動機！）。
- **必檢驗收項目（Gate P3 — Tier 1 結案門檻 & Batch 1 停靠點）**：
  - [ ] LQR-5D 與 Linear MPC 在實驗四皆達成 20 s 穩定定圓甩尾（穩態 $|e_\beta| < 0.5^\circ$ 、 $|e_r| < 0.10\text{ m}$ ）。
  - [ ] 明確產出「LQR-3D 圓心漂移 vs LQR-5D 圓周回歸」的定量比較圖，直接回應老師關於「偏離圓形路線如何修正」之提問。
  - [ ] 完成 LQR-5D vs Linear MPC 之實驗五 2D RoA 網格圖、實驗六 μ 變化表與單步計算時間統計，並寫入 [DOC-03](04_Verification_and_Experiment_Log.md)。
  - [ ] **可抽換求解器介面預留**：`lqr_controller.m` 與 `linear_mpc.m` 採標準化 `solver_backend` 參數介面（預設 `'base_matlab'`，預留 `'mathworks_toolbox'` 掛點），供後續安裝官方 Toolbox 後直接做差異交叉驗證。
  - [ ] **Batch 1 清潔停靠（防 Token 耗盡中斷）**：完成 P0–P3 全部自動化驗證、向量圖輸出與 DOC-02/03 交接摘要後，即可先主動收尾暫停，待下一輪再接續啟動 P4（NMPC）與 P5（RL）。

---

### Phase P4｜Tier 2 進階非線性模型控制：NMPC 與模型式三方決戰（預計 3–4 天）
- **核心目標**：導入完整非線性 3-DOF Pacejka + 含底限摩擦圓預測模型，驗證非線性預測在大側滑角與大擾動下對穩定恢復域（RoA）的真實擴張效益與計算代價。
- **任務清單**：
  1. **P4.1 NMPC 實作與求解器調校**：採 5 維非線性離散模型（RK4 或多重打靶 Multiple Shooting），預測時域與權重架構盡可能對齊 Linear MPC，加入摩擦圓耦合與軟終端／路徑限制以避免求解器中途無解（infeasible）。
  2. **P4.2 數值收斂與即時性檢核**：確認在實驗四與實驗五各測試點之求解器退出狀態、最大迭代次數與單步計算時間（Mean / P95 / Max ms）。
  3. **P4.3 執行實驗四、五 A/B、六 A/B 並完成模型式三方對比**：產出 **LQR vs Linear MPC vs NMPC** 的九項指標總表、重疊 2D RoA 邊界圖、以及實驗六在「未知 μ 失配／階躍突降」下 NMPC 的性能退化診斷（為 Tier 3 RL 的 Domain Randomization 動機鋪路）。
- **必檢驗收項目（Gate P4 — Tier 2 結案門檻）**：
  - [ ] NMPC 在實驗四穩態誤差不高於 Linear MPC，且全程求解成功率 100%。
  - [ ] 在實驗五 2D `(Δβ, Δr)` 掃描中，NMPC 的成功恢復面積明顯大於 LQR 與 Linear MPC，並能以輪胎非線性曲線工作點解釋差異原因。
  - [ ] 完整記錄 NMPC 單步計算耗時（對比 LQR / Linear MPC 的數量級差異）。

---

### Phase P5｜Tier 3 強化學習（RL）接軌與四方同場決戰（對應實驗七，預計 3–4 天）
- **核心目標**：利用本機 RTX 5090 在 100% 數值同源的 PyTorch 3-DOF Pacejka 環境中訓練具備抗擾與未知 μ 適應能力的 PPO 策略，匯出權重回 Simulink 與 LQR / Linear MPC / NMPC 進行無縫公平比較。
- **任務清單**：
  1. **P5.1 建構反踩坑 RL 環境與訓練課程（Curriculum）**：
     - **觀測**：與 MPC 完全對齊的 5 維極座標誤差 `[v_x, v_y, r, e_r, e_χ]` + 上一步動作 `a_{t-1}`，並做消融對照：`Stateless MLP` vs `History Stack (K=6 步)`（或輕量 GRU）。
     - **動作**：輸出增量 `(Δδ, ΔF_{x,r})` 經 `tanh` 嚴格映射至與 MPC 完全一致的速率與幅值上下限（從架構上根除先前 MuSHR 的 99.86% Bang-Bang 飽和問題）。
     - **獎勵**：目標平衡點 `(V*, β*, r*, e_r=0, e_χ=0)` 高斯核追蹤（以 $e_r$ 門控側滑分）＋ 大側滑防自旋護欄 ＋ 動作平滑一／二階變化懲罰。
     - **訓練分布（針對實驗五、六）**：70% 大範圍失穩態 `(Δβ, Δr, Δe_r)` 出生 + 回合中瞬時衝擊 + **μ Domain Randomization（訓練期隨機化 μ ∈ [0.55, 1.15] μ_nom 及中途階躍）**。
  2. **P5.2 平行訓練與三組關鍵消融**：
     - `RL-Base`（固定名義 μ、無歷史）vs `RL-DR`（隨機化 μ、無歷史）vs `RL-DR-Hist`（隨機化 μ + 6 步歷史緩衝），記錄訓練時間與收斂曲線（直接填寫第 9 項指標「RL 訓練成本」）。
  3. **P5.3 權重匯出與 Simulink 數值對齊檢查**：將最終 Actor 權重匯出為純矩陣 `.mat`（或 ONNX），嵌入 Simulink `MATLAB Function` block，驗證 PyTorch 與 Simulink 單步推論輸出誤差 `< 1e-6`。
  4. **P5.4 執行實驗七（四方大決戰）**：在完全相同的 Simulink 環境下重跑實驗四、五 A/B、六 A/B，產出 **LQR vs Linear MPC vs NMPC vs RL** 完整九項指標總表、四層重疊 2D RoA 圖與計算時間對比。
- **必檢驗收項目（Gate P5 — Tier 3 結案門檻）**：
  - [ ] Simulink 匯入之 RL 策略與 PyTorch 推論輸出一致（誤差 `< 1e-6`），且單步推論時間 `< 0.5 ms`。
  - [ ] RL 在實驗四的油門／驅動力飽和率與轉向平滑度達標（無高頻劇烈抖動，Control Effort 與 MPC 處於可比量級）。
  - [ ] 產出「實驗五 RoA」與「實驗六未知 μ 失配／階躍」之四方完整量化結果，客觀呈現 RL 相較於 NMPC 的優勢與殘餘缺點（如穩態微幅殘差、離線訓練成本）。

---

### Phase P6｜IEEE 雙欄論文彙整、圖表定稿與可選延伸（預計 2–3 天）
- **核心目標**：將所有通過驗收的數據與圖表彙整成可直接投稿／繳交的 IEEE 雙欄格式完整報告。
- **任務清單**：
  1. **P6.1 統一 IEEE 視覺規格出圖**：依 [DOC-02 §六](03_Methodology_and_Decisions.md) 與 [DOC-03 §四](04_Verification_and_Experiment_Log.md) 的圖表編號與單欄／雙欄尺寸，批次輸出向量 PDF/EPS（統一字體 ≥ 8 pt、統一四控制器配色）。
  2. **P6.2 撰寫 IEEE 雙欄草稿與交叉檢核**：逐一核對內文每個數值與 [DOC-03](04_Verification_and_Experiment_Log.md) 原始實驗 JSON 一致，不混用 MuSHR 與乘用車數據。
  3. **P6.3（官方 MathWorks Toolbox 交叉驗證，於安裝 Control / Optimization / MPC Toolbox 後執行）**：以相同固定數值檔與測試協議，分別比對 `Base MATLAB DARE vs dlqr`、`Base MATLAB QP vs quadprog/mpc`、`Symbolic RTI-SQP vs nlmpc` 之解差異、軌跡偏差、RoA 一致性與單步計算時間，將定量差異寫入 [DOC-03 §4.7](04_Verification_and_Experiment_Log.md) 與論文驗證附註。
  4. **P6.4（Tier 4 可選延伸，僅在主線全數定稿後執行）**：選擇性補一組「加入簡化縱向載荷轉移或後輪輪速動態（原計畫 §9.1–9.2）」之敏感度附錄，或補一段「與本機 WheeledLab 3D 物理引擎 Sim-to-Sim 觀察」作為未來工作展望。
- **必檢驗收項目（Gate P6）**：
  - [ ] 論文完整符合 `IEEEtran` 雙欄排版，無溢欄（overfull hbox）、無模糊點陣圖、所有符號與單位前後一致。
  - [ ] 老師四項意見（參數來源、測試條件、偏離圓軌跡修正、基本到複雜遞進）皆可在論文對應章節直接找到明確回答與圖表證據。

---

## 四、平行處理與多 Agent 分工規劃（Parallel Execution Plan）

本專案嚴格區分**串行關鍵路徑（必須單點鎖定固定數值與通訊格式）**與**可高度平行化的工作波次（Multi-Agent Waves）**。以下為建議的執行相依圖與 Agent 任務分配：

```mermaid
flowchart TD
    P0["P0: S1 簽核 + 凍結 4 份 JSON 固定數值與通訊格式<br/>(串行關鍵點)"] --> P1["P1: S2 3-DOF 整車模型與開迴路驗收"]
    P1 --> W1A["Wave 1 - Agent A<br/>S3 平衡點 + (A,B) 線性化"]
    P1 --> W1B["Wave 1 - Agent B<br/>Simulink 統一評測台 + 9 指標腳本"]
    P1 --> W1C["Wave 1 - Agent C<br/>PyTorch GPU 3-DOF 複刻 + 等價檢核"]

    W1A --> G2{"Gate P2<br/>平衡點與等價性凍結"}
    W1B --> G2
    W1C --> G2

    G2 --> W2A["Wave 2 (Tier 1) - Agent A<br/>LQR (3D + 5D) 設計與 Exp 4-6"]
    G2 --> W2B["Wave 2 (Tier 1) - Agent B<br/>Linear MPC (5D) 設計與 Exp 4-6"]
    G2 --> W2C["Wave 2 - Agent C<br/>IEEE 雙欄模板 + Sec I-III 草稿與圖 1-3"]

    W2A --> G3{"Gate P3 (Tier 1)<br/>基本控制器比較過關"}
    W2B --> G3

    G3 --> W3A["Wave 3 (Tier 2) - Agent A<br/>NMPC 設計與 Exp 4-6 + 耗時統計"]
    G3 --> W3B["Wave 3 (Tier 3) - Agent B<br/>RTX 5090 PPO 訓練 + 消融 + 匯出 Simulink"]
    G3 --> W3C["Wave 3 - Agent C<br/>自動化跨控制器 RoA 疊圖與 IEEE 表格引擎"]

    W3A --> G5{"Gate P4 & P5<br/>四控制器數據總合"}
    W3B --> G5
    W3C --> G5
    W2C --> G5

    G5 --> P6["P6: IEEE 雙欄完稿與最終交叉審核"]
```

### 多 Agent 波次分工與同步通訊格式表

| 波次 | 前置解鎖條件 | 可完全平行之工作流 | 角色分工（建議 2–3 Agent） | 輸出交接與通訊格式（防衝突邊界） |
|---|---|---|---|---|
| **Wave 0（串行）** | 無 | S1 驗收、參數與協議凍結、S2 開迴路模型 | 主控 Agent（Coordinator） | 鎖定 `vehicle_params.json`、`test_protocol.json`、`eval_schema.json`（唯讀後才進入 Wave 1） |
| **Wave 1（3 路平行）** | `Gate P1` 通過 | (1) S3 平衡點與線性化；(2) Simulink 評測台；(3) PyTorch GPU 等價複刻 | **Agent A**：動力學數值分析（MATLAB）<br>**Agent B**：評測與繪圖基建（MATLAB/Simulink）<br>**Agent C**：GPU 複刻與數值對齊（Python/PyTorch） | 各自在獨立子目錄開發；彙合於 `equilibrium_spec.json` 與開迴路誤差 `< 1e-5` 報告 |
| **Wave 2（Tier 1，3 路平行）** | `Gate P2` 通過 | (1) LQR-3D/5D；(2) Linear MPC；(3) IEEE 論文前半部（Sec I–III） | **Agent A**：LQR 實作與調參<br>**Agent B**：Linear MPC 實作與調參<br>**Agent C**：IEEE LaTeX 骨架與 Fig. 1–3 製圖 | A、B 只輸出標準 `eval_schema.json` 結果檔，互不改動共用 Plant；C 根據已凍結之 S1–S3 數據提前產出論文前半 |
| **Wave 3（Tier 2+3，3 路平行）** | **`Gate P3` 通過**（確保基本比較已完成） | (1) NMPC 實作與評測；(2) RTX 5090 PPO 訓練＋消融＋匯出；(3) 四方比較圖表引擎 | **Agent A**：NMPC（MATLAB/CasADi）<br>**Agent B**：GPU RL 訓練與匯出（PyTorch → `.mat`）<br>**Agent C**：跨控制器統計、2D RoA 疊圖與 LaTeX 表格生成 | A 佔用 CPU 跑 NMPC、B 佔用 RTX 5090 GPU 跑 PPO，硬體資源完全零競爭！兩者皆以統一介面掛入 Simulink 跑同一套測試腳本 |
| **Wave 4（收斂）** | `Gate P4 & P5` 通過 | 數據審計、DOC-03 歸納、IEEE 雙欄 Sec IV–VII 完稿 | 主控 Agent ＋ 審稿 Agent（獨立核對數字與宣稱界線） | 所有論文數字可追溯至對應 JSON 與 commit/腳本快照 |

> **多 Agent 防呆鐵則**：任何平行 Agent **不得私自修改** `vehicle_params.json`、`test_protocol.json` 或共用 Plant 方程式；若實驗中發現參數或限制必須調整，必須回到主控 Agent 統一升版固定數值與通訊格式（例如 `v1.0 → v1.1`），記錄於 [DOC-02 決策變更紀錄](03_Methodology_and_Decisions.md)，並重新執行受影響之基準控制器。
