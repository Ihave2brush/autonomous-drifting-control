# 自主穩態甩尾控制：基於非線性 Pacejka 輪胎動力學之模型式與學習式控制策略統一比較研究

> **文件定位**：完整繁體中文正式研究報告（採用「嚴格定義＋白話物理解釋＋實測數據對照」架構，與英文 IEEE 雙欄論文的公式、實驗數據、圖一～圖六與 17 篇實查文獻 100% 一致；最終英文編譯 PDF 暫留本機、稍後發布）<br>
> **作者**：學生姓名（國立臺灣大學機械工程學系）｜ **指導教授**：教授姓名<br>
> **更新日期**：2026-12-01 ｜ **回到總控台**：[00_Dashboard](00_Dashboard.md)

---

## 摘要與研究全局藍圖

將後輪驅動（RWD）乘用車穩定控制於開迴路不穩定之反打甩尾平衡點，是檢驗車輛控制超越輪胎線性抓地極限的經典基準問題；然而既有文獻在車型參數、輪胎模型、致動器限制與測試規則上各自不同，難以客觀比較不同控制方法的真實優劣。

為了建立一套**可追溯、物理自洽且完全公平**的對照基準，本研究依序完成六大步驟：

| 研究階段 | 對應實驗 | 這一步到底在做什麼（白話目標） | 核心交付與驗證結果 |
|---|---|---|---|
| **1. 建好輪胎與車體模型** | Exp 1–2 | 取得官方中型房車輪胎數據，建立精確 3-DOF 後驅車模型與旋轉不變 5D 圓軌誤差，並驗證「踩油門會壓縮側向抓地力而打轉」的真實物理 | Option B 零載荷外推 MF52 擬合；MATLAB／Simulink／PyTorch 三平台等價誤差 $<3\times 10^{-13}$ |
| **2. 確立可行工況與鞍點檢查** | Exp 3 | 在設計控制器前，先找出「真的存在、模型可信、確實不穩定但救得回來」的目標甩尾數據，建立全部後續模擬的可行依據 | 通過 **7 項前置檢查**，揭露反打存在視窗 $a_c/(\mu_r g)\in[0.805, 0.900]$ ，定案名義點 $R^{\ast}=25\thinspace \mathrm{m}, V^{\ast}=15.0\thinspace \mathrm{m/s}$ |
| **3. 鎖定統一考場與評分尺** | 協議凍結 | 把模擬步長、控制頻率、致動器上下限、失敗出局線、救回成功標準與模型組代價函數一次凍結，杜絕「偏袒單一控制器」 | 500 Hz RK4 Plant、50 Hz 控制、四項連續 1.5 s 恢復判準、模型三強共用 $(Q_5, R, P_5, N_p=25)$ |
| **4. 實作四大代表性控制器** | Tier 1–3 | 由簡到繁實作 LQR-5D（線性增益）、Linear MPC（加硬限制）、NMPC（加非線性預測）與 RL-DR-Hist（歷史感知強化學習） | 四種控制典範正交涵蓋 `LQR → LTI-MPC → LTV/NMPC → RL` |
| **5. 全套同場壓測與跨半徑測試** | Exp 4–8 | 從小偏離、大徑向偏軌、169 點 2D 初始擾動（RoA）、中段脈衝、未知濕地失配、前後分軸坑洞一路測到未知彎道半徑 | 揭示名義 RoA 四階層遞增（`16.0% → 34.9% → 76.9% → 86.4%`）與低摩擦排名反轉（RL 唯一於 $\mu=0.85$ 救回、 $\mu=0.70$ 續航） |
| **6. 第三方官方工具箱交叉查帳** | §4.7 Audit | 補齊 MathWorks 官方 Toolbox，把自寫求解器與 `fsolve`、`dlqr`、`quadprog`、`nlmpc` 同條件比對，確認數值沒有偏差 | 169 點 RoA 零差異、精準對齊商業工具箱，且自寫即時求解快達 `10.8×`–`120×` |

**關鍵字**：自主甩尾控制、非線性車輛動力學、Pacejka Magic Formula、平衡點鞍點分析、模型預測控制、強化學習、吸引域（RoA）、路面摩擦失配。

---

## 一、緒論：為什麼要做這件事？

### 1.1 研究背景與動機
一般市售車的電子穩定系統（ESC）核心思想是**「不讓輪胎滑過頭」**：把車輛嚴格限制在輪胎側向力隨側偏角線性上升的安全區內，此時車身偏航動態本身具有被動阻尼，只要鬆手就會自己回穩。

但在緊急閃避、低附著濕滑彎道或極限操駕時，輪胎會跨越側向力峰值進入**後段飽和區**；特別是後輪驅動（RWD）車輛，若此時後輪同時施加較大驅動力，會透過**摩擦圓效應**急劇壓縮後軸可用的側向抓地力，造成車尾迅速甩出（Power Oversteer）甚至失控打轉（Spin-out）[1]–[3]。

**自主穩態反打甩尾（Autonomous Steady-State Countersteer Drifting）**則是反其道而行：刻意把後驅車維持在「後輪已經過飽和、開迴路天生會失控」的平衡點上，同時還要精準沿著固定半徑圓軌道行駛 [4]–[6]。這不只是特技展示，更是檢驗主動安全系統能否在「輪胎失抓極限之外」把車救回來的最高難度基準題。

### 1.2 既有文獻缺口與本研究要回答的三個問題
過去十餘年間，自主甩尾控制已發展出多條研究路線，包括平衡點分析與非線性回授／模型反演控制 [3], [4], [6]、穩態 LQR 穩定化 [5]、切換式甩尾停車策略 [8]、結合人類駕駛資料訓練前饋神經網路與 MPC 的監督式資料驅動方法 [12]，以及無模型強化學習（RL）[10], [11]。另一方面，在工程基準面，將一般受限 MPC／終端穩定性理論 [7] 與即時疊代（RTI-SQP）非線性最佳化架構 [9] 移植並拓展至極限穩態甩尾，並與 LQR [5] 及拓展旋轉不變歷史觀測與摩擦域隨機化之無模型 RL（延伸自 [10], [11]）同台比較，卻長期缺乏統一實驗條件——各篇論文使用的車重、輪胎公式（如簡化 Fiala vs. Pacejka）、轉向／油門上限、路徑座標與成功定義全都不一樣，無法回答工程師最在乎的三個真實問題：

1. **控制架構推進效益**：在模型式控制器**嚴格共用同一套權重與代價函數**下，從「純線性回授（LQR）」→「加入致動器硬約束（LTI-MPC）」→「加入沿軌跡非線性預測（NMPC）」→「改用強化學習（RL-DR-Hist）」，各自能把可救回範圍（2D RoA）和瞬時衝擊能力推進多少？
2. **未知路面摩擦失配的真實機理**：當車上**沒有路面摩擦感測器**、真實路面卻比預期滑 15%–30% 時，為什麼平時最強的模型最佳化控制器會失手？強化學習又要怎麼設計觀測架構才能在不知道 $\mu$ 的情況下自己適應？
3. **實車部署的工程權衡**：如果同時考量「單步運算時間（能不能在 50 Hz 即時跑完）」、「方向盤與油門平順度（會不會操壞轉向馬達）」以及「換不同彎道半徑時能不能直接用」，各控制器分別適合什麼場景？

---

## 二、車輛、輪胎與 5D 路徑模型建置（實驗一～二）

在談控制之前，必須先把「模擬器裡的車子」建得物理合理、來源可追溯，且沒有隱藏的數值外推漏洞。

### 2.1 基準車型與 3-DOF 單軌動力學
- **嚴格定義**：採用平面三自由度（3-DOF）單軌（Bicycle）模型描述一輛 **D-segment 中型後驅房車**（對標 BMW G20 330i RWD 含駕駛與測試儀器之滿載質量 $m = 1{,}750\thinspace \mathrm{kg}$ 、軸距 $L = 2.85\thinspace \mathrm{m}$ 、前後配重 50.9%/49.1%、動態指數 $I_z/(m l_f l_r) = 0.809$ ，並與 MathWorks 預設中型房車及 Stanford P1 試驗車參數交叉核對 [3], [13]）。
  令車體座標系速度與偏航角速度為 $x_3 = [v_x, v_y, r]^\top$ ，合速度 $V = \sqrt{v_x^2 + v_y^2}$ ，質心側滑角 $\beta = \mathrm{atan2}(v_y, v_x)$ ；控制輸入採標準後驅雙輸入 $u = [\delta, F_{x,r}]^\top$（前輪轉向角 $\delta$ 與純正向後軸驅動力 $F_{x,r} \ge 0$ ，前輪被動 $F_{x,f}=0$ 、不含獨立煞車 [4], [5]）：

$$
\dot v_x = r v_y + \frac{1}{m}\left(F_{x,r,\mathrm{eff}} - F_{y,f}\sin\delta\right) \tag{1}
$$

$$
\dot v_y = -r v_x + \frac{1}{m}\left(F_{y,f}\cos\delta + F_{y,r}\right) \tag{2}
$$

$$
\dot{r} = \frac{1}{I_z}\left(l_f F_{y,f}\cos\delta - l_r F_{y,r}\right) \tag{3}
$$

前後輪側偏角採精確四象限反正切計算（避免大側滑角時小角度近似失真）：

$$
\alpha_f = \delta - \mathrm{atan2}(v_y + l_f r, v_x), \qquad \alpha_r = -\mathrm{atan2}(v_y - l_r r, v_x) \tag{4}
$$

- **白話意思與硬體限制**：
  - 狀態 $[v_x, v_y, r]$ 分別代表車頭前進速度、車身橫向滑動速度與車身旋轉角速度（逆時針 CCW 為正）；比起直接用 $[V, \beta, r]$ 寫微分方程，用 $[v_x, v_y, r]$ 在數學上 100% 等價且沒有 $1/V$ 除零奇異點，數值積分與求導更穩。
  - 所有控制器在每個 $50\thinspace \mathrm{Hz}$（ $T_s = 20\thinspace \mathrm{ms}$ ）控制步，都必須遵守完全相同的硬體極限：方向盤前輪轉角 $|\delta|\le 35^\circ$ 、轉向速率 $|\dot{\delta}|\le 90^\circ/\mathrm{s}$ 、後軸推力 $F_{x,r}\in[0, 8{,}500]\thinspace \mathrm{N}$ 、推力變化率 $|\dot F_{x,r}|\le 15\thinspace \mathrm{kN/s}$ 。
  - **模型邊界先講清楚**：3-DOF 單軌模型把左右兩輪合併成等效單輪，因此不包含車寬（輪距）、左右載重轉移，也不包含左右單輪不同摩擦造成的額外偏航力矩 $\Delta M_z$ ；這項邊界會誠實保留至第六章討論。

### 2.2 Option B MF52 輪胎代理模型與含底限摩擦圓（實驗一）
- **嚴格定義**：純側偏參考曲線取自本機 MATLAB R2026a MathWorks Vehicle Dynamics Blockset 官方內建的 **MF52 `235/45R18` 中型乘用車輪胎** [13]（ $V_x = 27.78\thinspace \mathrm{m/s}$ 、零外傾、胎壓 $262\thinspace \mathrm{kPa}$ 、官方有效側偏角域 $|\alpha| \le 0.3239\thinspace \mathrm{rad} = 18.56^\circ$ ）。
  為避免「把單一載荷擬合出的輪胎參數硬外推到不同軸重」的失真，本研究採 **Option B 精確靜載荷擬合**：針對前單輪靜載荷 $F_{z,fw} = 4{,}367.2\thinspace \mathrm{N}$ 與後單輪靜載荷 $F_{z,rw} = 4{,}216.6\thinspace \mathrm{N}$ 分別擬合四係數簡化 Pacejka 模型 $(B_i, C_i, D_{wi}, E_i)$（單輪擬合 RMSE 分別為 `131.38 N` 與 `128.90 N`，原點側偏剛度相對誤差 < 0.25%；且兩輪合成的軸峰值 $2D_{wi}$ 與摩擦圓上限 $\mu_{\mathrm{nom},i}F_{z,i}$ 誤差嚴格為 `0.0 N`）。

  為同時支援「全車濕地失配」與「前後軸分開壓到坑洞／油漬」，定義分軸摩擦倍率 $[\mu_{\mathrm{scale},f}, \mu_{\mathrm{scale},r}]$ 、 $\mu_i = \mu_{\mathrm{scale},i}\mu_{\mathrm{nom},i}$ 、前軸峰值 $D_f = \mu_f F_{z,f}$ 、後軸總抓地圓半徑 $q_r = \mu_r F_{z,r}$ 。Plant 端強制執行物理縱向飽和 $F_{x,r,\mathrm{eff}} = \min(\max(F_{x,r},0), q_r)$ ，並以**含 5% 保護底限之摩擦圓**壓縮後軸可用側向力：

$$
F_{y,r,\mathrm{cap}} = \sqrt{\max\left(q_r^2 - F_{x,r,\mathrm{eff}}^2,\thinspace  (\epsilon_F q_r)^2\right)}, \qquad \epsilon_F = 0.05 \tag{5}
$$

$$
F_{y,i} = \tilde D_i \sin\bigl(C_i \arctan \phi_i\bigr), \qquad \phi_i = B_i\alpha_i - E_i\bigl(B_i\alpha_i - \arctan(B_i\alpha_i)\bigr) \tag{6}
$$

其中 $\tilde D_f = D_f$ 、 $\tilde D_r = F_{y,r,\mathrm{cap}}$ 。

- **白話意思（為什麼這樣設計輪胎）**：
  - **摩擦圓耦合**：一條輪胎的總抓地力就像一個固定預算（半徑 $q_r$ ）。後輪一旦加大油門 $F_{x,r}$ ，拿來抵抗側滑的可用預算 $F_{y,r,\mathrm{cap}} = \sqrt{q_r^2 - F_{x,r}^2}$ 就會立刻縮水，車尾才會甩出去。
  - **為什麼加底限 $\epsilon_F = 0.05$（與精確可微性說明）**：如果 $F_{x,r,\mathrm{eff}}$ 逼近 $q_r$ ，原本 $\sqrt{q_r^2 - F_{x,r,\mathrm{eff}}^2}$ 的導數會趨近 $-\infty$ 而造成數值奇異。加上 5% 硬下界 `max` 後，該函數為**全域連續（ $C^0$ ）之分段平滑函數**（於切換點 $F_{x,r,\mathrm{eff}} = \sqrt{1 - \epsilon_F^2}\thinspace q_r \approx 0.99875\thinspace q_r$ 左右導數由 $-19.975$ 跳變至 $0$ ，非全域 $C^1$ ）；關鍵在於名義乾地（ $\mu_{\mathrm{scale}} = 1.0$ 、 $q_r = 9{,}198.5\thinspace \mathrm{N}$ ）的致動器上限 $F_{x,r} \le 8{,}500\thinspace \mathrm{N}$ 遠低於切換門檻 `9,187.0 N`，因此在整個名義操作箱內嚴格為 $C^\infty$ 無限次可微，保證 S3 局部線性化與名義 NMPC 解析 Jacobian 絕不觸及折角，同時在大角度救車超出 $\pm 18.56^\circ$ 官方域時平滑延伸（模擬器也會如實記錄越域比例）。

#### 表一｜基準 D-segment 中型後驅房車、Option B MF52 235/45R18 輪胎與致動器凍結規格

| 參數項目 | 符號 | 凍結數值 | 單位 |
|---|---|---:|---|
| 整車測試質量 | $m$ | `1,750` | $\mathrm{kg}$ |
| 偏航轉動慣量 | $I_z$ | `2,875` | $\mathrm{kg\cdot m^2}$ |
| 質心至前軸 / 後軸距 | $l_f / l_r$ | `1.40 / 1.45` | $\mathrm{m}$ |
| 軸距（ $l_f + l_r$ ） | $L$ | `2.85` | $\mathrm{m}$ |
| 前軸 / 後軸靜載荷 | $F_{z,f} / F_{z,r}$ | `8,734.3 / 8,433.2` | $\mathrm{N}$ |
| 前輪 Pacejka（ $F_{z,fw}=4{,}367.2\thinspace \mathrm{N}$ ） | $B_f, C_f$ | `14.3406, 1.4640` | $\mathrm{rad^{-1}}$, — |
| 前輪峰值力 / 形狀因子 | $D_{wf}, E_f$ | `4,744.72, -1.6608` | $\mathrm{N}$, — |
| 前輪名義摩擦 / 單輪側偏剛度 | $\mu_{\mathrm{nom},f}, C_{\alpha,f}$ | `1.0865, 99.61` | —, $\mathrm{kN/rad}$ |
| 後輪 Pacejka（ $F_{z,rw}=4{,}216.6\thinspace \mathrm{N}$ ） | $B_r, C_r$ | `14.4693, 1.4640` | $\mathrm{rad^{-1}}$, — |
| 後輪峰值力 / 形狀因子 | $D_{wr}, E_r$ | `4,599.24, -1.5853` | $\mathrm{N}$, — |
| 後輪名義摩擦 / 單輪側偏剛度 | $\mu_{\mathrm{nom},r}, C_{\alpha,r}$ | `1.0908, 97.43` | —, $\mathrm{kN/rad}$ |
| MF52 官方驗證側偏角域 | $\lvert\alpha\rvert_{\max}$ | `18.56` | $\mathrm{deg}$ |
| 摩擦圓保護底限比例 | $\epsilon_F$ | `0.05` | — |
| 前輪轉角幅值限制 | $\delta_{\min}, \delta_{\max}$ | `±35` | $\mathrm{deg}$ |
| 前輪轉向速率限制 | $\lvert\dot{\delta}\rvert_{\max}$ | `90` | $\mathrm{deg/s}$ |
| 後軸驅動力幅值限制 | $F_{x,r}$ | `[0, 8,500]` | $\mathrm{N}$ |
| 後軸驅動力變化率限制 | $\lvert\dot F_{x,r}\rvert_{\max}$ | `15.0` | $\mathrm{kN/s}$ |

![圖一：MF52 235/45R18 輪胎純側偏與含底限摩擦圓](figures/fig1_tire.png)
> 圖一｜Option B MF52 235/45R18 輪胎代理模型驗證：(a) 單輪純側偏力對照官方 MF52 曲線與 $\pm 18.56^\circ$ 有效域；(b) 後軸含底限摩擦圓在各後輪驅動力使用率下對可用側向力的壓縮效應。

### 2.3 旋轉不變 5D 極座標路徑誤差運動學
- **為什麼需要這兩維（白話動機）**：
  - 如果控制器只看車身 3D 狀態 $[v_x, v_y, r]$ ，它只知道「車有沒有保持正確側滑角度與轉速」，完全不知道「車子相對於地上圓心在哪裡」；一旦受風吹或路面干擾偏離 3 公尺，它會在偏移後的新圓心繼續漂亮地繞圈，永遠不會回到目標圓。
  - 反之，如果直接把世界座標 $(X, Y, \psi)$ 餵給控制器，因為車子沿著圓周繞行時 $(X, Y, \psi)$ 每一瞬間都在變，既沒辦法在單一平衡點線性化，更會讓強化學習策略「死背特定位置的座標」——這是我們前導縮尺車實驗踩過的大坑（導致換彎道半徑完全失敗）。
- **嚴格定義**：對原點為圓心、半徑 $R^{\ast}$ 的逆時針目標圓，令極座標半徑 $\rho = \sqrt{X^2+Y^2}$ 、方位角 $\theta = \mathrm{atan2}(Y, X)$ 、切線方向 $\chi_{\mathrm{tan}} = \theta + \pi/2$ 。定義：
  - **徑向誤差** $e_r = \rho - R^{\ast}$（ $e_r > 0$ 表示車子偏到圓外）
  - **速度航跡角誤差** $e_{\chi} = \mathrm{wrap}(\psi + \beta - \chi_{\mathrm{tan}})$（車子實際前進方向與圓切線的夾角）

  經精確幾何投影，可消去方位角 $\theta$ ，得到完全與「車在圓上哪個鐘點方位」無關的旋轉不變方程：

$$
\dot e_r = -V \sin(e_\chi) \tag{7}
$$

$$
\dot e_\chi = r + \dot{\beta} - \frac{V\cos(e_\chi)}{R^{\ast} + e_r}, \qquad \dot{\beta} = \frac{v_x\dot v_y - v_y\dot v_x}{v_x^2 + v_y^2} \tag{8}
$$

- **設計巧思（白話）**：刻意用「速度方向誤差 $e_\chi$ 」而不是「車頭朝向誤差 $\psi - \chi_{\mathrm{tan}}$ 」，好處是無論車身甩尾側滑角 $\beta^{\ast}$ 是 $-10^\circ$ 還是 $-20^\circ$ ，只要車子沿著圓周穩定貼線，路徑誤差平衡點永遠乾淨地落在 $(e_r^{\ast}, e_{\chi}^{\ast}) = (0, 0)$ 。合併式 (1)–(3) 與 (7)–(8)，就構成全研究共用的 5 維狀態 $x_5 = [v_x, v_y, r, e_r, e_{\chi}]^\top$ ，以及固定常數平衡點 $x_5^{\ast} = [v_x^{\ast}, v_y^{\ast}, r^{\ast}, 0, 0]^\top$ 。

### 2.4 實驗二：開迴路物理現象與數值收斂驗證
- **目的（白話）**：在還沒加任何控制器之前，先關掉控制、固定方向盤 $+8^\circ$（初速 $V_0 = 12.0\thinspace \mathrm{m/s}$ ，跑 $10\thinspace \mathrm{s}$ ），逐步加大後軸油門比例 $F_{x,r}/(\mu_r F_{z,r}) \in \lbrace 0.10, 0.40, 0.70, 0.90\rbrace$ ，檢查這台虛擬車是不是真的表現出「小油門穩穩過彎、大油門後輪失抓打轉」的真實後驅物理。
- **實測結果**：
  - `0.10`（`919.8 N`）：穩定過彎（峰值 $|\beta| = 2.24^\circ$ ）。
  - `0.40`（`3,679.4 N`）→ `0.70`（`6,438.9 N`）→ `0.90`（`8,278.6 N`）：後軸可用側向力依序從 `9,152 N` 壓縮至 `8,431`、`6,569`、`4,010 N`，分別在 $t = 3.58\thinspace \mathrm{s}$ 、 $1.69\thinspace \mathrm{s}$ 、 $1.17\thinspace \mathrm{s}$ 爆發劇烈 Power Oversteer 衝破 $|\beta| \ge 70^\circ$ 打轉。
- **數值精度查核**：積分步長砍四倍（`dt = 2 ms` vs. `0.5 ms`）最大 8D 狀態誤差僅 `2.17e-8`；5D 極座標 ODE 與 8D 全域座標反推誤差僅 `1.20e-10 m`；Simulink（`drift_eval_harness.slx`）對 MATLAB 8D 誤差 `2.49e-13`；GPU 端 PyTorch `float64`（RTX 5090，4,096 環境，`332,437 ctrl steps/s`）對 MATLAB 誤差 `2.31e-13`，確認三個平台跑的是同一台物理車。

---

## 三、實驗三：目標工況確立、鞍點分析與「7 項前置可行依據」

在開始設計控制器、跑後面全部模擬之前，我們必須先做一件極關鍵的事：**確認後續模擬要追的目標數據究竟是多少，並為這個目標建立嚴格的可行依據**。

這一步不是形式主義——實際上我們一開始原本打算沿用直覺設定「乾地 $R^{\ast}=25\thinspace \mathrm{m}, V^{\ast}=12.0\thinspace \mathrm{m/s}$ 」，結果一跑實驗三就證明**這個條件下根本不存在反打甩尾平衡點**；也正是靠這套前置檢查，我們才科學地把後續全部模擬的基準點定案在 **$R^{\ast} = 25.0\thinspace \mathrm{m}$ 、 $V^{\ast} = 15.0\thinspace \mathrm{m/s}$**（ $r^{\ast} = 0.600\thinspace \mathrm{rad/s}$ 、 $a_c = 9.00\thinspace \mathrm{m/s}^2 = 0.917g$ ）。

### 3.1 我們怎麼檢查它是不是鞍點？（不是二次式，而是 Jacobian 特徵值）
工程上很容易把兩種「鞍點（saddle point）」混為一談，這裡明確區分：

- **微積分／最佳化的鞍點（用二次式 Hessian）**：對象是一個純量函數 $J(x)$（例如能量面），看二階導數 Hessian 矩陣構成的二次式 $\frac{1}{2}\Delta x^\top H \Delta x$ 是否正負交錯。
- **動態系統的鞍點（本研究用的方法：一階 Jacobian 特徵值）**：車輛動力學是微分方程向量場 $\dot{x} = f(x, u)$ ，不是純量函數。我們的檢查方法是對平衡點 $(x^{\ast}, u^{\ast})$ 做**一階泰勒線性化**（以 Symbolic Math Toolbox 求精確解析偏導，見 `models/linearize_vehicle.m`）：

$$
\Delta \dot{x} \approx A\thinspace \Delta x + B\thinspace \Delta u, \qquad A = \left.\frac{\partial f}{\partial x}\right|_{(x^{\ast}, u^{\ast})}
$$

  再計算狀態矩陣 $A$ 的**特徵值 $\lambda(A)$**（Lyapunov 第一方法）：
  - 若全部 $\mathrm{Re}(\lambda) < 0$ → 所有方向誤差自動衰減，為**開迴路局部穩定點**。
  - 若**同時存在 $\mathrm{Re}(\lambda) < 0$ 與 $\mathrm{Re}(\lambda) > 0$** → 某些方向往內收斂、另一些方向往外加速發散，即為動態系統中的**雙曲鞍點（hyperbolic saddle point）**。

在名義工況（ $R^{\ast}=25.0\thinspace \mathrm{m}, V^{\ast}=15.0\thinspace \mathrm{m/s}, \mu_{\mathrm{scale}}=1.0$, CCW）下，系統同時存在兩條共存分支，對照如下：

| 平衡點類型 | 平衡姿態與輸入 $(\beta^{\ast}, \delta^{\ast}, F_{x,r}^{\ast})$ | 連續 3D 特徵值 $\lambda(A_3)\ [\mathrm{s^{-1}}]$ | 離散 3D 極點 $\lambda(A_{d,3})$ ($T_s=20\thinspace \mathrm{ms}$) | 穩定性判定 |
|---|---|---|---|---|
| 正常過彎分支 | `+0.609°`, `+6.566°`, `755.0 N` (`8.2%`) | `-0.1591`, `-7.6622`, `-8.2157` | `0.9968`, `0.8579`, `0.8485` | 全負實部（ $\lvert\lambda_d\rvert<1$ ），**開迴路穩定** |
| **反打甩尾分支** | **`-12.416°`, `-6.602°`, `2,480.7 N` (`27.0%`)** | **`-12.6089`, `+0.0507`, `+4.2644`** | **`0.7771`, `1.0010`, `1.0890`** | **雙曲鞍點不穩定**（1 穩定模態 ＋ 2 不穩定模態） |

此外，在 5D 擴增系統 $A_5$ 中，除了上述 3 個 3D 鞍點特徵值外，極座標路徑區塊會精確多出一對**純虛數中性特徵值** $\pm 0.6000i\thinspace \mathrm{s^{-1}} = \pm i(V^{\ast}/R^{\ast})$ ——這從數學上直接預言了「只穩住 3D 姿態時，圓周偏離既不發散也不收斂，會永久停留在平移後的新圓心」。

### 3.2 確認為鞍點不穩定後，就能直接說「對控制器要求高」嗎？
嚴謹的論述應分為**兩層**，邏輯更紮實：

1. **鞍點不穩定直接證成的事**：開迴路不可能自然維持甩尾，**必須使用高頻率、低延遲的閉迴路回授控制**。主導正特徵值 $\lambda_u = +4.264\thinspace \mathrm{s^{-1}}$ 代表發散時間常數僅 $\tau = 1/\lambda_u \approx 0.234\thinspace \mathrm{s}$ ——也就是說，不控制時誤差每 **$0.16\thinspace \mathrm{s}$ 就會翻倍**（在 50 Hz 下每一步 20 ms 放大 8.9%），往一邊偏會迅速打轉（Spin-out），往另一邊偏會甩尾熄火掉回正常抓地過彎（Drift Knockout）。
2. **真正讓問題「不只要求閉迴路，更要求進階非線性／學習控制器」的深層原因**：其實如果只在平衡點極小鄰域內，最簡單的線性 **LQR-5D** 就足以鎮定這個鞍點（Exp 4A 精度達 `4.7 mm`）。真正把各類控制器拉開巨大差距的，是**鞍點不穩定疊加了另外三個物理難點**：
   - **後輪峰值後強烈非線性 ＋ 致動器硬限制**：大擾動下輪胎斜率反轉且方向盤／推力撞到上下限與速率天花板，平衡點線性化立刻失效（造成 Exp 5A 中 LQR 僅 `16%`、NMPC 達 `86.4%`）；
   - **5D 路徑耦合**：控制器須同時馴服快速發散的姿態與中性漂移的圓周位置；
   - **極窄的平衡存在視窗**：路面摩擦稍微下降，原本的平衡點就會劇烈移動甚至消失。

### 3.3 建立後續模擬可行依據的「7 項完整檢查條件」
在啟動任何控制器模擬前，我們為標稱工況設定了 7 道程式化驗收條件（全數通過並納入 `tests/test_equilibrium.m` 6/6 自動測試）：

| 檢查條件 | 嚴格數學／程式定義 | 白話意思（這關在確認什麼） | 實測結果與判定 |
|---|---|---|---|
| **條件 1：穩態平衡殘差** | 固定 $V^{\ast}, R^{\ast}$ ，解出 $(\beta^{\ast}, \delta^{\ast}, F_{x,r}^{\ast})$ 使 $\lVert\dot x_3\rVert_{\infty} < 10^{-8}$ ；且非線性 Plant 開迴路跑 $0.5\thinspace \mathrm{s}$ 漂移 $< 10^{-9}$ | 放進真實模擬器後受力與力矩真的完全抵銷，不會自己飄走 | 殘差 `3.16e-15`；開迴路 $0.5\thinspace \mathrm{s}$ 漂移 `< 1e-9`（**通過**） |
| **條件 2：反打型態與鞍結分岔存在視窗** | CCW 下滿足 $\beta^{\ast} < -2^\circ$（大側滑）、 $\delta^{\ast} < 0$（反打），且經 $(V, R, \mu)$ 掃描位於存在視窗 $a_c/(\mu_r g)\in[0.805, 0.900]$ 內部 | 確認找到的是「真反打甩尾」而非普通過彎，且不在快消失的懸崖邊緣（乾地 $R=25\thinspace \mathrm{m}$ 僅 $V\in[14.70, 15.55]\thinspace \mathrm{m/s}$ 有解，故排除 $12\thinspace \mathrm{m/s}$ ） | $\beta^{\ast}=-12.42^\circ, \delta^{\ast}=-6.60^\circ, a_c/(\mu_r g)=0.841$ 居中（**通過**） |
| **條件 3：致動器控制餘裕** | $\lvert\delta^{\ast}\rvert \le 35^\circ$ 且 $0 \le F_{x,r}^{\ast} \le \min(8{,}500\thinspace \mathrm{N}, 0.90\thinspace \mu_r F_{z,r})$ | 光維持平衡不能就把方向盤打死或油門踩滿，否則一受干擾就無空間救車 | $\lvert\delta^{\ast}\rvert=6.60^\circ$ ； $F_{x,r}^{\ast}$ 僅佔抓地極限 `27.0%`（**通過**） |
| **條件 4：輪胎側偏角落於官方有效域** | $\lvert\alpha_f^{\ast}\rvert \le 18.56^\circ$ 且 $\lvert\alpha_r^{\ast}\rvert \le 18.56^\circ$（ $0.3239\thinspace \mathrm{rad}$ ） | 確認目標狀態處於官方 MF52 輪胎驗證範圍內，不拿不可信外推當基準 | $\alpha_f^{\ast}=+2.65^\circ, \alpha_r^{\ast}=+15.62^\circ$（保有 `2.94°` 餘裕； $R=20, 30\thinspace \mathrm{m}$ 亦全合格，**通過**） |
| **條件 5：開迴路鞍點不穩定與非線性發散實測** | $\max\thinspace\mathrm{Re}(\lambda(A_3)) > 0.5\thinspace \mathrm{s^{-1}}$ 、 $\max\lvert\lambda(A_{d,3})\rvert>1$ ；非線性 Plant 沿主導不穩定特徵向量加 $10^{-4}$ 微擾跑 $0.4\thinspace \mathrm{s}$ ，實測發散與 $e^{\lambda_u T}$ 誤差 < 5% | 雙重確認（線性數學＋非線性實跑）它真的是放手即失控的鞍點，而對照組正常過彎則穩定 | $\lambda_u = +4.264\thinspace \mathrm{s^{-1}}$（離散 `1.089`）；實測發散倍率吻合 $e^{\lambda_u T} \approx 5.5\times$（**通過**） |
| **條件 6：3D 與 5D 完全能控性** | 連續與離散時間之 3D、5D 能控性矩陣（含致動器縮放）皆滿秩： $\mathrm{rank}(\mathcal{C}_3)=3, \mathrm{rank}(\mathcal{C}_5)=5$ | 雖然開迴路會失控，但靠「方向盤＋後軸推力」兩個輸入，所有姿態與圓軌誤差都推得動、**理論上確定救得回來**；並由條件數（`1.46e4`）掌握縮放需求 | 連續／離散 3D (`3/3`)、5D (`5/5`) 全部滿秩（**通過**） |
| **條件 7：線性化、離散化與求解器精度** | 解析 Jacobian vs. 雙步長有限差分差 $<10^{-7}$ ；5D 幾何區塊誤差 $<10^{-12}$ ；ZOH 離散對照 100 子步 RK4 $<10^{-12}$ ；CW/CCW 鏡像對稱與官方 `fsolve` 交叉一致 | 確認交給後續 LQR / Linear MPC / NMPC 的基準點與 $(A_d, B_d)$ 矩陣沒有公式錯誤或數值偏差 | Jacobian 誤差 `2.035e-8`；`fsolve` 狀態差 `1.06e-12`（**通過**） |

> **一句話串聯這 7 關**：依序確認「**解存不存在（條件 1–2）→ 物理與輪胎合不合理（條件 3–4）→ 是不是真會失控需要控制（條件 5）→ 靠現有輸入救不救得回來（條件 6）→ 算給控制器的數學矩陣準不準（條件 7）**」。七關全過後，才凍結成後續實驗四～八的唯一基準！

![圖二：5D 極座標幾何、平衡點鞍結分岔與開迴路特徵值](figures/fig2_equilibrium.png)
> 圖二｜穩態甩尾平衡點與分岔分析（Exp 3）：(a) 5D 旋轉不變極座標幾何定義；(b) 反打甩尾平衡點存在視窗 $a_c/(\mu_r g)\in[0.805, 0.900]$ ；(c) 正常過彎穩定極點與甩尾不穩定鞍點之 3D 開迴路特徵值分布。

---

## 四、統一評測規格與四大控制策略設計

### 4.1 統一考場規則（所有模擬成功／失敗的明確定義）
為了杜絕「不同控制器用不同及格標準」的偏頗，所有閉迴路模擬（Exp 4A–8）均在 `eval/run_closed_loop_sim.m` 與 Simulink `drift_eval_harness.slx` 上套用完全相同的凍結規則（`config/test_protocol.json`）：

- **模擬與控制節拍**：物理積分 `500 Hz`（RK4，`dt = 2 ms`）；控制器更新 `50 Hz`（`Ts = 20 ms`，零階保持 ZOH，每控制步走 10 步物理積分）；單回合總長 `20.0 s`（`1,000` 控制步），穩態 RMSE 統計區間為 $t \in [5.0, 20.0]\thinspace \mathrm{s}$ 。
- **三項「立刻判敗出局（強制終止）」紅線**（觸發任一條即中止並判失敗）：
  1. **打轉失控（Spin-out）**： $|\beta| > 70^\circ$
  2. **衝出賽道外牆／內圈**： $|e_r| > 6.0\thinspace \mathrm{m}$（即偏離出 $R \in [19, 31]\thinspace \mathrm{m}$ 範圍）
  3. **失速停滯**： $v_x < 2.0\thinspace \mathrm{m/s}$
- **四項「救回成功（Recovery）」嚴格判準**：
  - 擾動後必須回到容差帶內，並且**連續維持至少 $1.5\thinspace \mathrm{s}$ 完全不越界**，四項指標同時滿足：

$$
|e_\beta| \le 2.0^\circ,\qquad |e_r| \le 0.50\thinspace \mathrm{m},\qquad |e_\chi| \le 3.0^\circ,\qquad |r - r^{\ast}| \le 0.08\thinspace \mathrm{rad/s}
$$

  - 進入這段連續合格視窗的起始時刻，定義為恢復整定時間 $T_{\mathrm{rec}}$ 。沒觸發紅線但也沒在 20 秒內穩回容差帶者，誠實歸類為 `not_settled`（存活但未整定），不計入成功。

### 4.2 模型式三強共用之凍結代價函數
為確保 **LQR-5D、Linear MPC、NMPC** 三組模型控制器的差距「純粹來自控制架構本身，而不是誰調參比較久」，三者嚴格共享同一套凍結 Bryson 尺度化二次型代價（預測時域 $N_p = 25$ 步 $= 0.50\thinspace \mathrm{s}$ ）：

$$
J = \sum_{k=0}^{N_p-1} \left(\Delta x_k^\top Q_5 \Delta x_k + \Delta u_k^\top R \Delta u_k\right) + \Delta x_{N_p}^\top P_5 \Delta x_{N_p} \tag{9}
$$

- **參數與白話理由**：
  - $Q_5 = \mathrm{diag}(1, 2, 25, 1, 40)$ 、 $R = \mathrm{diag}(5, 5\times 10^{-8})$ ：因為後軸推力單位是數千牛頓、轉角是弧度（量級差 $10^4$ 倍），必須依物理尺度正規化（Bryson Scaling），否則數值優化會完全被推力項淹沒。
  - 終端權重 $P_5$ 取名義甩尾平衡點的**離散代數 Riccati 方程（DARE）解**：如此可確保 Linear MPC 在「未觸及硬約束」時與無限時域 LQR-5D 數學上完全等價，方便精準隔離出「顯式約束」的純貢獻。
  - 刻意不在模型組加入 Cost Blending（姿態／路徑切換混權）或額外變化率懲罰 $R_{\dot u}$ ，讓三組模型式架構在最純粹的條件下正面對決。

### 4.3 四大代表性控制器設計原理（由淺入深）

1. **Tier 1A｜LQR-3D（對照組）與 LQR-5D（線性固定增益基準）**
   - **怎麼算**：以自寫結構保持倍增法（SDA）解離散 Riccati 方程（相對殘差 `1.06e-15`，閉迴路最大極點模長 `0.987 < 1`），線上只需做一次矩陣乘法 $u_k = u^{\ast} - K\Delta x_k$ ，輸出超出上限時由 Plant 端直接裁切。
   - **白話定位**：最輕量（`0.0015 ms`/步）的線性基準。**LQR-3D** 只看車身姿態，用來對照證明「缺路徑回授一定會圓心漂移」；**LQR-5D** 則展示「純靠平衡點切線近似、不曉得方向盤與油門有上限」能撐到哪裡。

2. **Tier 1B｜Linear MPC（LTI-MPC：將一般受限 MPC 理論 [7] 拓展至穩態甩尾）**
   - **怎麼算**：依受限線性 MPC 與離散 Riccati 終端穩定性理論 [7]，沿用平衡點固定線性化矩陣 $(A_{d,5}, B_{d,5})$ 與終端權重 $P_5$ 往未來預測 25 步（0.5 s），同時把方向盤與推力的幅值上限（ $|\delta|\le 35^\circ, F_{x,r}\in[0, 8500]\thinspace \mathrm{N}$ ）和單步速率上限（ $|\Delta\delta|\le 1.8^\circ, |\Delta F_{x,r}|\le 300\thinspace \mathrm{N}$ ）**顯式寫進凸二次規劃（QP）約束**，以自寫 ADMM 熱啟動 [14]＋Mehrotra 內點法（`solve_qp_base.m`）即時求解。
   - **白話定位**：它和 LQR-5D 腦中用的是同一個線性模型，唯一差別是「**提早知道手腳會撞牆，會預先協調轉向與油門分配**」，因此能乾淨地量化出「顯式約束處理」到底值多少分。

3. **Tier 2｜NMPC（Adaptive RTI-SQP：沿軌跡非線性預測）**
   - **怎麼算**：先用離線 Symbolic Math Toolbox 把 5D 非線性動力學與 4-substep 精確變分 RK4 導數編譯成純數值函式（線上完全零符號呼叫）。每一步圍繞上一步平移的熱啟動軌跡執行**自適應即時迭代 SQP（Adaptive RTI-SQP）**[9]：
     - 小中誤差（縮放誤差 $< 0.5$ ）：只做 **1 次沿軌跡線性化＋單次 QP**（數學上嚴格等價於軌跡型 **LTV-MPC**）；
     - 大擾動（縮放誤差 $\ge 2.0$ ）：自動擴展至最多 **4 輪 Levenberg-Marquardt 阻尼 Gauss-Newton SQP**（搭配 Jacobi 等距條件數保護與精確非線性回溯線搜尋）。
   - **白話定位**：不像 Linear MPC 只死記平衡點附近的直線斜率，NMPC 真正懂「輪胎大側滑後力道會飽和、油門踩太重會擠掉側向抓地力」，並把 LTV-MPC 到完整 NMPC 的能力收斂進同一個可 50 Hz 即時跑完的求解器中。

4. **Tier 3｜RL-DR-Hist（歷史觀測堆疊＋域隨機化 PPO）**
   - **怎麼設計（直接吸收前導縮尺車 RL 踩坑經驗）**：我們在前導 MuSHR 縮尺車實驗發現，無界高斯動作會導致 `99.9%` 油門死頂飽和、輸入世界座標會讓策略無法換半徑。因此本研究 PPO [15] 強制導入五項結構設計：
     1. **旋轉不變 9D 觀測＋ $K_{\mathrm{hist}}=6$ 歷史堆疊（54D）**：每幀只輸入正規化平衡點誤差與上一步動作（完全不給世界座標），把過去 `0.12 s`（6 步）疊起來，讓神經網路能從「我剛打了這麼多盤，車子卻滑成這樣」**隱式反推出現在路面有多滑**。
     2. **有界平滑增量動作**：2 層 128 維 `tanh` MLP 輸出 $a_t\in[-1,1]^2$ ，直接對應到每步合法的速率與幅值增量內，物理上杜絕爆表。
     3. **姿態與貼圓門控三層正值獎勵**：結合寬域救車、中域貼圓與極細鎖點三層嚴格正值 Laplace-Gaussian 核函數（避免提早撞牆止損或逃回正常抓地分支），並明確加上二階平滑懲罰 $p_{\mathrm{smooth}} = 0.015\lVert a_t\rVert^2 + 0.030\lVert a_t-a_{t-1}\rVert^2$ 。
     4. **非對稱特權 Critic 與全場景域隨機化**：在 RTX 5090 開啟 4,096 並行環境訓練（每種子 `19.66M` 步、3 種子、約 `230 s/seed`），訓練時 Critic 可偷看真實 $[\mu_f, \mu_r]$ 加速學習 [16]，而部署用的 Actor 則全程盲測，並歷經常數摩擦 $\mu\in[0.65, 1.20]$ 、中途斑塊、分軸坑洞、寬域 RoA 初值與脈衝隨機化 [17]。
     5. **嚴格互斥驗證選模、三組消融對照與無依賴匯出**：為避免任何測試集洩漏（selection bias），訓練期早停與跨種子選模**全程僅在 161 點離網格獨立驗證集**（12×12 錯位網格中心與互斥摩擦／脈衝／坑洞參數，與 Exp 4A–6C 及 Exp 8 零重疊）進行；所有 Exp 4A–6C 與 Exp 8 數據皆為選模凍結後之單盲評測。同步訓練 `RL-Base`（固定 $\mu, K=1$ ）、`RL-DR`（隨機 $\mu, K=1$ ）、`RL-DR-Hist`（隨機 $\mu, K=6$ ），以純 Python Level-5 `.mat` 匯出至純 MATLAB/Simulink 跑確定性推論（PyTorch↔MATLAB 動作差 `4.55e-13`，Simulink 8D 閉迴路差 `6.66e-16`）。

---

## 五、完整實驗結果與深度機理解析（Exp 4A–8 ＋ §4.7 官方審計）

所有 CPU 耗時皆於同一台 **AMD Ryzen 9 9950X（MATLAB R2026a）** 實測。四大 5D 主力控制器在九大類指標上的完整數據彙整於表二：

#### 表二｜四大 5D 甩尾控制器於統一評測規格下之九大類指標總對照（R* = 25 m, V* = 15.0 m/s, Ts = 20 ms）

| 類別 | 評估指標 | LQR-5D | Linear MPC | NMPC | RL-DR-Hist |
|---|---|---:|---:|---:|---:|
| **1. Exp 4A（標稱小偏離）** | 最大穩態 $e_r$ RMSE [m] | `0.0047` | `0.0047` | `0.0048` | `0.2183` |
| | 最大穩態 $e_\beta$ RMSE [deg] | `0.0012` | `0.0012` | `0.0012` | `0.1283` |
| | 最大穩態 $r$ RMSE [rad/s] | `0.0002` | `0.0002` | `0.0002` | `0.0029` |
| **2. Exp 4B（ $e_{r,0}=\pm 3\thinspace \mathrm{m}$ ）** | $T_{\mathrm{rec}}$（`+3 / -3 m`）[s] | `2.74 / 3.46` | `2.74 / 2.38` | `2.70 / 2.40` | `5.18 / 2.56` |
| | 穩態 $e_r$ RMSE（`+3 / -3 m`）[m] | `0.0283 / 0.0279` | `0.0282 / 0.0248` | `0.0226 / 0.0200` | `0.2157 / 0.1983` |
| **3. Exp 5A（169 點 2D RoA）** | 成功恢復點數（恢復率） | `27/169 (16.0%)` | `59/169 (34.9%)` | **`146/169 (86.4%)`** | `130/169 (76.9%)` |
| | 存活點數 / 梯形面積 [/144 deg·rad/s] | `130 / 22.75` | `135 / 50.25` | `146` / **`126.50`** | `130 / 115.00` |
| **4. Exp 5B（中段脈衝）** | B1 加劇自旋： $T_{\mathrm{rec}}$ [s] / Max $\lvert e_r\rvert$ [m] | `5.96 / 5.56` | `5.20 / 4.84` | **`4.58`** / `4.03` | `6.56` / **`3.30`** |
| | B2 打散側滑： $T_{\mathrm{rec}}$ [s] / Max $\lvert e_r\rvert$ [m] | `8.30 / 5.98` | `5.42 / 2.02` | **`1.74 / 0.99`** | `8.48 / 3.41` |
| **5. Exp 6A（常數 $\mu$ 失配）** | $\mu=0.70\mu_{\mathrm{nom}}$ ：穩態 $e_r$ RMSE [m] | `3.340` | `3.563` | 越界退出 (`t=3.2 s`) | **`1.020`** |
| | $\mu=0.85\mu_{\mathrm{nom}}$ ：穩態 $e_r$ RMSE [m] | `1.501` | `1.501` | `1.798` | **`0.058（主力四組唯一恢復）`** |
| | $\mu=1.15\mu_{\mathrm{nom}}$ ：穩態 $e_r$ RMSE [m] | `1.317` | `1.317` | `1.273` | **`0.960`** |
| **6. Exp 6B/6C（短時掉抓）** | 6B 全車低 $\mu$ 斑塊： $T_{\mathrm{rec}}$ / Max $\lvert e_r\rvert$ | `5.08 / 3.39` | **`5.06 / 3.37`** | `5.24 / 3.56` | `7.04 / 3.40` |
| | 6C-1 分時坑洞： $T_{\mathrm{rec}}$ / Max $\lvert e_\beta\rvert$ [°] | **`2.50 / 1.29`** | `2.68 / 1.64` | `3.28 / 4.49` | `5.20 / 2.72` |
| | 6C-2 純後軸降 $\mu$ ： $T_{\mathrm{rec}}$ / Max $\lvert e_r\rvert$ | `3.02 / 1.17` | `3.00 / 1.16` | **`2.92`** / `1.19` | `5.04` / **`1.02`** |
| **7. 控制平穩性** | 4B (+3 m) $\dot{\delta}$ RMS [°/s] / $\dot F_{x,r}$ [kN/s] | `3.93 / 2.15` | **`0.71`** / `2.05` | `31.01 / 3.39` | `1.07` / **`1.77`** |
| | 5B-B1 $\dot{\delta}$ RMS [°/s] / $\dot F_{x,r}$ [kN/s] | `24.41 / 3.02` | `20.20` / **`2.89`** | `31.20 / 4.27` | **`13.06`** / `3.01` |
| **8. 飽和與可行性** | 17 工況平均 $\delta$ / $F_{x,r}$ 飽和率 [%] | `1.20 / 3.06` | `0.05 / 2.86` | `0.09` / **`0.08`** | **`0.00`** / `3.43` |
| | 求解無解步數 / 超時 $>T_s$ 比例 | `0 / 0.0000%` | `0 / 0.0000%` | `0 / 0.0006%` | `0 / 0.0000%` |
| **9. 計算成本** | CPU 單步 Mean / P95 / Max [ms] | **`0.0015 / 0.0020 / 0.190`** | `0.321 / 0.678 / 4.202` | `1.911 / 4.406 / 51.76` | `0.0072 / 0.0080 / 0.087` |
| | 離線訓練成本（RTX 5090） | 無 | 無 | 無（離線符號生成） | `19.66M` 步 (`230 s/seed`) |

### 5.1 Exp 4A & 4B：小偏離追蹤與大圓軌偏離修正
- **測什麼（白話）**：Exp 4A 給輕微初始偏離（ $\Delta\beta_0=\pm 3^\circ, e_{r,0}=\pm 0.5\thinspace \mathrm{m}$ ）看誰最準；Exp 4B 直接把車丟到圓外 `+3 m` 或圓內 `-3 m`，檢驗「車子偏離目標圓時能不能拉回來」。
- **關鍵結論**（見圖三、圖四）：
  1. **LQR-3D 永久偏軌證實 5D 必要性**：在 Exp 4B 中，只控姿態的 LQR-3D 雖然側滑角誤差 `0.000°`，卻在平移後的新圓上永遠繞圈（終值仍偏 `+2.58 / -2.47 m`）；反觀四組 5D 控制器全數平順拉回 $R^{\ast}=25.0\thinspace \mathrm{m}$ 。
  2. **無約束區等價性驗證**：Exp 4A 中，LQR-5D 與 Linear MPC 數據完全一致（`0.0047 m`），證實 DARE 終端權重設定正確；三組模型式控制器均達次公分精度（`4.7–4.8 mm`），NMPC 在 4B 精度最緊（`0.020–0.023 m`）。
  3. **RL 的合理殘差換平順度**：`RL-DR-Hist` 存在預期中的微幅穩態偏移（`0.20–0.22 m`、`0.11°–0.17°`，遠優於 `0.50 m / 2.0°` 協議門檻），同時展現全場最柔和的油門控制。

![圖三：Exp 4B 徑向偏離修正（LQR-3D vs 5D）](figures/fig3_circle_correction.png)
> 圖三｜Exp 4B 徑向偏離修正（ $e_{r,0}=\pm 3.0\thinspace \mathrm{m}$ ）：LQR-3D 維持姿態卻永久偏離目標圓，5D 極座標回授則精準回歸 $R^{\ast}=25\thinspace \mathrm{m}$ 。

![圖四：全四控制器時域波形對比（Exp 4B & 5B-B1）](figures/fig4_all_waveforms.png)
> 圖四｜四組 5D 控制器時域波形對比（ $\beta, r, e_r, \delta, F_{x,r}$ ）：左欄為 Exp 4B 外偏 `+3.0 m` 回歸，右欄為 Exp 5B-B1 中段加劇自旋脈衝。

### 5.2 Exp 5A & 5B：169 點 2D 穩定恢復區域（RoA）與中段脈衝救車
- **測什麼（白話）**：Exp 5A 把初始側滑偏差（ $-30^\circ$ 到 $+30^\circ$ ）與橫擺角速度偏差（ $-1.2$ 到 $+1.2\thinspace \mathrm{rad/s}$ ）排成 $13\times 13 = 169$ 個考題，看各控制器能把多少種「歪七扭八的開局」成功救回穩態；Exp 5B 則在穩態甩尾跑到第 5 秒時突然狠踢一腳（B1 加劇自旋 $-12^\circ, +0.5\thinspace \mathrm{rad/s}$ ；B2 打散側滑 $+12^\circ, -0.4\thinspace \mathrm{rad/s}$ ）。
- **關鍵結論**（見圖五）：
  - **四階層 RoA 階梯非常清楚**：
    - **LQR-5D**：`27/169 (16.0%)`——多達 `103` 點雖然沒撞牆打轉，卻因線性失準與未考慮飽和而卡在容差帶外無法整定；
    - **Linear MPC**：`59/169 (34.9%，2.19× LQR)`——單純把硬約束放進優化器，就能讓穩定域翻倍，但仍剩 `76` 個未整定點；
    - **RL-DR-Hist**：`130/169 (76.9%，4.81× LQR；二維梯形面積 115.00/144.0；3 種子單盲平均 75.5 ± 1.2%、末輪未選模 75.1 ± 1.7%)`——徹底清零未整定點（`0` 點）；
    - **NMPC**：**`146/169 (86.4%，5.41× LQR；二維梯形面積 126.50/144.0)`**——名義條件下穩居第一，且全套 `163,282` 控制步達成 **0 次無解、0 次備援**（註：表二面積採測試域 $[-30^\circ,+30^\circ]\times[-1.2,+1.2]\thinspace \mathrm{rad/s}$ 邊界正確加權之二維梯形積分，滿域面積精確為 $60\times 2.4 = 144.0\thinspace \mathrm{deg\cdot rad/s}$ ）。
  - **中段大脈衝各有強項**：NMPC 救回速度最快（B2 僅 `1.74 s`、徑向過衝僅 `0.99 m`）；但在最危險的 B1 加劇自旋衝擊下，`RL-DR-Hist` 達成全場**最小徑向偏移峰值**（`3.30 m` vs. NMPC `4.03 m`、LQR `5.56 m`）。

![圖五：Exp 5A 169 點 2D RoA 穩定域與失效分類](figures/fig5_all_roa.png)
> 圖五｜Exp 5A 169 點 2D RoA 穩定域熱圖、邊界疊圖與失效模式統計，呈現 `16.0% → 34.9% → 76.9% → 86.4%` 的四階層擴張，且 NMPC 與 RL-DR-Hist 徹底消除「存活未整定」瓶頸。

### 5.3 Exp 6A–6C：未知路面摩擦失配與前後分軸坑洞強健性
- **測什麼（白話）**：控制器都**不知道路面變滑了**（腦中只知道名義乾地 $\mu_{\mathrm{scale}}=1.0$ ）。Exp 6A 測整條路固定變滑或變黏（ $\mu \in \lbrace 0.70, 0.85, 1.00, 1.15\rbrace$ ）；Exp 6B 測跑到第 6 秒壓過 1.5 秒全車濕滑斑塊（ $\mu=0.70$ ）；Exp 6C 則測前後軸依真實軸距時間差 $L/V^{\ast} = 0.19\thinspace \mathrm{s}$ 先後壓過 `-50%` 伸縮縫坑洞（6C-1），以及純後驅軸單獨踩油漬失抓 `-50%`（6C-2）。
- **關鍵結論與物理拆解**（見圖六）：
  1. **$\mu = 0.85$（中度濕滑）**：LQR / Linear MPC / NMPC 全都出現 `1.50–1.80 m` 穩態偏軌；唯獨 **`RL-DR-Hist` 是表二四組主力控制器中唯一成功拉回 $\pm 0.50\thinspace \mathrm{m}$ 內的控制器（`0.058 m` RMSE，誤差比模型組小 26–31 倍）**；高摩擦 $\mu = 1.15$ 亦由 RL 拿下最低誤差（`0.960 m`）。
  2. **$\mu = 0.70$（嚴重濕滑）為什麼最強的 NMPC 反而先出局？（核心物理發現）**：
     - 檢查 $t = 3.20\thinspace \mathrm{s}$ 退出當下的數據確認：**NMPC 並不是打轉失控**（當下姿態仍是受控的 $\beta=-18.88^\circ, \delta=-12.67^\circ$ ），而是**往外推過了 `+6.0 m` 賽道外牆**（`e_r = +6.011 m`）。
     - **背後機理**：因為標準後驅 2-input 模型不含煞車力（ $F_{x,r} \ge 0$ ），遇到抓地力驟降 30% 時，想把過高的車速降下來**只能完全鬆油門（ $F_{x,r}=0$ ）靠大側滑橫滑阻力減速**。`RL-DR-Hist` 靠 6 步歷史窗立刻察覺路面太滑、全程收光油門，把車速壓到 `11.08 m/s` 驚險守住 `5.72 m` 外牆並拉回 `1.020 m`；反觀 NMPC 腦中仍套用乾地 $\mu=1.0$ 公式、高估 30% 抓地力而過早補油（`1.70 kN`），導致車速維持在 `12.12 m/s`（離心力需求高約 20%），多外飄 `0.3 m` 便壓線出局。
  3. **短時突發斑塊與分軸坑洞（Exp 6B & 6C）**：四組主力控制器 **100% 全部救回**；模型組恢復時間較短（6C-2 NMPC `2.92 s`），而 RL 在 6C-2 純後軸失抓時峰值外偏最小（`1.02 m`）。

![圖六：Exp 6 路面摩擦失配與突變強健性對比](figures/fig6_robustness.png)
> 圖六｜路面摩擦強健性對比（Exp 6）：(a) 常數摩擦失配 Exp 6A（標註 NMPC 於 0.70 越界退出與 RL-DR-Hist 於 0.85 主力四組唯一恢復）；(b) 中途低 $\mu$ 斑塊 Exp 6B；(c) 純後軸 `-50%` 單軸失抓 Exp 6C-2。

### 5.4 Exp 7：RL 消融實驗（嚴格獨立驗證選模）、控制平穩性與計算速度
- **消融實驗在證明什麼（白話）**：為杜絕選模洩漏，三組消融的早停與代表種子選擇皆嚴格僅看**與 Exp 4A–6C 零重疊之 161 點離網格驗證集**，之後再單盲評測表三數據：
  - **只開隨機摩擦、卻不給歷史窗（`RL-DR`）陷入部分可觀測瓶頸**：雖然 3 種子單盲早停 RoA 看似與 `RL-Base` 相近（`35.7 ± 10.3%` vs `34.9 ± 26.1%`），但其訓練後期劇烈退化（末輪未選模跌至 `18.5 ± 12.8%`）、驗證選中代表種子（seed 0）在 Exp 5A 僅剩 `36/169 (21.3%)`，且 **3 個種子在 Exp 5B 脈衝全數 `0/2` 失敗、Exp 6B 斑塊全失敗、Exp 6A $\mu=0.70$ 越界、Exp 4A 穩態偏圓高達 `0.630 m`**。原因是單看這一瞬間的狀態分不清現在是乾地還是濕地（部分可觀測 POMDP），網路被迫採取過度保守的折衷策略。
  - **補上 6 步歷史窗（`RL-DR-Hist`）後產生質變**：獨立驗證 RoA 達 `78.9 ± 1.4%`，單盲 Exp 5A 躍升至 **`75.5 ± 1.2%`**（即使完全不早停、直接取末輪 update 200 亦達 **`75.1 ± 1.7%`**，僅差 `0.4 pp`；隨機種子變異縮小逾 20 倍），驗證選中種子（seed 2）達 `130/169`，且所有脈衝與斑塊／坑洞場景全數通關。

#### 表三｜Tier 3 PPO 三組消融實驗（RTX 5090，4,096 環境、`19.66M` 步／種子、3 種子；嚴格 161 點獨立驗證選模）

| 指標項目 | RL-Base | RL-DR | RL-DR-Hist |
|---|---:|---:|---:|
| 摩擦隨機化 / 歷史窗 $K_{\mathrm{hist}}$（維度） | 否 / `1` (9D) | 是 / `1` (9D) | **是 / `6` (54D)** |
| 單種子訓練耗時 [s] | `229.6 ± 0.4` | `230.8 ± 0.6` | `230.4 ± 0.4` |
| 3 種子獨立驗證 RoA（144 點）[%] | `37.0 ± 27.7` | `37.3 ± 11.3` | **`78.9 ± 1.4`** |
| **3 種子單盲 Exp 5A RoA [%]** | `34.9 ± 26.1` | `35.7 ± 10.3` | **`75.5 ± 1.2`** |
| 3 種子末輪（未選模）Exp 5A RoA [%] | `34.9 ± 26.1` | `18.5 ± 12.8` | **`75.1 ± 1.7`** |
| 驗證選中種子 MATLAB RoA（梯形面積 /144） | `71/169` (`64.50`) | `36/169` (`33.00`) | **`130/169` (`115.00`)** |
| Exp 4A Max $e_r$ [m] / $e_\beta$ [°] | `0.335 / 0.06` | `0.630 / 0.66` | **`0.218`** / `0.13` |
| Exp 5B 脈衝恢復數 | `2/2` | `0/2` | **`2/2`** |
| Exp 6A 恢復數 / $\mu=0.85$ $e_r$ [m] | `2/6` / `0.489` | `3/6` / `0.305` | **`4/6` / `0.058`** |
| Exp 6B 斑塊 / 6C 坑洞 | 通過 / `2/2` | 失敗 / `2/2` | **通過 / `2/2`** |
| 平均 $\delta$ / $F_{x,r}$ 飽和率 [%] | `0.08 / 4.73` | `0.21 / 13.30` | **`0.00 / 3.43`** |
| PyTorch ↔ MATLAB $\lvert\Delta u\rvert$ 最大誤差 | `4.5e-13` | `9.1e-13` | **`4.5e-13`** |
| Simulink 8D 閉迴路對齊誤差 | — | — | **`6.66e-16`** |
| CPU 推論耗時 Mean / P95 [ms] | `0.0064 / 0.0080` | `0.0066 / 0.0080` | `0.0072 / 0.0080` |

- **控制平穩性關鍵發現（表二第 7–8 類）**：
  - 因為模型組共用代價 (9) 刻意沒加輸入變化率懲罰 $R_{\dot u}$ ，NMPC 為了搶快收斂，在 Exp 4B (`+3 m`) 的 $t=1.9\text{–}3.1\thinspace \mathrm{s}$ 貼圓暫態會吃滿 `90°/s` 轉速天花板劇烈來回修盤（全回合 $\dot\delta$ RMS 高達 `31.01°/s`，穩態後則降至 `0.01°/s`），Exp 5B-B1 也達 `31.20°/s`。
  - 相對地，`RL-DR-Hist` 有 `p_smooth` 平滑懲罰與增量動作保護，在 5B-B1 轉向角速率僅 **`13.06°/s`**（比 NMPC 柔和 58%）、17 組工況平均方向盤飽和率 **`0.00%`**，對實車 EPS 轉向馬達最友善。
- **運算延遲對比**：`RL-DR-Hist` 單步推論僅需 **`0.0072 ms`**（零超時），比 NMPC（`1.911 ms`, P95 `4.406 ms`, Max `51.76 ms`）快 **`265×`**、比 Linear MPC（`0.321 ms`）快 **`45×`**。

### 5.5 Exp 8：跨半徑泛化測試（R* = 20 m 與 30 m）
- **測什麼（白話）**：前面都在 $R^{\ast}=25\thinspace \mathrm{m}$ 測，現在改換更急的 $20\thinspace \mathrm{m}$ 彎（ $V^{\ast}=13.42\thinspace \mathrm{m/s}$ ）與更大的 $30\thinspace \mathrm{m}$ 彎（ $V^{\ast}=16.43\thinspace \mathrm{m/s}$ ，維持相同向心加速度 $a_c=9.00\thinspace \mathrm{m/s}^2$ ），各跑 10 組核心工況。模型組更新對應平衡點與矩陣；**`RL-DR-Hist` 則完全不重訓，直接拿 $25\thinspace \mathrm{m}$ 訓好的凍結權重零樣本（Zero-Shot）上場**。
- **實測結果**（表四）：`LQR-5D` 退步到 `16/20`（在兩個新半徑遇到 5B 脈衝全倒），而 `Linear MPC`、`NMPC` 與 **Zero-Shot `RL-DR-Hist` 全部拿下 `20/20` 滿分通關**，正式驗證「旋轉不變 5D 極座標誤差」徹底根除了前導縮尺車 RL 無法換半徑的老問題。

#### 表四｜等向心加速度跨半徑泛化測試結果（a_c = 9.00 m/s²；RL-DR-Hist 凍結 R* = 25 m 權重零樣本評測）

| 半徑／車速 | 控制器 | 總通過 | 4A Max $e_r$ [m] | 4B `+3/-3 m` $T_{\mathrm{rec}}$ [s] | 5B B1/B2 $T_{\mathrm{rec}}$ [s] | 6B 斑塊 $T_{\mathrm{rec}}$ [s] | 6C-2 後軸 $T_{\mathrm{rec}}$ [s] |
|---|---|---:|---:|---:|---:|---:|---:|
| **$R^{\ast}=20\thinspace \mathrm{m}$**<br>($V^{\ast}=13.42\thinspace \mathrm{m/s}$) | LQR-5D | `8/10` | `0.0031` | `2.72 / 2.36` | Fail / Fail | `4.88` | `2.82` |
| | Linear MPC | **`10/10`** | `0.0031` | `2.72 / 2.38` | `4.84 / 5.10` | `4.86` | `2.78` |
| | NMPC | **`10/10`** | `0.0032` | `2.48 / 2.42` | `3.98 / 1.82` | `4.70` | `2.70` |
| | **RL-DR-Hist (Zero-Shot)** | **`10/10`** | `0.1809` | `4.86 / 2.48` | `6.86 / 8.00` | `6.72` | `4.48` |
| **$R^{\ast}=30\thinspace \mathrm{m}$**<br>($V^{\ast}=16.43\thinspace \mathrm{m/s}$) | LQR-5D | `8/10` | `0.0062` | `2.70 / 2.40` | Fail / Fail | `5.24` | `3.22` |
| | Linear MPC | **`10/10`** | `0.0062` | `2.70 / 2.36` | `5.48 / 5.82` | `5.20` | `3.18` |
| | NMPC | **`10/10`** | `0.0061` | `3.14 / 2.36` | `4.84 / 1.66` | `5.40` | `3.10` |
| | **RL-DR-Hist (Zero-Shot)** | **`10/10`** | `0.2536` | `5.56 / 2.66` | `7.00 / 8.86` | `7.48` | `5.58` |

### 5.6 §4.7 官方 MathWorks Toolbox 交叉審計（「第三方查帳」）
- **為什麼要做這一步（白話）**：本研究的平衡點、DARE、QP 與 RTI-SQP 求解器為了追求即時速度與零套件依賴，都是用純 Base MATLAB 自寫的。為了回應「會不會是自己寫的求解器有算錯或偷工減料？」的質疑，我們在本機補齊 Control System、Optimization 與 MPC Toolbox 後，逐一用官方函式在**完全相同規格下重算比對**（表五）。
- **查帳結論（精確分層）**：
  1. **平衡點、LQR、Linear MPC 與 NMPC 內層 QP 替換**：平衡點與 `fsolve` 達 `1.06e-12` 一致；LQR（`dlqr`）與 Linear MPC（`quadprog`）達機器精度至 `0.02 mm` 等級、**169 點 RoA 分類零差異**（`27 vs 27`、`59 vs 59`），且自寫版快 `1.8×`–`120×`；將自寫 NMPC 內層 QP 替換為官方 `quadprog` 亦達 **`0 m` 零軌跡差**。
  2. **整題 NMPC 對照官方 `nlmpc`（`fmincon`, `MaxIter=40`）與反例揭露**：在公平縮放 `MV.ScaleFactor=[0.6, 8500]` 與精確解析 Jacobian 下，官方 `nlmpc` 同樣能救回 Exp 4B `+3 m`（`2.82 s` vs 自寫 `2.70 s`，但耗時 `223.93 ms` 慢 `118×`）且 9 點 RoA 單步中位數代價差 `4.11%`；然而在 **Exp 4A 反例 `4A_p3deg_p05m`** 中，自寫 RTI-SQP 於 `0.44 s` 平順恢復（`0.0043 m`），官方 `nlmpc` 卻因 `MaxIter=40` 與高條件數終端權重 $P_5(5,5)=1.39\times 10^4$ 而**未恢復並越界（最大 $\lvert e_r\rvert = 6.23\thinspace \mathrm{m}$ 、單步 `1,005 ms`）**。因此「169 點 RoA 零差異」嚴格限於 LQR 與 Linear MPC，此反例亦實證了內建 Jacobi 等距縮放與 LM 阻尼的自寫 RTI-SQP 對 50 Hz 即時穩健求解的必要性。

#### 表五｜自寫 Base MATLAB 求解器 vs. 官方 MathWorks Toolbox 交叉審計結果

| 模組 | 自寫方案 | 官方工具箱 | 數值／代價最大差 | Exp 4 軌跡／恢復對照 | 169 點 RoA 對照 | 耗時比較（自寫 vs 官方） |
|---|---|---|---|---|---|---|
| **平衡點** | 阻尼牛頓＋Symbolic | `fsolve` | $\lVert\Delta x^{\ast}\rVert_\infty=1.06\times 10^{-12}$ | — | — | **`10.57`** vs `19.23 ms`（快 `1.8×`） |
| **LQR-5D** | SDA DARE | `dlqr` | $\mathrm{rel}\lvert\Delta K\rvert = 8.33\times 10^{-14}$ | `4.48e-13 m` | **`27 vs 27`（0 差）** | DARE: **`0.172`** vs `1.853 ms`（快 `10.8×`） |
| **Linear MPC** | ADMM+IPM QP | `quadprog` | $\lvert\Delta\delta\rvert = 1.97\times 10^{-5\circ}$ | **`2.04e-5 m`** | **`59 vs 59`（0 差）** | **`0.041`** vs `5.071 ms`（快 `~120×`） |
| **NMPC（內層 QP）** | RTI-SQP＋`solve_qp_base` | RTI-SQP＋官方 `quadprog` | $\lvert\Delta\delta\rvert = 0^\circ$ | **`0 m`（完全一致）** | —（內層等價驗證） | `1.627` vs `1.611 ms` |
| **NMPC（整題）** | Adaptive RTI-SQP | `nlmpc` (`fmincon`, `MaxIter=40`, 含縮放與解析 Jacobian) | 9 點 RoA 中位數代價差 `4.11%` | **4B 皆恢復**（`2.70` vs `2.82 s`）<br>**4A 反例**：自寫恢復、`nlmpc` **未恢復（max $\lvert e_r\rvert = 6.23\thinspace \mathrm{m}$ ）** | 未跑 169 點（單步過慢） | 4B: **`1.89`** vs `223.93 ms`（快 `118×`）<br>4A: **`1.57`** vs `1,005.15 ms`<br>9 點: **`9.07`** vs `587.76 ms`（快 `65×`） |

---

## 六、工程選型指南、模型邊界與未來方向

### 6.1 實務上該怎麼選控制器？
實驗證明**沒有單一控制器通吃所有指標**，而是各自有明確的適用定位：

- **選 NMPC（Adaptive RTI-SQP）**：當路面摩擦條件已知（或外掛線上估測器）、控制器算力負擔得起每步 `2–5 ms`，且首要目標是**最大名義救車域（`86.4%`）、毫米級貼線精度（`4.8 mm`）與最速脈衝救回（`1.74 s`）**時最優。實車落地時務必在代價函數加上顯式輸入變化率權重 $R_{\dot u}$ 來消除暫態修盤震盪。
- **選 RL-DR-Hist**：當部署於低算力嵌入式 ECU（`0.0072 ms` 確定性推論）、面對**未知路面摩擦變化**（ $\mu=0.85$ 主力四組唯一恢復、`0.70/1.15` 誤差最小）、要求**轉向馬達低負荷柔和操控**（`13.06°/s`, 零飽和）與**跨彎道半徑零樣本泛化（`20/20`）**，且業務上能接受約 `0.2 m` 的穩態路徑誤差時，綜合優勢壓倒性。
- **選 Linear MPC（LTI-MPC）**：當專案無法維護線上非線性導數或 GPU 訓練管線時，仍是一個輕量（`0.321 ms`）、溫和工況最平滑（`0.71°/s`）且能過跨半徑測試（`20/20`）的務實中階方案，只是名義救車域（`34.9%`）大約只有 NMPC 與 RL 的一半。

### 6.2 誠實的模型邊界與未來延伸
在把本研究數值結論外推到真實實車試驗前，有四條必須誠實標明的模型邊界：
1. **3-DOF 單軌簡化**：未納入輪距、縱橫向動態載重轉移，以及左右單輪不同摩擦造成的額外偏航力矩 $\Delta M_z$ 。
2. **簡化 MF52 輪胎代理**：採固定靜載荷擬合，且未包含輪胎弛豫長度（Relaxation Length）。
3. **2-Input 無獨立煞車**：後軸僅提供驅動力 $F_{x,r} \ge 0$ ，未納入四輪液壓煞車減速（這也直接影響了 $\mu=0.70$ 低附著時的減速策略）。
4. **聚焦穩態單分支**：模型組刻意未導入用於「一般抓地過彎 ↔ 進入甩尾 ↔ 出彎拉正」模態切換的 Cost Blending。

據此，後續最具價值的三個延伸方向為：
1. **自適應平滑 NMPC**：為 NMPC 增配線上路面摩擦估測器 $\hat{\mu}$ 、顯式輸入變化率懲罰 $R_{\dot u}$ 與姿態／路徑 Cost Blending，補齊 $\mu=0.70$ 弱點並拓展至變曲率賽道。
2. **混合架構（RL 熱啟動 NMPC）**：結合 RL 微秒級隱式摩擦適應與 NMPC 毫米級終端精度。
3. **7-DOF 四輪高保真驗證**：導入四輪獨立煞車、動態載重轉移與左右分離摩擦（Split-μ），驗證實車 Sim2Real 遷移。

---

## 七、結論

本研究圍繞「先建立可追溯的物理與數學可行依據，再於單一真值考場公平比較跨典範控制器」的原則，針對 D-segment 中型後驅房車在 Pacejka MF52 輪胎與 5D 旋轉不變極座標下的自主穩態甩尾控制，完成了從輪胎擬合（Exp 1）、開迴路動力驗證（Exp 2）、平衡點分岔與 7 項前置可行性／鞍點檢查（Exp 3），到 LQR-5D、LTI Linear MPC、Adaptive RTI-SQP NMPC 與 RL-DR-Hist 的全套對比（Exp 4–8）及官方 MathWorks Toolbox 交叉審計（§4.7）。

核心結論明確呈現模型最佳化與學習控制在操駕極限上的互補邊界：名義條件下的 2D 救車穩定域依 `16.0% → 34.9% → 76.9% → 86.4%` 穩定攀升，由 NMPC 稱冠並獲毫米級追蹤精度；但當路面摩擦未知且劇烈下降時，固定乾地模型 NMPC 因高估抓地力而在 $\mu=0.70$ 推出外牆，反觀具備 6 步歷史觀測的 `RL-DR-Hist` 憑藉隱式摩擦適應穩健續航、於 $\mu=0.85$ 成為主力四組中唯一拉回容差帶之控制器（`0.058 m`），同時展現 `0.0072 ms` 極速推論（快 NMPC `265×`）、減半的大脈衝轉向速率與 `20/20` 零樣本跨半徑通關能力。

---

## 參考文獻（17 篇全數實查 DOI，詳見 [05_Verified_References](05_Verified_References.md)）

1. E. Bakker, L. Nyborg, and H. B. Pacejka, "Tyre modelling for use in vehicle dynamics studies," *SAE Technical Paper Series*, no. 870421, 1987. DOI: `10.4271/870421`
2. H. B. Pacejka, *Tire and Vehicle Dynamics*, 3rd ed. Oxford, U.K.: Butterworth-Heinemann, 2012. ISBN: `978-0-08-097016-5`
3. R. Y. Hindiyeh and J. C. Gerdes, "Equilibrium analysis of drifting vehicles for control design," in *Proc. ASME Dynamic Systems and Control Conference (DSCC)*, 2009, pp. 181–188. DOI: `10.1115/DSCC2009-2626`
4. R. Y. Hindiyeh and J. C. Gerdes, "A controller framework for autonomous drifting: Design, stability, and experimental validation," *ASME J. Dyn. Syst., Meas., Control*, vol. 136, no. 5, p. 051015, 2014. DOI: `10.1115/1.4027471`
5. E. Velenis, D. Katzourakis, E. Frazzoli, P. Tsiotras, and R. Happee, "Steady-state drifting stabilization of RWD vehicles," *Control Engineering Practice*, vol. 19, no. 11, pp. 1363–1376, 2011. DOI: `10.1016/j.conengprac.2011.07.010`
6. J. Y. M. Goh, T. Goel, and J. C. Gerdes, "Toward automated vehicle control beyond the stability limits: Drifting along a general path," *ASME J. Dyn. Syst., Meas., Control*, vol. 142, no. 2, p. 021004, 2020. DOI: `10.1115/1.4045320`
7. J. B. Rawlings, D. Q. Mayne, and M. M. Diehl, *Model Predictive Control: Theory, Computation, and Design*, 2nd ed. Madison, WI, USA: Nob Hill Publishing, 2017. ISBN: `978-0-9759377-3-0`
8. E. Jelavić, J. J. Gonzales, and F. Borrelli, "Autonomous drift parking using a switched control strategy with onboard sensors," *IFAC-PapersOnLine*, vol. 50, no. 1, pp. 3714–3719, 2017. DOI: `10.1016/j.ifacol.2017.08.568`
9. M. Diehl, H. G. Bock, and J. P. Schlöder, "A real-time iteration scheme for nonlinear optimization in optimal feedback control," *SIAM J. Control Optim.*, vol. 43, no. 5, pp. 1714–1736, 2005. DOI: `10.1137/S0363012902400713`
10. M. Cutler and J. P. How, "Autonomous drifting using simulation-aided reinforcement learning," in *Proc. IEEE ICRA*, 2016, pp. 5442–5448. DOI: `10.1109/ICRA.2016.7487756`
11. P. Cai, X. Mei, L. Tai, Y. Sun, and M. Liu, "High-speed autonomous drifting with deep reinforcement learning," *IEEE Robotics and Automation Letters*, vol. 5, no. 2, pp. 1247–1254, 2020. DOI: `10.1109/LRA.2020.2967299`
12. M. Acosta and S. Kanarachos, "Teaching a vehicle to autonomously drift: A data-based approach using neural networks," *Knowledge-Based Systems*, vol. 153, pp. 12–28, 2018. DOI: `10.1016/j.knosys.2018.04.015`
13. The MathWorks, Inc., "Vehicle Dynamics Blockset — Built-In Tire Models (MF52 235/45R18 Mid-Size Passenger Car), MATLAB R2026a," 2026. https://www.mathworks.com/help/vdynblks/ug/tiremodel.builtin.html
14. S. Boyd, N. Parikh, E. Chu, B. Peleato, and J. Eckstein, "Distributed optimization and statistical learning via the alternating direction method of multipliers," *Foundations and Trends in Machine Learning*, vol. 3, no. 1, pp. 1–122, 2011. DOI: `10.1561/2200000016`
15. J. Schulman, F. Wolski, P. Dhariwal, A. Radford, and O. Klimov, "Proximal policy optimization algorithms," *arXiv preprint arXiv:1707.06347*, 2017. https://arxiv.org/abs/1707.06347
16. L. Pinto, M. Andrychowicz, P. Welinder, W. Zaremba, and P. Abbeel, "Asymmetric actor critic for image-based robot learning," in *Proc. Robotics: Science and Systems (RSS)*, 2018. DOI: `10.15607/RSS.2018.XIV.008`
17. J. Tobin, R. Fong, A. Ray, J. Schneider, W. Zaremba, and P. Abbeel, "Domain randomization for transferring deep neural networks from simulation to the real world," in *Proc. IEEE/RSJ IROS*, 2017, pp. 23–30. DOI: `10.1109/IROS.2017.8202133`
