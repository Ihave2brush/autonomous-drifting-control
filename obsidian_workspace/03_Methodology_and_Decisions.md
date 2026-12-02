# 方法論、設計決策、工具選型與 IEEE 論文架構說明（活文件）

> **文件編號**：DOC-02（Methodology & Living Decision Record）  
> **版本／更新日期**：v1.5（2026-12-02，ADR-020 完成 Protocol v1.4 / Schema v1.1 與 25 項外部審查全面升級：NMPC 真實 `quadprog` 切換、PPO 截斷修正與 2×2 消融重訓、無約束 LMPC 消融、500 Hz 子步與嚴格終點整定、純 JSON 乾淨重現 65/65 測試全過）  
> **配套文件**：[02_Master_Task_Plan](02_Master_Task_Plan.md)（任務計畫）、[04_Verification_and_Experiment_Log](04_Verification_and_Experiment_Log.md)（檢核與結果紀錄）<br>
> **維護規則**：本文件為**隨計畫同步更新的活文件**。每次完成階段驗收、調整模型假設或變更工具／超參數時，皆須於文末「決策變更日誌（ADR Log）」新增條目並更新對應章節。

---

## 一、核心設計總覽：為什麼採取這個研究與工程架構？

本專題的核心科學問題是：**在同一個具非線性輪胎飽和與縱橫向耦合的後驅乘用車模型下，比較線性回授（LQR）、線性預測（Linear MPC）、非線性預測（NMPC）與強化學習（RL）在定圓穩態甩尾、圓軌跡偏離修正、大擾動恢復與路面摩擦失配下的性能邊界與計算代價。**

為兼顧「學術比較公平性」與「RL 訓練效率」，整體技術路線做出四項最關鍵的設計選擇：
1. **單一物理真值來源（Single Source of Truth）**：所有最終比較（實驗四～七）都在 **MATLAB/Simulink 同一套 3-DOF Pacejka + 摩擦圓 Plant** 上執行；PyTorch 環境只作為**數值完全等價（誤差 `< 1e-5`）的 GPU 平行訓練加速器**，訓練完成後將策略權重匯回 Simulink 同場評測。
2. **不混用本機 WheeledLab（MuSHR）物理結果**：本機既有的 `mushr_drift_env_cfg.py`（前導獨立 WheeledLab 專案） 屬 1/10 RC 車與 PhysX 庫倫剛體摩擦，無法提供解析 Pacejka 平衡點與 `(A, B)` 矩陣；因此將既有 MuSHR 實驗定性為「RL 工程踩坑前導研究」，把其教訓轉化為本專題實驗七的觀測／動作／獎勵規格。
3. **5 維旋轉不變極座標誤差統一四控制器介面**：徹底解決「姿態穩住但圓心漂移」與「RL 背世界座標不泛化」兩大痛點。
4. **先 Tier 1（LQR vs Linear MPC）再 Tier 2（NMPC）與 Tier 3（RL）**：呼應老師建議，確保每一層控制複雜度的增加都有前一層的定量失效證據作為動機。

---

## 二、車輛與輪胎參數定義及物理依據（回應老師建議 #1）

### 2.1 基準車型選定邏輯
S1 已完成 MathWorks 官方 **`Mid-size passenger car 235/45R18`** 輪胎模型在單輪垂向載荷 $F_{z,w} = 4{,}300\text{ N}$ 工況下的簡化 Pacejka 擬合。若要讓整車 3-DOF 模型與 S1 輪胎工況在物理上**高度自洽**（不產生嚴重的垂向載荷失配），整車滿載質量應落在 $4 \times 4300 / 9.81 \approx 1{,}753\text{ kg}$ 附近。

據此，我們選定現實世界中極具代表性的 **D-segment 中型後輪驅動運動房車（對標 BMW G20 330i RWD 空車 ~1,615 kg ＋ 單名駕駛 75 kg ＋ 測試儀器與油料 60 kg ≈ 1,750 kg）**，並交叉對照 **MathWorks Vehicle Dynamics Blockset 預設中型房車參數（Mid-size Sedan）** 與 **Stanford 經典甩尾文獻（Hindiyeh & Gerdes, 2009，P1 試驗車 $m = 1{,}724\text{ kg}$ ）**，鎖定基準參數如下：

| 參數 | 符號 | 選定數值 | 單位 | 物理與文獻依據 |
|---|---|---:|---|---|
| **整車測試質量** | $m$ | **1,750** | kg | BMW G20 330i RWD 空車 ~1,615 kg＋駕駛 75 kg＋測試設備 60 kg；對標 Hindiyeh & Gerdes (2009) 1,724 kg，且使平均單輪靜載荷 4,292 N 與 S1 工況 4,300 N 幾乎吻合 |
| **偏航轉動慣量** | $I_z$ | **2,875** | $\text{kg}\cdot\text{m}^2$ | 直接採用 MathWorks Vehicle Dynamics Blockset 預設中型房車數值；驗證其動態指數 $I_z / (m l_f l_r) = 0.809$ ，精準落在真實房車典型區間 $[0.80, 0.90]$ 內 |
| **軸距** | $L$ | **2.850** | m | 對標 BMW G20 330i 實車軸距（2,851 mm） |
| **質心至前軸距** | $l_f$ | **1.400** | m | 前軸配重 50.88%（對標實測 BMW G20 330i RWD 約 51/49 配重，具真實房車輕微正常轉向不足特性） |
| **質心至後軸距** | $l_r$ | **1.450** | m | 後軸配重 49.12%，滿足 $l_f + l_r = 2.850\text{ m}$ |
| **前軸靜載荷** | $F_{z,f}$ | **8,734.3** | N | $F_{z,f} = (l_r / L)\thinspace m g$ ；單前輪靜載荷 **4,367.2 N**（與 S1 4,300 N 僅差 **+1.56%**） |
| **後軸靜載荷** | $F_{z,r}$ | **8,433.2** | N | $F_{z,r} = (l_f / L)\thinspace m g$ ；單後輪靜載荷 **4,216.6 N**（與 S1 4,300 N 僅差 **−1.94%**） |
| **輪胎規格** | — | **235/45R18** | — | MathWorks Vehicle Dynamics Blockset 內建 `Mid-size passenger car 235/45R18`（GCAPS 實測基礎），等效滾動半徑 $R_e \approx 0.334\text{ m}$（供 §9.1 延伸參考） |
| **S1 基準輪胎（4,300 N）** | $B, C, D_w, E$ | **14.3984, 1.4640, 4679.99 N, −1.6271** | $\text{rad}^{-1}, 1, \text{N}, 1$ | 保留於既有 S1 [tire_parameters.m](../config/tire_parameters.m)（14/14 測試原封不動）；RMSE 130.29 N、 $C_\alpha = 98{,}650.96\text{ N/rad}$ 、峰值 $\alpha=5.002^\circ$ 、 $\mu_{\mathrm{nom}}=1.0884$ |
| **Option B 前輪（4,367.2 N）** | $B_f, C_f, D_{wf}, E_f$ | **14.3406, 1.4640, 4744.72 N, −1.6608** | $\text{rad}^{-1}, 1, \text{N}, 1$ | P0 精確靜載荷 $F_{z,fw}=4{,}367.17\text{ N}$ 實測擬合（零載荷外推）： $\mu_{\mathrm{nom},f}=1.0865$ 、 $C_{\alpha,f}=99{,}614.73\text{ N/rad}$ 、 $\alpha_{\mathrm{peak},f}=4.998^\circ$ 、RMSE **131.38 N**（Max 208.82 N） |
| **Option B 後輪（4,216.6 N）** | $B_r, C_r, D_{wr}, E_r$ | **14.4693, 1.4640, 4599.24 N, −1.5853** | $\text{rad}^{-1}, 1, \text{N}, 1$ | P0 精確靜載荷 $F_{z,rw}=4{,}216.58\text{ N}$ 實測擬合（零載荷外推）： $\mu_{\mathrm{nom},r}=1.0908$ 、 $C_{\alpha,r}=97{,}426.19\text{ N/rad}$ 、 $\alpha_{\mathrm{peak},r}=5.008^\circ$ 、RMSE **128.90 N**（Max 200.07 N）；靜態不足轉向梯度 $K_{\mathrm{us}} = +0.0321\text{ deg/g}$ |
| **前輪轉角上限** | $\delta_{\max}$ | **±35°** (±0.611 rad) | deg (rad) | 真實中型房車典型最大前輪轉角（32°–38°） |
| **前輪轉向速率上限** | $\dot \delta_{\max}$ | **±90°/s** (±1.571 rad/s) | deg/s | 典型線控／電動輔助轉向系統滿舵時間 ~0.8 s 之安全上限 |
| **後軸驅動力上限與 Plant 飽和規則** | $F_{x,r,\max}$ / $F_{x,r,\mathrm{eff}}$ | $\min(8500,\thinspace  0.95\mu F_{z,r})$ ；Plant 端 $F_{x,r,\mathrm{eff}} = \min(\max(F_{x,r,\mathrm{cmd}}, 0),\thinspace  \mu_r F_{z,r})$ | N | 名義 $\mu_r F_{z,r}=9{,}198.48\text{ N}$（ $0.95\mu_r F_{z,r}=8{,}738.55\text{ N}$ ，故上限鎖於 $8{,}500\text{ N}$ ）；於低 $\mu$ 工況（ $\mu_{\mathrm{scale}} < 1$ ）由 Plant 實施物理飽和 $F_{x,r,\mathrm{eff}}$ ，確保 MATLAB / Simulink / PyTorch 摩擦圓半徑皆良態定義且完全等價 |
| **後軸驅動力變化率** | $\dot F_{x,r,\max}$ | **±15,000** | N/s | 反映動力總成／渦輪與傳動軸約 0.5 s 從零建立至滿推力之響應限制 |

> **註（已定案：選項 B 前後輪精確載荷擬合 ＋ 大側滑角紀錄規範）**：
> 1. **單輪載荷對齊（採選項 B）**：鎖定 50.9 / 49.1 配重（ $m = 1{,}750\text{ kg}$ 、 $l_f = 1.400\text{ m}$ 、 $l_r = 1.450\text{ m}$ ），前單輪靜載荷 **4,367.2 N**、後單輪靜載荷 **4,216.6 N**。既有 S1（4,300 N）檔案與 14/14 測試原封保留；於 P0 直接使用本機 MATLAB R2026a 之 `fit_official_lateral.m` 分別對前、後單輪精確載荷各擬合一組四係數 Pacejka，達成**零載荷外推**並保留真實房車輕微正常轉向不足特性。
> 2. **大側滑角有效域（ $\pm 18.56^\circ$ ）**：S1 官方 MF52 公開掃描界線為 $|\alpha| \le 0.3239\text{ rad}$（ $\pm 18.56^\circ$ ），而大角度甩尾與實驗五擾動下後輪側偏角常達 $20^\circ\text{–}35^\circ$ 。S2 整車呼叫時須另建整車專用輪胎包裝函式（保留 S1 原始 `pacejka_lateral.m` 測試不破壞），允許簡化公式平滑延伸至大角度，同時自動統計並回報「超出 $\pm 18.56^\circ$ 官方驗證域之時間比例」。

### 2.2 單輪 S1 模型合成為整車前後軸力之公式（消除介面落差）
對於軸 $i \in \lbrace f, r\rbrace$ ，在任意路面摩擦係數 $\mu$ 下：
1. **純側偏峰值按軸載荷與摩擦比例縮放**： $D_i(\mu) = \mu\thinspace F_{z,i}$（當 $\mu = \mu_{\mathrm{nom}}$ 且 $F_{z,i}=8{,}600\text{ N}$ 時，精確退化為 $2 D_w$ ）。
2. **前軸純側向力**（被動前輪 $F_{x,f} = 0$ ）：

$$
F_{y,f}(\alpha_f) = D_f(\mu)\thinspace \sin\Bigl(C\thinspace \arctan\bigl[B\alpha_f - E(B\alpha_f - \arctan(B\alpha_f))\bigr]\Bigr)
$$

3. **後軸合成滑移側向力（含 5% 保護底限之摩擦圓縮放）**：

$$
F_{y,r,\mathrm{cap}}(F_{x,r}, \mu) = \sqrt{\max\bigl((\mu F_{z,r})^2 - F_{x,r,\mathrm{eff}}^2,\thinspace  \epsilon_F^2\bigr)}, \qquad \epsilon_F = 0.05\thinspace \mu F_{z,r}
$$

$$
F_{y,r}(\alpha_r, F_{x,r}) = F_{y,r,\mathrm{cap}}(F_{x,r}, \mu)\thinspace \sin\Bigl(C\thinspace \arctan\bigl[B\alpha_r - E(B\alpha_r - \arctan(B\alpha_r))\bigr]\Bigr)
$$

   - **選擇原因與可微性精確說明**：透過 $\max$ 引入 5% 下界後， $F_{y,r,\mathrm{cap}}$ 為**全域連續（ $C^0$ ）之分段平滑函數**——於切換點 $F_{x,r,\mathrm{eff}} = \sqrt{1-\epsilon_F^2}\thinspace q_r \approx 0.99875\thinspace q_r$ 左右導數分別為 $-19.975$ 與 $0$（非全域 $C^1$ ）；但在名義乾地（ $\mu_{\mathrm{scale}}=1.0, q_r=9{,}198.5\text{ N}$ ）之致動器上限 $F_{x,r}\le 8{,}500\text{ N}$ 內永遠不會觸及切換點，於名義操作箱內嚴格為 $C^\infty$ 無限次可微，既體現後輪縱向驅動力對可用側向力的壓縮（Hindiyeh & Gerdes 寫法），又避免接近摩擦極限時的根號導數奇異點，保證 S3 局部線性化與 P4 名義 NMPC 梯度穩定。
4. **前後軸分軸摩擦係數擴充與「單輪坑洞」物理建模邊界（ADR-013）**：
   - 本模型為 **3-DOF 單車模型（Single-Track / Bicycle Model）**，前後軸各自將左右兩輪合併為等效單輪（不含輪距 track width 與左右輪獨立載荷轉移），因此**不具備左右單側輪非對稱摩擦所產生之額外偏航力矩 $\Delta M_z$**；此一限制將誠實載明於論文 Section II 與 Section VI（Limitations），並將左右獨立四輪坑洞列為 7-DOF 延伸工作，避免審稿爭議。
   - 為在 3-DOF 框架下以 **100% 物理自洽**的方式檢驗局部路面坑洞／伸縮縫衝擊，`vehicle_tire_axle.m` 與 `drift_env_torch.py` 均向下相容支援前後分軸摩擦縮放 $[\mu_{\mathrm{scale},f}, \mu_{\mathrm{scale},r}]$（即 $D_f = \mu_{\mathrm{scale},f}\mu_{\mathrm{nom},f}F_{z,f}$ 、 $q_r = \mu_{\mathrm{scale},r}\mu_{\mathrm{nom},r}F_{z,r}$ ），用於 **Exp 6C** 精確模擬「軸距延遲 $\Delta t = L / V^{\ast} = 2.85 / 15.0 = 0.190\text{ s}$ 之前後軸分時壓過坑洞」與「純後軸局部失抓衝擊」。

---

## 三、車輛偏離圓形路線之修正機制（回應老師建議 #3）

### 3.1 為何採「5D 極座標狀態」而非僅用側滑角 `β` 或世界座標 `(X, Y, ψ)`？
設計狀態空間時必須同時處理「**車身甩尾姿態（3 維）**」與「**圓形路線位置（2 維）**」，極座標誤差 $(e_r, e_{\chi})$ **並非用來取代側滑角 $\beta$ ，而是補齊 $\beta$ 無法觀測的軌跡位置自由度**：
1. **僅控制本體 3D（無論寫成 $[v_x, v_y, r]^T$ 或等價的 $[V, \beta, r]^T$ ）必然發生圓心漂移**： $[v_x, v_y, r]$ 與 $[V, \beta, r]$ 透過 $v_x = V\cos\beta,\thinspace  v_y = V\sin\beta$ 一對一可逆等價，但兩者皆僅描述車身相對於自身的速度與旋轉，**完全看不見車輛相對於目標圓心 $(0,0)$ 的位置**。一旦受擾動或有初始徑向偏移，車輛雖能穩住 $\beta^{\ast}$ 與 $r^{\ast}$ ，卻會在平移後的新圓心上永久繞行（於 Exp 4B 由 LQR-3D 實證）。
2. **為何選極座標 $(e_r, e_{\chi})$ 而不選世界直角座標 $(X, Y, \psi)$？**：在圓周 Skidpad 上， $(X, Y, \psi)$ 隨方位角 $\theta$ 持續變化，無法於單一平衡點線性化，且前導 WheeledLab 實驗已證明輸入世界座標會使 RL 死背固定幾何、喪失泛化能力。極座標誤差 $(e_r, e_{\chi})$ 本質上是**圓形軌跡的解析 Frenet 路徑座標**，具備嚴格旋轉不變性（與 $\theta$ 無關），可直接單點線性化並泛化至不同半徑。
3. **為何路徑角度採用速度航跡誤差 $e_{\chi} = (\psi + \beta) - \chi_{\mathrm{tan}}$ 而非車頭角誤差 $e_{\psi} = \psi - \chi_{\mathrm{tan}}$？**：穩態甩尾時車頭原本就刻意朝圓心內指（ $e_\psi^{\ast} = -\beta^{\ast} \neq 0$ ）；改以速度向量航跡角定義 $e_\chi$ ，可使任意穩態甩尾角下的目標路線平衡點永遠乾淨落在 $(e_r^{\ast}, e_{\chi}^{\ast}) = (0, 0)$ ，與 $\beta^{\ast}$ 完全解耦。
4. **為何 3D 本體內部變數選 $[v_x, v_y, r]$ 而非 $[V, \beta, r]$？**：兩者數學完全等價（特徵值 100% 一致），但 $[v_x, v_y, r]$ 之牛頓－歐拉方程無 $1/V$ 分母奇異點、解析 Jacobian 與 RK4 積分更穩定；對外呈現、擾動定義（Exp 4A/5A/5B）、恢復門檻與 IEEE 圖表仍全面採用直觀的側滑角 $\beta$ 與合速度 $V$ 。

### 3.2 旋轉不變 5 維極座標誤差運動學（無小角近似）
令目標圓心位於原點 $(0,0)$ 、目標半徑為 $R^{\ast}$ ，車輛當前極座標位置為 $\rho = \sqrt{X^2 + Y^2}$ 、 $\theta = \mathrm{atan2}(Y, X)$ 。逆時針（CCW）切線方向為 $\chi_{\mathrm{tan}} = \theta + \pi/2$ ，車體合速度大小為 $V = \sqrt{v_x^2 + v_y^2}$ ，速度航跡角為 $\chi = \psi + \beta$ 。定義兩個幾何誤差：
- **徑向誤差（偏離目標圓之距離）**： $e_r = \rho - R^{\ast}$（ $e_r > 0$ 為偏出圓外， $e_r < 0$ 為切入圓內）
- **航跡切向誤差（速度向量與圓周切線之夾角）**： $e_{\chi} = \mathrm{wrap}(\psi + \beta - \chi_{\mathrm{tan}})$（ $e_\chi > 0$ 表示速度向量指向圓內， $e_\chi < 0$ 指向圓外）

透過向量投影可嚴格推導出**與圓周位置 $\theta$ 完全無關（Rotation-Invariant）**的精確誤差運動學：

$$
\dot e_r = -V \sin(e_\chi)
$$

$$
\dot e_\chi = r + \dot{\beta} - \frac{V \cos(e_\chi)}{R^{\ast} + e_r}
$$

其中 $\dot{\beta} = \frac{v_x \dot v_y - v_y \dot v_x}{v_x^2 + v_y^2}$ 。在穩態定圓平衡點（ $e_r = 0,\thinspace e_{\chi} = 0,\thinspace \dot{\beta} = 0$ ）時，上式精確滿足 $\dot e_r = 0$ 與 $\dot e_{\chi} = r^{\ast} - V^{\ast}/R^{\ast} = 0$ 。

### 3.3 偏離圓周時的物理修正機理（外拋 vs 內切）
將 3 維車體動態與 2 維極座標誤差合併為 **5 維增廣狀態向量** $x_5 = [v_x, v_y, r, e_r, e_{\chi}]^T$ ，其平衡點為定常向量 $x_5^{\ast} = [v_x^{\ast}, v_y^{\ast}, r^{\ast}, 0, 0]^T$ 。所有 5 維控制器（LQR-5D、Linear MPC、NMPC、RL）皆透過耦合協調 $(\delta, F_{x,r})$ 修正軌跡偏離：

| 偏離情境 | 誤差符號 | 所需軌跡修正目標 | 控制器協調 $(\delta, F_{x,r})$ 之物理動作 |
|---|---|---|---|
| **偏出圓外（外拋／半徑過大）** | $e_r > 0$ | 暫時產生 $e_\chi > 0$（讓速度向量略朝圓內收束），使瞬時曲率暫時大於 $1/R^{\ast}$ | **略減反打角**（ $\delta$ 朝向內轉移動，增大 $F_{y,f}$ 提供額外向心力與向內偏航力矩），同時**微調 $F_{x,r}$** 控制車速不過衝並保持側滑角不發散；當 $e_r \to 0$ 時回補反打使 $e_\chi \to 0$ 。 |
| **切入圓內（內切／半徑過小）** | $e_r < 0$ | 暫時產生 $e_\chi < 0$（讓速度向量略朝圓外擴張），避免越捲越緊導致 Spin-out | **加大反打角**（減小向內側向力、抑制過度偏航增長），並**協調減小或穩住 $F_{x,r}$** 釋放後輪側向抓地力以撐住車尾、防止自旋，將軌跡平順帶回 $R^{\ast}$ 。 |

### 3.4 階段驗證策略（先 3D 再 5D）
於 `P3` 先實作 **LQR-3D** 作為「僅穩姿態、不修軌跡」對照組，再開啟 **LQR-5D** 作為「含圓周修正」基準組，直接用實驗證明：(1) 5 維極座標回授確實能把偏離圓軌的車輛拉回定圓；(2) 權重配置必須在「姿態優先穩定」與「軌跡回歸速度」間取得平衡（若 $Q_{e_r}$ 過大，會逼迫車輛為急著回線而破壞穩態反打平衡）。

---

## 四、具體測試條件規格（回應老師建議 #2）

所有控制器（LQR、Linear MPC、NMPC、RL）於實驗四～七**強制共享**以下測試環境規格：

| 設定類別 | 統一規格 | 選擇理由 |
|---|---|---|
| **物理積分** | 固定步長 RK4，`dt_sim = 0.002 s`（500 Hz） | 兼顧大側滑角非線性數值精度與 Simulink／PyTorch 精確對齊 |
| **控制採樣** | `Ts = 0.02 s`（50 Hz），零階保持（ZOH） | 符合實車車輛穩定控制常見週期，同時給 NMPC 合理的線上求解視窗參考 |
| **Skidpad 幾何與名義工況（ADR-009 / ADR-012）** | 基準 $R^{\ast} = 25\text{ m}$（直徑 50 m）、**名義甩尾車速 $V^{\ast} = 15.0\text{ m/s}$**（ $r^{\ast} = 0.600\text{ rad/s}$ 、 $\mu_{\mathrm{scale}}=1.0$ 、 $a_c = 9.00\text{ m/s}^2 = 0.917g$ ）；同向心加速度匹配泛化 $(R=20\text{ m}, V=13.42\text{ m/s})$ 與 $(R=30\text{ m}, V=16.43\text{ m/s})$ | P2（Exp 3）嚴格證明在乾地 Option B 輪胎下，反打穩態甩尾平衡點僅存在於鞍結分岔區間 $a_c / (\mu_r g) \in [0.805, 0.900]$ ；於 $V^{\ast}=15.0\text{ m/s}$ 下 $a_c/(\mu_r g)=0.841$ 更接近分岔中心，前後輪側偏角 $\alpha_f^{\ast}=+2.65^\circ$ 、 $\alpha_r^{\ast}=+15.62^\circ$ 皆嚴格落於官方 MF52 $\pm 18.56^\circ$ 驗證域內（餘裕達 $2.94^\circ$ ，較 $14.9\text{ m/s}$ 擴大近 3 倍），且 IEEE 整數規格俐落（ $V=12\text{ m/s}$ 保留為實驗二開迴路與濕滑對照基準） |
| **單次模擬時長** | $T = 20\text{ s}$（1,000 控制步） | 足夠涵蓋「初始收斂 → 穩態量測 → 擾動注入 → 恢復整定 → 穩態驗證」全過程 |
| **失控終止判定** | $\lvert\beta\rvert > 70^\circ$ 或 $\lvert e_r\rvert > 6.0\text{ m}$ 或 $v_x < 2.0\text{ m/s}$ | 明確界定 Spin-out、嚴重脫離場地與停滯失效 |
| **恢復成功／整定時間 $T_{\mathrm{rec}}$** | 擾動後重新進入且連續維持 $\ge 1.5\text{ s}$ ： $\lvert e_\beta\rvert \le 2.0^\circ$ 、 $\lvert e_r\rvert \le 0.50\text{ m}$ 、 $\lvert e_\chi\rvert \le 3.0^\circ$ 、 $\lvert r - r^{\ast}\rvert \le 0.08\text{ rad/s}$ | 避免僅短暫穿過平衡點就被誤判為「恢復成功」 |

### 實驗一至實驗七測試矩陣與預期結果

| 實驗 | 測試條件設計 | 預期結果與驗證重點 |
|---|---|---|
| **實驗一（已完成）** | MF52 235/45R18 @ 4,300 N，純側偏 0°–40° 與不同 $F_x$ 摩擦圓曲線 | 驗證簡化 Pacejka 捕捉線性段與飽和峰值特性，以及 $F_x$ 壓縮可用 $F_y$ 的耦合效應 |
| **實驗二** | 開迴路固定 $\delta = +8^\circ$ 、 $V_0 = 12\text{ m/s}$ ，掃描 $F_{x,r} \in \lbrace 0.1, 0.4, 0.7, 0.9\rbrace \thinspace \mu F_{z,r}$ | 低 $F_{x,r}$ 呈穩定過彎；高 $F_{x,r}$ 觸發後輪飽和、 $\lvert\beta\rvert$ 快速增長並進入 Oversteer／Spin-out |
| **實驗三** | 基準 $(R^{\ast}=25\text{ m}, V^{\ast}=15.0\text{ m/s}, \mu_{\mathrm{nom}})$ 求解平衡點；掃描 $V \in [8,16.5]$ 、 $R \in [15,35]$ 、 $\mu_{\mathrm{scale}} \in [0.50, 1.15]$（含 $V=12\text{ m/s}$ 濕滑對照）；3D/5D 解析線性化 | 精確測得反打甩尾存在區間 $a_c/(\mu_r g) \in [0.805, 0.900]$ ，基準點具備穩定正常過彎與不穩定鞍點甩尾兩支，且 3D/5D 均完全可控制 |
| **實驗四** | 小初值偏移（ $\Delta\beta_0 = \pm 3^\circ$ 、 $\Delta e_{r,0} = \pm 0.5\text{ m}$ ），評測 $t \in [5, 20]\text{ s}$ 穩態誤差；另做 $e_{r,0} = \pm 3\text{ m}$ 偏離回歸測試（含 LQR-3D vs 5D 對照） | LQR-3D 姿態穩定但圓心漂移；5D 四控制器皆可貼合定圓，LQR/MPC 穩態誤差趨近零，RL 可能有極小穩態殘差但平滑可控 |
| **實驗五 A（RoA 網格）** | 2D 初始擾動網格： $\Delta\beta_0 \in [-30^\circ, +30^\circ]$（每 5°）× $\Delta r_0 \in [-1.2, +1.2]\text{ rad/s}$（每 0.2 rad/s），共 13×13 = 169 點 | 預期成功恢復區域面積（RoA）：**LQR < Linear MPC < NMPC ≈/< RL**；呈現線性模型在大側滑角失效之清晰邊界 |
| **實驗五 B（中段衝擊）** | 穩態跑至 $t = 5\text{ s}$ 施加瞬時 $(\Delta\beta, \Delta r)$ 衝擊（分「加劇自旋」與「打散側滑」兩組代表工況） | 量化比較各控制器之 $T_{\mathrm{rec}}$ 、最大 $\lvert\beta\rvert$ 偏差與控制輸入變化量（展示反打與收油協同動作） |
| **實驗六 A（固定 μ 失配）** | 控制器維持名義 $\mu_{\mathrm{nom}}$ ，真實 Plant 測試主工況 $\mu / \mu_{\mathrm{nom}} \in \lbrace 0.70, 0.85, 1.00, 1.15\rbrace$（另加分岔帶診斷工況 $\lbrace 0.95, 1.05\rbrace$ ） | 固定模型控制器（LQR/LMPC/NMPC）隨 μ 偏離出現穩態偏移甚至低 μ 無法收斂至目標帶；含 DR 與歷史觀測之 RL 展現較寬的 μ 存活帶 |
| **實驗六 B（中途低 μ 斑塊）** | 穩態跑至 $t = 6\text{ s}$ ，全車真實 μ 驟降 30%（`0.70`）持續 1.5 s 後恢復 | 檢驗遇突發濕滑斑塊時之動態救車與恢復能力，凸顯模型失配下 NMPC 與 DR-RL 之行為差異 |
| **實驗六 C（前後軸分時短坑洞／純後軸降 μ，ADR-013）** | (1) `6C_staggered_pothole`：前軸 `[6.00, 6.20] s` 降 50%，經軸距延遲 $\Delta t = L/V^{\ast} = 0.19\text{ s}$ 後，後軸 `[6.19, 6.39] s` 降 50%；(2) `6C_rear_axle_drop`：前軸維持 `1.0`，純後軸 `[6.00, 6.30] s` 驟降 50% | 在 3-DOF 單車模型下以 100% 物理自洽方式模擬局部短坑洞／金屬伸縮縫衝擊；對比前後軸分時反向偏航衝擊互相抵銷 vs 純後軸單軸失抓誘發之強烈甩尾過衝 |
| **實驗七（RL 同場比較）** | 匯出 RTX 5090 訓練之 RL 策略回 Simulink，完整重跑實驗四～六＋三組消融（無歷史／固定 μ／DR＋歷史） | 展示 RL 推論速度逼近 LQR（微秒級）、大擾動與未知 μ 適應力具優勢，同時客觀揭露其離線訓練成本與微幅穩態誤差 |

---

## 五、各步驟工具選型與理由（含本機環境實測核實）

經實測核對本機硬體與軟體環境：
- **MATLAB / Simulink（已安裝於本機，可直接 CLI 批次執行）**：`/usr/local/MATLAB/R2026a/bin/matlab -batch`，實測 `ver` 確認已安裝 **MATLAB 26.1、Simulink 26.1、Vehicle Dynamics Blockset 26.1（含 Extended Tire Features 26.1.3）、Symbolic Math Toolbox 26.1、Simscape 26.1、Simscape Multibody 26.1**；**未安裝** Control System Toolbox（`dlqr`）、Optimization Toolbox（`fsolve`/`quadprog`）與 Model Predictive Control Toolbox（`mpc`/`nlmpc`）。既有 S1 專案位於 `/data/autonomous-drifting/`。
- **GPU / Python（本機）**：NVIDIA RTX 5090、`uv`、以及已預載之 Docker 映像 `pytorch/pytorch:2.7.1-cuda12.8-cudnn9-runtime` 與 `wheeledlab-sim45:hardened-torch271`。

因應本機**實際已安裝之 MATLAB 工具箱組合**，各步驟工具選型定案如下（確保完全不踩缺 Toolbox 報錯的坑）：

| 階段／任務 | 選定工具 | 選擇理由 | 替代方案與不採用原因 |
|---|---|---|---|
| **S1 輪胎模型與前／後輪載荷擬合** | **本機 MATLAB R2026a**（Vehicle Dynamics Blockset + base MATLAB `fminsearch`） | 與 `/data/autonomous-drifting/` S1 既有 14/14 測試基準完全相容，可直接重跑與擴充 | 不改寫至其他輪胎庫，保持來源一致 |
| **S2–S3 整車模擬、平衡點求解與 3D/5D 線性化** | **本機 MATLAB R2026a**（Base MATLAB Damped Newton-Raphson + **Symbolic Math Toolbox** 解析 Jacobian） | 本機已安裝 Symbolic Math Toolbox，可直接推導 100% 精確解析 Jacobian $(A, B)$ 並以阻尼牛頓法求殘差 $< 10^{-10}$ 之平衡點，完全不依賴未安裝的 Optimization Toolbox | 不使用 `fsolve`（本機無 Optimization Toolbox） |
| **Tier 1：LQR 與 Linear MPC ＋ 統一 Simulink 評測台** | **本機 MATLAB / Simulink R2026a**（Base MATLAB 自寫 DARE 離散 Riccati 求解器 + Base MATLAB ADMM / Active-Set QP 求解器） | DARE 僅需 ~20 行矩陣疊代／Schur 分解（與 `dlqr` 精度達 $10^{-12}$ ）；小型 2 輸入 × 25 步稠密 QP 用純 Base MATLAB ADMM／Active-Set 單步僅 < 1 ms，且 100% 原生相容 Simulink、零額外授權依賴 | 不呼叫未安裝的 `dlqr` / `quadprog` / `mpc` |
| **Tier 2：NMPC（P4）** | **本機 MATLAB / Simulink R2026a**（Symbolic Math Toolbox 自動生成精確動力學與 Jacobian `.m` + Real-Time Iteration Gauss-Newton SQP，單步求解純 Base MATLAB QP） | 直接利用本機 Symbolic Math Toolbox 產生精確一階微分，RTI-SQP 結構透明、單步速度快（毫秒級）且 100% 原生執行於 MATLAB/Simulink，無須外掛未安裝的 `nlmpc` | 若純數值有限差分 SQP 易受邊界誤差影響；若有需要亦可輔以 Python CasADi 作為獨立交叉驗證基準 |
| **Tier 3：RL 訓練（P5 / 實驗七）** | **本機 RTX 5090 + PyTorch GPU 向量化環境**（直接執行於本機既有 `pytorch/pytorch:2.7.1-cuda12.8-cudnn9-runtime` Docker 容器） | 3-DOF Pacejka 純張量 RK4 可在 RTX 5090 開 **4,096–8,192 平行環境**，幾分鐘跑完千萬步與多組消融，且不需額外安裝本機系統套件 | **(1) 本機無 MATLAB RL Toolbox**；**(2) 不直接用 WheeledLab MuSHR**：車型與輪胎模型不同，違反公平比較原則 |
| **RL 匯入 Simulink 評測** | **純矩陣 `.mat` 權重 ＋ Simulink `MATLAB Function` block** | 2 層 64 維 MLP（或輕量 GRU）僅需十餘行 Base MATLAB 矩陣乘加，無額外 Toolbox 依賴、數值誤差 `< 1e-6`、單步推論時間精確可測 | 不走跨程序通訊，避免通訊延遲汙染單步計算時間指標 |
| **IEEE 論文排版與向量出圖** | **LaTeX（`IEEEtran` 雙欄模板）＋ MATLAB `exportgraphics(..., ContentType='vector')` 輸出 PDF** | MATLAB R2026a 原生支援高品質向量 PDF 輸出，所有數據表由評測 JSON 自動生成 LaTeX `tabular` 減少手抄錯誤 | Word 排版在大量公式與雙欄跨欄浮動圖表上維護成本高 |

- **統一 `solver_backend` 抽換介面（Batch 1–2 已實作並驗證）**：`solve_equilibrium.m`、`solve_dare_base.m` / `lqr_controller.m`、`solve_qp_base.m` / `linear_mpc.m` 及 `nmpc_controller.m` 均已實作 `opts.solver_backend` 介面，目前啟用 `'base_matlab'`（Base MATLAB + Symbolic Math Toolbox），並預留 `'mathworks_toolbox'` 介面（現階段明確拋出 `'drift:ToolboxUnavailable'`），待後續補裝官方 Toolbox 後即可於 §4.7 直接同場交叉比對。
- **Tier 2 NMPC 實作與實測（P4，ADR-015）**：`controllers/generate_nmpc_dynamics.m` 離線以 Symbolic Math Toolbox 產生 CSE 最佳化純數值函式與 4-substep 精確變分 RK4 Jacobian（`controllers/generated/{nmpc_ct_dyn_gen,nmpc_ct_dyn_jac_gen,nmpc_disc_step,nmpc_disc_step_jac}.m`，線上零符號呼叫）；`controllers/nmpc_controller.m` 嚴格沿用 `config/tier1_weights.json` 凍結權重 $(Q_5, R, P_5, N_p=25)$ ，結合「平衡點附近 1 步多重射擊 RTI（`err_norm < 0.50`）＋ 大擾動自適應 2–4 步 Gauss-Newton SQP（Levenberg-Marquardt 阻尼、Jacobi 等距條件數保護與精確非線性回溯線搜尋）」並呼叫 `solve_qp_base.m`（25 步 ADMM ＋ Mehrotra IPM 精修）。於全套 Exp 4A–6C 共 163,282 控制步實測達 **0 次無解、0 次備援**，單步耗時 Mean `1.911 ms`、Median `1.384 ms`、P95 `4.406 ms`（超時 $>20\text{ ms}$ 比例僅 `0.0006%`），並將 Exp 5A 2D RoA 擴張至 **146/169 (86.39%)**。
- **PyTorch RTX 5090 精度與吞吐量實測（P2.5，ADR-011）**：於 `pytorch/pytorch:2.7.1-cuda12.8-cudnn9-runtime` 實測 4,096 平行環境 5D 極座標 RK4，`float64` CUDA 達 **332,437 ctrl env-steps/s**（3.32M RK4 substeps/s）且與 MATLAB S2 誤差僅 **`2.31e-13`**；與 `float32` CUDA（331,167 env-steps/s）相比**零吞吐量懲罰**，故 `DriftEnvTorch` 預設採 `float64` 物理積分＋`float32` 神經網路觀測轉換。
- **Tier 3 RL（PPO 完整 2×2 消融、嚴格獨立驗證選模與純 JSON 匯出，P5，ADR-016 / ADR-019 / ADR-020）**：`python/train_rl_ppo.py` 於 RTX 5090 開啟 4,096 平行環境完成 2×2 控制變因消融（`RL-Base` / `RL-Hist` / `RL-DR` / `RL-DR-Hist`，每組 3 種子、每種子 `19.66M` 步、約 `240–262 s/seed`），採 9D 旋轉不變極座標觀測框架（零世界座標）、`K_hist = 6` 歷史堆疊（54D，提供短時域動力學上下文以補償抓地力變化）、`tanh` 有界平滑增量動作與平滑懲罰、貼圓門控高斯平衡獎勵、訓練期特權 Critic（輸入 $[\mu_f, \mu_r]$ ），以及與 Exp 4A–6C 及 Exp 8 零重疊之 **161 點離網格獨立驗證選模**。`python/export_rl_policy.py` 輸出已納入版本控制之 `_policy.json`（含權重與 50 步 `f64`/`f32` 參考對齊向量），`controllers/rl_policy_controller.m` 僅以純 Base MATLAB 矩陣乘加與 `tanh` 推論（零 Deep Learning / RL Toolbox 依賴），`RL-DR-Hist` 匯出 `f64` 差 $\delta = 2.8\times 10^{-17}\text{ rad}$ / $F_{x,r} = 9.1\times 10^{-13}\text{ N}$、`f32` 差 $5.4\times 10^{-9}\text{ rad}$ / $3.3\times 10^{-5}\text{ N}$、Simulink `drift_eval_harness.slx` 重播相同控制命令之 8D 軌跡誤差 `1.44e-15`、桌面 CPU 單步推論 Mean `0.0070 ms`（17 案同組，P95 `0.0080 ms`）。

---

## 六、IEEE 雙欄論文結構規劃與視覺規範

為確保實驗紀錄能無縫轉換為最終 **IEEE 雙欄論文（`IEEEtran`, 6–8 頁）**，預先規劃章節與版面預算如下：

### 6.1 章節結構對應表
1. **Abstract & Index Terms**（~200 字）：點出大側滑角輪胎飽和問題、3-DOF Pacejka + 5 維極座標 Skidpad 架構、四控制器同場比較核心量化結論。
2. **Section I. Introduction**（~0.8 頁）：主動安全與極限操駕動機、穩態甩尾研究意義、現有文獻缺口與本文四項貢獻（特別呼應「統一極座標路徑修正」與「模型式 vs 學習式同源公平對照」）。
3. **Section II. Nonlinear Vehicle and Tire Modeling**（~1.0 頁）：3-DOF 單車方程、精確 `atan2` 側偏角、MF52 簡化 Pacejka 擬合與含底限摩擦圓、**Table I（完整車體與輪胎參數及出處）**、**Fig. 1（S1 輪胎純側偏與摩擦圓曲線）**。
4. **Section III. Steady-State Drift Equilibria and Stability Analysis**（~0.9 頁）：平衡點求解條件、5 維極座標誤差運動學推導與圓軌跡修正物理說明、局部線性化與特徵值分析、**Fig. 2（平衡點隨 $V, R, \mu$ 變化與極座標幾何示意）**。
5. **Section IV. Control Strategies**（~1.2 頁）：四控制器統一約束與設計——(A) LQR（含 3D vs 5D）、(B) Linear MPC、(C) NMPC、(D) 同源 GPU 訓練之 DR-RL（含極座標觀測、增量平滑動作、失穩出生與 μ 隨機化）。
6. **Section V. Simulation Setup and Comparative Results**（~2.2 頁）：統一測試協議、**Fig. 3（實驗二開迴路與 LQR-3D vs 5D 偏離圓軌修正對比）**、**Fig. 4（實驗四穩態時域波形）**、**Fig. 5（實驗五 A 四控制器 2D RoA 穩定域對比，跨雙欄 `figure*`）**、**Fig. 6（實驗六 μ 失配與中途突降響應）**、**Table II（四控制器九項指標總表，跨雙欄 `table*`）**、**Table III（RL 消融與訓練成本表）**。
7. **Section VI. Discussion and Limitations**（~0.5 頁）：模型式 vs 學習式之工程權衡（精度 vs 計算時間 vs 未知 μ 適應）、固定載荷假設限制，以及延伸至 3D 物理引擎／實車（F1TENTH／FSAE）的 Sim2Real 展望。
8. **Section VII. Conclusion**（~0.3 頁）＋ **References**（15–20 篇精選文獻：Pacejka、Hindiyeh & Gerdes、Velenis、Goh & Gerdes、WheeledLab 等）。

### 6.2 統一製圖規範（確保直接可用於 IEEE 雙欄）
- **版面寬度**：單欄圖 `3.5 in (88.9 mm)`；跨雙欄圖 `7.16 in (181.9 mm)`。
- **字體與線寬**：匯出為向量 PDF（字體內嵌），縮放至實際欄寬後座標軸標籤與圖例字級 **≥ 8 pt**，主曲線線寬 `1.2–1.5 pt`，網格淡灰虛線。
- **全論文固定控制器配色（色盲友善 Okabe-Ito 風格）**：
  - 參考目標／平衡點：黑色虛線 `#222222`
  - **LQR**：深藍 `#0072B2`
  - **Linear MPC**：橘色 `#E69F00`
  - **NMPC**：藍綠 `#009E73`
  - **RL**：紫紅 `#CC79A7`（或磚紅 `#D55E00`）

---

## 七、決策變更日誌（Living ADR Log）

> 後續實驗中若有參數微調、求解器更換或獎勵更新，皆按時間序追加於此表，保留完整可追溯性。

| 日期 | 編號 | 變更／定案項目 | 決策內容與原因 | 影響範圍 |
|---|---|---|---|---|
| 2026-11-29 | ADR-001 | 車體基準參數定案 | 採用 D-segment RWD 房車基準（ $m=1750\text{ kg}$ 、 $I_z=2875\text{ kg}\cdot\text{m}^2$ 、 $l_f=1.40\text{ m}$ 、 $l_r=1.45\text{ m}$ ），使單輪靜載荷與 S1 4,300 N 誤差 < ±2% 且具明確真實車與 MathWorks 依據 | P0–P6、IEEE Table I |
| 2026-11-29 | ADR-002 | 圓軌跡偏離修正架構 | 統一採用旋轉不變 5 維極座標誤差 $[v_x, v_y, r, e_r, e_{\chi}]$ ，並於 P3 以 LQR-3D vs 5D 對照驗證其必要性 | P1–P5、IEEE Sec III–V |
| 2026-11-29 | ADR-003 | 嚴格分層推進策略 | 依老師建議強制先完成 Tier 1（LQR vs Linear MPC），再進入 Tier 2（NMPC）與 Tier 3（RL）；第 9 節物理擴充改列 Tier 4 選擇性延伸 | P3–P6 排程 |
| 2026-11-29 | ADR-004 | RL 接軌架構 | 捨棄直接用 WheeledLab PhysX 或慢速 Simulink RL Toolbox 訓練，改採 RTX 5090 PyTorch 同源 3-DOF Pacejka GPU 訓練後匯出 `.mat` 回 Simulink 同場評測 | P2.5、P5、IEEE Sec IV-D & V |
| 2026-11-29 | ADR-005 | 車型級距與文件用語定案 | 依實車級距統一改稱「D-segment **中型**後驅運動房車（對標 BMW G20 330i RWD 與 MathWorks Mid-size passenger car）」，並將所有跨模組介面與參數規格用語統一為「固定數值檔／通訊格式／介面格式／規格」 | 全專案文件 DOC-01～03 |
| 2026-11-29 | ADR-006 | 本機 MATLAB R2026a 與既有 S1 專案實測盤點 | 核實本機 `/usr/local/MATLAB/R2026a/bin/matlab` 可直接執行且 `/data/autonomous-drifting/` 已保存完整 S1 四係數；同步確認本機無 Control/Optimization/MPC Toolbox，故將 S3–S6 求解器定案為 Base MATLAB + Symbolic Math Toolbox 原生實作，無須外掛未授權工具箱 | P0–P6、MATLAB 控制器實作 |
| 2026-11-29 | ADR-007 | 鎖定選項 B 前後輪載荷擬合與 Docker 優先原則 | 拍板採 50.9/49.1 配重（前 4,367.2 N / 後 4,216.6 N）並各自以本機 MF52 擬合四係數（零載荷外推）；Python/PyTorch 端統一優先使用本機既有 `pytorch/pytorch:2.7.1-cuda12.8-cudnn9-runtime` Docker 容器（加 `--user $(id -u):$(id -g)` 保留檔案權限）以確保 RTX 5090 CUDA 12.8 相容與環境隔離 | P0、P2.5、P5 |
| 2026-11-29 | ADR-008 | 分批停靠策略與官方 Toolbox 交叉比較規格 | 為避免單次長任務因 token 額度耗盡而半途強制中斷，將首波執行停靠點定於 `Gate P3（Tier 1 結案）`；同時規定所有控制器實作保留 `solver_backend` 抽換介面，待後續補裝 MathWorks Control / Optimization / MPC Toolbox 後，正式執行「自寫 Base MATLAB 求解器 vs 官方 Toolbox」數值與速度差異對照 | P3–P6、DOC-03 §4.7 |
| 2026-11-29 | ADR-009 | 鎖定名義穩態甩尾工況 `V* = 14.9 m/s` (`R* = 25.0 m, mu_scale = 1.0`) | S3 嚴格證明在 Option B 乾地輪胎下，反打穩態甩尾平衡點僅存在於鞍結分岔區間 $a_c/(\mu_r g) \in [0.805, 0.900]$（`V=12 m/s, R=25 m, mu=1.0` 僅具穩定正常過彎解）；提升至 `V*=14.9 m/s`（`r*=0.596 rad/s`）可保留 `vehicle_params.json` 不變，且使 $\alpha_f^{\ast}=+2.58^\circ$ 、 $\alpha_r^{\ast}=+17.52^\circ$ 皆嚴格落於官方 MF52 $\pm 18.56^\circ$ 域內；`test_protocol.json` 升版至 `v1.1`，泛化半徑 `R=20, 30 m` 採同 $a_c$ 匹配速度 `13.33, 16.32 m/s`，Exp 6A 增列 `{0.95, 1.05}` 診斷點 | P2–P6、DOC-02 §4、DOC-03 |
| 2026-11-29 | ADR-010 | Tier 1 共用權重與 Base MATLAB 求解器定案 | 鎖定 `config/tier1_weights.json (v1.0)` 共用 Bryson 權重： $Q_5 = \mathrm{diag}([1, 2, 25, 1, 40])$ 、 $Q_3 = Q_5(1:3,1:3)$ 、 $R = \mathrm{diag}([5.0, 5.0\times 10^{-8}])$ 、 $N_p = 25$（ $T_s = 0.02\text{ s}$ ）；LQR 採自寫 DARE（殘差 $2.50\times 10^{-16}$ ），Linear MPC 採預分解 Cholesky + ADMM / Mehrotra IPM 稠密 QP（無約束與 LQR-5D 誤差 $< 10^{-5}$ 、153,107 步 0 次無解） | P3、Gate P3、Fig. 3–5 |
| 2026-11-29 | ADR-011 | PyTorch `DriftEnvTorch` 採 `float64` 物理積分＋`float32` 觀測介面 | RTX 5090 上 4,096 環境 `float64` 與 `float32` 吞吐量幾乎相同（332k vs 331k ctrl steps/s），而 `float64` 可維持 `2.31e-13` MATLAB 數值等價（遠優於 `1e-5`），故 P5 RL 訓練預設採 `float64` 物理更新並於輸出觀測時轉 `float32` | P2.5、P5 |
| 2026-11-29 | ADR-012 | 名義穩態甩尾車速定案微調為 `V* = 15.0 m/s`（`test_protocol.json v1.2`）並完成 Gate P3 簽核 | 將名義車速由 `14.9` 升級至整數規格 `15.0 m/s`（ $r^{\ast}=0.600\text{ rad/s}$ 、 $a_c=9.00\text{ m/s}^2=0.917g$ 、 $a_c/(\mu_r g)=0.841$ ），使後輪平衡側偏角 $\alpha_r^{\ast}=15.62^\circ$ 距官方 MF52 $\pm 18.56^\circ$ 上限餘裕由 `1.03°` 擴大至 `2.94°`（近 3 倍）、分岔位置更居中，泛化配對同步更新為 `(20 m, 13.42 m/s)` 與 `(30 m, 16.43 m/s)`；同步重算 `equilibrium_spec.json` 與 `tier1_weights.json` DARE 增益，修正 `solve_qp_base.m` IPM 未縮放殘差中止條件（使全數 50/50 單元測試通過）與 IEEE `Fig. 1–5` 視覺瑕疵 | P2–P6、DOC-01～03、Batch 1 Git 存檔 |
| 2026-11-29 | ADR-013 | 新增前後分軸局部坑洞降 μ 測試 `Exp 6C`（`test_protocol.json v1.3`）並釐清 5D 極座標與 3-DOF 單輪邊界 | (1) 於 DOC-02 §3.1 正式記錄 5D 狀態 $[v_x,v_y,r,e_r,e_{\chi}]$ 與側滑角 $\beta$ 之等價與互補關係；(2) 明載 3-DOF 單車模型無左右輪距（左右單側輪非對稱偏航力矩留待 Section VI / 7-DOF 四輪延伸），並向下相容擴充 `vehicle_tire_axle.m`、`run_closed_loop_sim.m` 與 `drift_env_torch.py` 支援分軸 $[\mu_{\mathrm{scale},f}, \mu_{\mathrm{scale},r}]$ ；(3) 凍結 Exp 6C 兩組子情境（3.0 m 分時坑洞 `0.19 s` 軸距延遲、4.5 m 純後軸 `-50%` 失抓衝擊）並完成 Tier 1 實測與 `test_eval_harness.m` 單元驗證（51/51 通過） | P1–P6、DOC-01～03、MATLAB & PyTorch 雙平台 |
| 2026-11-29 | ADR-014 | `/swarm` 之 `monitor` 模型與生命週期規範 | 日後執行 `/swarm` 若需啟用 `monitor` 看門狗，**一律固定使用 `Hydrogen (Low)`**，嚴禁將 `monitor` 切換至 Claude（Sonnet／Opus）等高成本額度池模型；且每批任務到達停靠點（Gate）時必須立即 `kill monitor`，避免背景定時器跨批空轉消耗額度 | 後續所有 `/swarm` 批次執行 |
| 2026-11-29 | ADR-015 | Tier 2 符號變分 RK4 + 自適應 RTI/SQP NMPC 定案（沿用 Tier 1 凍結權重） | 以離線 Symbolic Math Toolbox 自動產生純數值 4-substep 變分 RK4 動力學與精確 Jacobian（線上零符號呼叫），嚴格沿用 `config/tier1_weights.json` 凍結 $(Q_5, R, P_5, N_p=25)$ 以確保與 LQR-5D / Linear MPC 完全同權重公平對照；平衡附近採 1 步多重射擊 RTI（~1.4 ms）、大擾動採 2–4 步 Gauss-Newton SQP＋LM 阻尼＋精確非線性回溯線搜尋＋`solve_qp_base.m`（保留 `'mathworks_toolbox'` `nlmpc` 介面）。實測 163,282 步 0 無解、RoA 達 **146/169 (86.39%)**，同時客觀揭示固定名義 $\mu$ 預測模型於 Exp 6A $\mu=0.70$ 發生 $t=3.20\text{ s}$ 越界退出之物理限制 | P4、Gate P4、Fig. 4–6、Table II |
| 2026-11-29 | ADR-016 | Tier 3 PPO 三組消融防踩坑架構、非對稱 Critic、純 Level-5 `.mat` 匯出與 `K=6` 歷史隱式摩擦辨識 | 針對 WheeledLab 前導教訓設計三組嚴格消融（`RL-Base` / `RL-DR` / `RL-DR-Hist` × 3 種子、4,096 環境、`19.66M` 步/種子）：採 9D 旋轉不變極座標觀測、`tanh` 有界平滑增量動作與變化率懲罰、貼圓門控高斯平衡獎勵、訓練期特權非對稱 Critic $[\mu_f, \mu_r]$ ，並以無外部依賴純 Level-5 `.mat` 寫入器匯出權重至純 Base MATLAB/Simulink 執行（PyTorch↔MATLAB 差 `4.55e-13`、Simulink 8D 閉迴路差 `6.66e-16`、CPU 推論 `0.0072 ms`）。（註：初版採測試集選模紀錄；已於 2026-12-02 依 ADR-019 升級為 161 點互斥獨立驗證集重訓，最新單盲數據見 ADR-019 與 DOC-03 §4.6） | P5、Gate P5、Fig. 4–6、Table II–III |
| 2026-11-30 | ADR-017 | Exp 8 跨半徑 Zero-Shot 泛化、互動展示網站與全英文 `IEEEtran` 雙欄完稿 | (1) 新增 `opts.override_eq` 於 `rl_policy_controller.m`，以 $R^{\ast}=25\text{ m}$ 凍結權重於 $R^{\ast}\in\lbrace 20,30\rbrace \text{ m}$ 達成 **20/20 Zero-Shot 通關**（生成 `Table IV`）；(2) 建置零後端靜態互動重播網站 `web/`（9 場景 × 37 條 25 Hz 實測軌跡＋169 點 2D RoA 互動探測）；(3) 於 `texlive/texlive:latest-medium` Docker 容器內完成全英文 `IEEEtran` 雙欄 PDF（`paper/main.pdf`，0 Warning / 0 Overfull）並附跨平台 Obsidian 編譯腳本 `paper/build_paper.sh` | Exp 8、P6、Table IV、`web/`、`paper/` |
| 2026-11-30 | ADR-018 | §4.7 官方 MathWorks Toolbox 交叉審計定案 | 本機補齊 Control System / Optimization / MPC Toolbox 後實跑 `run_exp09_toolbox_audit.m`（並為 `quadprog` 加入 `persistent` 選項快取以公平計時，同時調整 `test_linear_mpc`/`test_nmpc` 自動相容環境，62/62 PASS）：平衡點 `fsolve` 差 `1.06e-12`（自寫快 `1.8×`）、LQR `dlqr` 差 `8.33e-14` 且 RoA `27/27` 零差（DARE 快 `10.8×`）、Linear MPC `quadprog` 軌跡差 `2.04e-5 m` 且 169 點 RoA `59/59` 零差（自寫快 `~120×`）、NMPC 內層 QP 替換 `quadprog` 零軌跡差；公平縮放 `nlmpc` 於 4B 恢復（自寫快 `118×`）但於 4A 反例未恢復（`max |e_r|=6.23 m`） | §4.7、IEEE Sec IV-G、DOC-03 |
| 2026-12-02 | ADR-019 | 外部審查 5 項嚴謹性全面修正（RL 獨立驗證重訓、梯形 RoA 面積、 $C^0/C^\infty$ 精確敘述、§4.7 反例、文獻精準歸類） | (1) 修正 `vehicle_tire_axle.m` 摩擦圓 `max` 底限敘述為「全域 $C^0$ 分段平滑、名義箱內嚴格 $C^\infty$ 」；(2) 新增 `eval/compute_roa_area_trapz.m` 以測試域 $[-30^\circ,+30^\circ]\times[-1.2,+1.2]\text{ rad/s}$ 邊界正確加權梯形積分修正面積指標（滿域 `144.0`）；(3) §4.7 補列官方 `nlmpc` 於 Exp 4A `4A_p3deg_p05m` 未恢復反例並將「169 點零差」限縮於 LQR 與 Linear MPC；(4) 重寫 `python/train_rl_ppo.py` 以 161 點與 Exp 4A–6C 零重疊之離網格獨立驗證集選模並於 Docker RTX 5090 全數重訓；(5) 精確區分甩尾領域既有先例與本研究拓展移植之通用理論 | `python/train_rl_ppo.py`、`eval/compute_roa_area_trapz.m`、全套圖表與報告 |
| 2026-12-02 | **ADR-020** | **第二輪 25 項外部審查全面修正（Protocol v1.4 / Schema v1.1、程式缺陷修復、無約束 LMPC 與 2×2 RL 消融、真實後端審計與純 JSON 重現性）** | (1) **#1 修復 `nmpc_controller.m` 覆寫 `qp_opts.solver_backend` 缺陷**並於 Exp 9 執行期斷言確認真實切換官方 `quadprog`（Exp 4 差 `1.74 mm` RMSE / `8.19 mm` 軌跡，自寫快 `4.45×`）；(2) **#2 修復 `train_rl_ppo.py` 逾時截斷 `next_obs_pre_reset` 與重設緩衝區共用張量覆寫缺陷**（新增 `tests/test_ppo_truncation_bootstrap.py` 5/5 PASS）並重訓；(3) **#5 純 JSON 乾淨 Clone 重現性**：`run_exp07_rl.m`、`rl_policy_controller.m`、`test_rl_policy.m` 優先載入已追蹤 `_policy.json`，無 `.mat` 檔下 65/65 MATLAB 測試全過；(4) **#12 修復 Exp 9 `skip_lmpc_roa` 硬寫問題**（改輸出 `roa_recomputed` 旗標）；(5) **#3, #4, #6–#11 升級 Protocol v1.4 / Schema v1.1**：平滑度補算首步 $u_0 \to u_1$ （Exp 4B `+3 m` `RL-DR-Hist` `1.73°/s` 超越 Linear MPC `1.88°/s` 奪冠）、CPU 耗時分列 17 案同組 vs. 186 案全套、恢復採 **Option A 嚴格終點持續 1.5 s 整定**並明確命名「路徑–姿態恢復帶（並列 $V$ RMSE）」、雙平台強制 **500 Hz 子步邊界終止**、新增穩態視窗完整旗標、30 欄 CSV 補齊 `mu_scale_f/r`、分離求解嚴格收斂／MaxIter／SQP 重試／備援遙測；(6) **#17 無約束 Linear MPC 消融**（`27/169` 同 LQR-5D，因果隔離 `+32` 點約束效益）與 **#18 完整 2×2 RL 消融**（補齊 `RL-Hist`：`75.3%` 5A 但 6A `0.85/1.15` 失敗；`RL-DR` `0.6%`；`RL-DR-Hist` `75.7%`＋`5/6` 6A 恢復）；(7) **#13–#16, #19–#25 宣稱邊界與文獻精準化**：改稱「2D 有限時間恢復域」與「數值反打平衡存在視窗」、Fig. 5 與 Table II 分列域內／外插恢復點、補齊雙曲條件與 $V>0, \rho>0$ 條件、分精度分通道報告 `f64`/`f32` 對齊誤差、補入 `[18] Mehrotra (1992)`（DOI `10.1137/0802028`）；英文 `paper/main.pdf` 標注為待下輪同步 | `config/{test_protocol,eval_schema}.json`、`controllers/{nmpc_controller,linear_mpc,rl_policy_controller}.m`、`eval/*`、`python/*`、`experiments/*`、`plotting/*`、`tests/*`、`web/*`、`README.md` 與 `obsidian_workspace/*` |
