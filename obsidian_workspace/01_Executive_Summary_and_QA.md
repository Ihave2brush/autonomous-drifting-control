# 從動機到實驗結果總整理與口試核心 Q&A

> 回到總控台：[00_Dashboard](00_Dashboard.md) ｜ 完整中文報告：[06_Chinese_Full_Report](06_Chinese_Full_Report.md) ｜ 完整數據總帳：[04_Verification_and_Experiment_Log](04_Verification_and_Experiment_Log.md)

---

## 一、研究動機與核心問題
1. **極限操駕控制動機**：傳統車輛穩定系統（ESC）將車輛限制在輪胎線性抓地區內；但在高曲率急彎、濕滑路面或緊急閃避時，後輪容易因複合滑移過飽和而引發劇烈 Power Oversteer 與 Spin-out。**穩態反打甩尾（Steady-State Countersteer Drifting）**刻意將後驅車穩定在開迴路不穩定平衡點上，是檢驗極限控制器的經典基準。
2. **既有文獻缺口**：LQR、Linear MPC、NMPC 與 RL 在過去研究常使用不同車型、簡化 Fiala 輪胎、不同約束與測試條件，缺乏**單一非線性輪胎與統一評測規格（Protocol v1.4 / Schema v1.1）下的公平橫向比較**，尤其在「2D 有限時間恢復域、未知摩擦失配、含首步動作平順度、同組 vs. 全套桌面延遲與跨半徑表現」上的真實取捨尚缺完整基準。

---

## 二、物理建模、平衡點存在視窗與 5D 極座標架構
- **車型與輪胎**：D-segment 中型後驅房車（ $m=1{,}750\text{ kg}$ 、 $I_z=2{,}875\text{ kg}\cdot\text{m}^2$ 、軸距 $L=2.85\text{ m}$ 、配重 50.9/49.1），搭配 MathWorks MF52 `235/45R18` 前後單輪精確靜載荷純側偏擬合（Option B，有效域 $|\alpha|\le 18.56^\circ$ ，零載荷外推）與含 5% 保護底限之摩擦圓複合滑移（ $\epsilon_F=0.05$ ；全域 $C^0$ 分段平滑、名義箱內嚴格 $C^\infty$ ）。
- **旋轉不變 5D 極座標狀態**：於 $\rho = R^{\ast}+e_r > 0$ 且 $V > 0$ 有效域內，定義 $x_5 = [v_x, v_y, r, e_r, e_{\chi}]^\top$ ，同時鎖定車身姿態與圓周位置誤差（避免 LQR-3D 永久圓心漂移）。
- **數值反打平衡存在視窗與 7 項前置可行依據（Exp 3）**：在跑後續所有控制模擬前，先通過 7 道檢查把目標基準釘死在 **$R^{\ast}=25.0\text{ m}, V^{\ast}=15.0\text{ m/s}$**（ $r^{\ast}=0.600\text{ rad/s}, a_c=9.00\text{ m/s}^2=0.917g$ ；排除乾地無反打解的 $V=12\text{ m/s}$ ）：
  1. **平衡殘差**： $\lVert\dot x_3\rVert_{\infty} = 3.16\times 10^{-15} < 10^{-8}$ ，開迴路跑 $0.5\text{ s}$ 漂移 $<10^{-9}$ 。
  2. **反打型態與數值存在視窗**： $\beta^{\ast}=-12.416^\circ, \delta^{\ast}=-6.602^\circ$ ，居中落在數值掃描存在視窗 $a_c/(\mu_r g)\in[0.805, 0.900]$（名義值 `0.841`）；對照正常過彎分支 $\beta^{\ast}=+0.609^\circ, \delta^{\ast}=+6.566^\circ, F_{x,r}^{\ast}=755.0\text{ N}$（開迴路穩定）。
  3. **致動器餘裕**： $|\delta^{\ast}|=6.60^\circ \le 35^\circ$ 、 $F_{x,r}^{\ast}=2{,}480.7\text{ N}$（僅佔後軸抓地力 `27.0%`，留足救車空間）。
  4. **官方輪胎純側偏有效域**： $\alpha_f^{\ast}=+2.65^\circ, \alpha_r^{\ast}=+15.62^\circ$ 皆嚴格落於 MF52 $\pm 18.56^\circ$ 內（具 `2.94°` 餘裕；大擾動越域恢復點於 Exp 5A 透明分列）。
  5. **一階 Jacobian 3D 雙曲鞍點＋非線性實測**： $\lambda(A_3)=\lbrace -12.609, +0.051, +4.264\rbrace \text{ s}^{-1}$（全部 $\mathrm{Re}(\lambda_i)\neq 0$ ，1 穩定＋2 不穩定，時間常數 `0.234 s`、誤差每 `0.16 s` 翻倍；5D 另含 $\pm 0.600i$ 中性圓周平移模態），沿主導不穩定特徵向量加 $10^{-4}$ 微擾實測發散率吻合 $e^{\lambda_u T}$ 。50 Hz 取樣率同時滿足閉迴路頻寬、相位餘裕與致動器單步解析度需求。
  6. **名義點線性化局部能控性**：連續與離散皆滿秩（`3/3`、`5/5`），確認名義點線性化模型具局部能控性（小鄰域雙輸入可鎮定）。
  7. **數值精度驗證**：解析 Jacobian 對有限差分誤差 `2.035e-8`，CW/CCW 鏡像對稱與官方 `fsolve` 交叉一致（`1.06e-12`）。
- **跨平台分精度分通道對齊**：Simulink 8D 開迴路物理差 `2.49e-13`；PyTorch RTX 5090 `float64` 物理差 `2.31e-13`；匯出 `RL-DR-Hist` 策略 `f64` 動作差 $\delta = 2.8\times 10^{-17}\text{ rad}$ 、 $F_{x,r} = 9.1\times 10^{-13}\text{ N}$ ，`f32` 差 $\delta = 5.4\times 10^{-9}\text{ rad}$ 、 $F_{x,r} = 3.3\times 10^{-5}\text{ N}$ ；Simulink 重播相同 RL 控制命令之 8D 軌跡差 **`1.44e-15`**（乾淨 clone 純 JSON 跑通 `65/65` MATLAB 測試）。

---

## 三、Protocol v1.4 統一規格與四大控制策略
- **統一評測升級（Protocol v1.4 / Schema v1.1）**：每一個 **500 Hz（2 ms）RK4 子步**即檢查出局紅線（MATLAB 與 PyTorch 一致）；恢復判準改採**嚴格終點持續整定（Option A）**——須全程存活且至 $t=20\text{ s}$ 終點連續維持 $\ge 1.5\text{ s}$ 於四維**路徑–姿態恢復帶**（不含車速 $V$ ，主表對 Exp 6A 並列 $V$ RMSE）；平滑度含初始動作躍遷 $u_0 \to u_1$ ；30 欄時序 CSV 匯出分軸 `mu_scale_f, mu_scale_r`。
- **模型控制組（LQR-5D / Linear MPC / NMPC）嚴格共用同一組凍結二次型 Cost**：

$$
J = \sum_{k=0}^{N_p-1}\left(\Delta x_k^\top Q_5 \Delta x_k + \Delta u_k^\top R \Delta u_k\right) + \Delta x_{N_p}^\top P_5 \Delta x_{N_p}, \quad N_p=25\ (0.50\text{ s})
$$

  其中 $Q_5=\mathrm{diag}(1,2,25,1,40)$ 、 $R=\mathrm{diag}(5, 5\times 10^{-8})$ 、 $P_5$ 取離散 DARE 解；Linear MPC 另補**無約束消融**確認 `27 → 59 / 169` 全部 `+32` 點皆來自顯式致動器約束。
- **強化學習組（PPO 完整 2×2 消融 × 3 種子，161 點獨立驗證選模）**：修復逾時截斷 `next_obs_pre_reset` 張量共用覆寫缺陷（`test_ppo_truncation_bootstrap.py` 5/5 PASS）後，於相同協議下完成 `RL-Base / RL-Hist / RL-DR / RL-DR-Hist` 四組重訓與純 JSON 匯出。

---

## 四、官方 MathWorks Toolbox 真實後端交叉審計總結（§4.7）
於 MATLAB R2026a 修復 `nmpc_controller.m` 內層後端覆寫與 `skip_lmpc_roa` 硬寫問題後實測（[toolbox_audit_summary.json](../results/exp09_toolbox_audit/toolbox_audit_summary.json)）：
- **平衡點 vs `fsolve`**： $|\Delta x^{\ast}|_\infty = 1.06\times 10^{-12}$ ，自寫殘差小 1,000×（`3.16e-15` vs `3.47e-12`）且快 **1.9×**（`10.84` vs `20.76 ms`）。
- **LQR-5D vs `dlqr`**：`rel|ΔK| = 8.33e-14`，Exp 4 軌跡差 `4.48e-13 m`，169 點恢復域 **27 vs 27（0 差）**，自寫 DARE 快 **19.1×**（`0.120` vs `2.287 ms`）。
- **Linear MPC vs `quadprog`**：Exp 4 軌跡差 **`2.04e-5 m`（0.02 mm）**，169 點恢復域 **59 vs 59（0 差，`roa_recomputed: true`）**，自寫 `solve_qp_base` 快 **`140×`**（`0.0405` vs `5.668 ms`）。
- **NMPC 內層 QP 真實替換 vs `quadprog`**：執行期斷言確認分別走 `base_matlab` 與 `mathworks_toolbox` 後，Exp 4 最大徑向軌跡差為 **`8.19 mm`（`0.00819 m`）**、穩態 RMSE 差 `1.74 mm`（`0.00174 m`）、暫態最大輸入差 `5.089° / 678.7 N`，而自寫內層 QP 快 **`4.45×`**（`1.611` vs `7.171 ms`）。
- **NMPC vs 官方 `nlmpc`（`fmincon`, `MaxIter=40`, 含公平縮放與解析 Jacobian）**：Exp 4B `+3 m` 兩者皆恢復（嚴格終點 `2.70` vs `8.02 s`；SS $e_r$ `0.0226` vs `0.2459 m`；`1.83` vs `226.15 ms`，快 `123.6×`），9 點單步中位數代價差 `4.11%`；但在 **Exp 4A 反例 `4A_p3deg_p05m`** 中，自寫 `0.44 s` 恢復，官方 `nlmpc` 觸發 500 Hz 越界失敗（`max |e_r| = 6.006 m`, `987.68 ms/step`）。

---

## 五、口試高頻 7 大深度 Q&A

### Q0. 怎麼檢查甩尾平衡點是不是鞍點？是用二次式（Hessian）嗎？確認不穩定就代表一定很難控嗎？
- **不是二次式（Hessian），而是動態系統一階線性化（Jacobian）特徵值**：微積分／最佳化針對純量函數看 Hessian 二次式；車輛動力學是微分方程 $\dot{x}=f(x,u)$ ，故在平衡點解析求出 Jacobian $A=\partial f/\partial x$ 後算特徵值（Lyapunov 第一方法）。甩尾點 $\lambda(A_3)=\lbrace -12.609,+0.051,+4.264\rbrace \text{ s}^{-1}$ 全部實部非零（ $\mathrm{Re}(\lambda_i)\neq 0$ ）且正負兼具，為 **3D 雙曲鞍點不穩定**（5D 另含 $\pm 0.600i$ 中性圓周平移模態）。
- **與控制器難度的兩層邏輯**：(1) 鞍點本身直接證明開迴路無法維持，必須使用高頻低延遲閉迴路控制（ $\tau=0.234\text{ s}$ ，誤差每 `0.16 s` 翻倍）；(2) 小擾動下 `LQR-5D` 即可穩住（Exp 4A `4.7 mm`），真正拉開差距的是**鞍點疊加「後輪峰值後非線性＋致動器硬上限＋5D 路徑耦合＋窄數值平衡存在視窗」**。

### Q1. 2×2 RL 消融實驗證實了什麼？為什麼 `RL-Hist` 與 `RL-DR` 各自不足？
- 在修復 PPO 逾時截斷覆寫缺陷並以 161 點零重疊獨立驗證集選模後，完整 2×2 消融清楚拆解因果：
  - **`RL-Base`（無 DR, $K=1$）**：1/3 種子崩潰（單盲 5A `47.3 ± 33.5%`）、Exp 6B 失敗。
  - **`RL-Hist`（無 DR, $K=6$）**：加入 6 步歷史窗後，本次 3 個種子的表現較穩定（3/3 未崩潰、單盲 5A 達 **`75.3 ± 1.7%`** 且 Exp 4A 達 `0.042 m`），但未經摩擦隨機化，故未知 $\mu=0.85$（`0.806 m`）與 $\mu=1.15$（`1.101 m`）均無法收斂（6A 僅 `3/6`，域內恢復僅 `44` 點）。
  - **`RL-DR`（有 DR, $K=1$）**：無記憶面對未知 $\mu$ 陷入 POMDP 保守對沖，名義 Exp 4A 穩態偏圓達 `0.66–0.74 m > 0.50 m`，嚴格終點 5A 暴跌至 **`0.6 ± 0.8%`**（`3/169`），5B/6B/6C 全敗。
  - **`RL-DR-Hist`（有 DR, $K=6$）**：唯有兩者結合才同時拿下低變異名義 5A（`75.7 ± 1.7%`，選中 `127/169` 且域內點數躍升至 **`74` 點**）、全種子通過 5B/6B/6C，以及驗證選中代表種子 **5/6 常數 $\mu$ 雙向收斂**（3 種子為 `4, 5, 4 / 6`；`0.85` 達 `0.329 m`、`1.15` 達 `0.074 m`）。

### Q2. 為什麼 Exp 6A 在 $\mu=0.85$ 與 $1.15$ 時 RL-DR-Hist 的 $V$ RMSE 有 1.16–1.30 m/s？以及 $\mu=0.70$ 為何 NMPC 先出局？
- **物理車速縮放定律（#7）**：固定 $R^{\ast}=25\text{ m}$ 時，向心加速度 $a_c=V^2/R^{\ast}$ 受限於路面抓地力上限 $\mu_r g$ ，故物理可行的穩態甩尾車速必隨 $\sqrt{\mu_{\mathrm{scale}}}$ 縮放（ $V_{\mathrm{phys}}(\mu)\approx 15\sqrt{\mu_{\mathrm{scale}}}$ ）。在 $\mu=0.85$ 下維持原速 `15 m/s` 需 $a_c/(\mu_r g)=0.990 > 0.900$ 物理上不存在反打平衡解！`RL-DR-Hist` 自動調速至 `13.71 m/s`（ $\mu=0.85$ ）與 `16.16 m/s`（ $\mu=1.15$ ），完美落在 $15\sqrt{\mu}$ 上以緊貼 $R^{\ast}=25\text{ m}$ ，因此主表將四維「路徑–姿態恢復帶」與 $V$ RMSE 並列呈現，完全透明。
- **$\mu=0.70$ NMPC 出局機理**：500 Hz 子步偵測於 `t = 3.190 s` 攔截 NMPC 越過 `+6.0 m` 外牆（`e_r = +6.001 m`，姿態 $\beta=-18.87^\circ$ 並未打轉）。因 2-input 無煞車力，NMPC 誤信乾地模型過早補油 `1.70 kN` 使車速仍達 `12.12 m/s`；`RL-DR-Hist` 全程收油（`0.00 kN`）降速至 `11.37 m/s`，守住 `5.969 m` 後拉回 `1.050 m`。

### Q3. 為什麼 Table II 裡 LQR-5D 和 Linear MPC 在 Exp 4A 與 6A 數字一樣，但在 Exp 5A 差兩倍？
- 因為 `Linear MPC` 採平衡點固定線性化（LTI-MPC）且終端權重 $P_5$ 取離散 DARE 解。本輪額外跑的**無約束 Linear MPC 消融**（相同 $N_p=25, Q_5, R, P_5$ 但關閉約束）精確給出 **`27/169`（`22.75/144`）**，與 `LQR-5D` 100% 相同，因果證實 `59/169` 的全部 `+32` 點增益完全來自顯式預測約束。

### Q4. 為什麼沒有單獨做一個 LTV-MPC？
- 我們的 Tier 2 `NMPC` 採 **Adaptive RTI-SQP**：小中誤差時單步沿預測軌跡線性化＋解一次 QP，數學上**已嚴格等價於軌跡型 LTV-MPC**；大擾動時才自動擴展至 2–4 輪 SQP。故四控制器已正交涵蓋 `LQR → LTI-MPC → LTV-MPC / NMPC → RL`。

### Q5. 為什麼模型控制組沒有做 Cost Blending？
- 本研究聚焦單一穩態 Skidpad 分支，為嚴格保持控制變因不混權；RL 組則以連續高斯門控（`g_beta`, `g_er`）實現「大擾動先保姿態 → 貼圓後精細鎖點」的軟混合。Cost Blending 與線上摩擦估測器已列為未來延伸至變曲率賽道的關鍵方向。

### Q6. 補算初始控制指令 $u_0 \to u_1$ 後，控制平順度（Smoothness）有何變化？
- 修正先前漏算首步躍遷的缺陷後，在 Exp 4B (`+3 m`) 中，Linear MPC 轉向速率 RMS 由 `0.71°/s` 升至 **`1.88°/s`**，而 **`RL-DR-Hist` 以 `1.73°/s` 與 `1.30 kN/s` 同時拿下轉向與推力雙通道最平順第一名**；在 Exp 5B-B1 大脈衝中，`RL-DR-Hist` 亦以 **`12.32°/s` / `2.72 kN/s`** 居冠（較 NMPC `31.19°/s` 低 61%），且 17 案平均轉向飽和率僅 `0.04%`。
