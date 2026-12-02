# 從動機到實驗結果總整理與口試核心 Q&A

> 回到總控台：[00_Dashboard](00_Dashboard.md) ｜ 完整中文報告：[06_Chinese_Full_Report](06_Chinese_Full_Report.md) ｜ 完整數據總帳：[04_Verification_and_Experiment_Log](04_Verification_and_Experiment_Log.md)

---

## 一、研究動機與核心問題
1. **極限操駕控制動機**：傳統車輛穩定系統（ESC）將車輛限制在輪胎線性抓地區內；但在高曲率急彎、濕滑路面或緊急閃避時，後輪容易因複合滑移過飽和而引發劇烈 Power Oversteer 與 Spin-out。**穩態反打甩尾（Steady-State Countersteer Drifting）**刻意將後驅車穩定在開迴路不穩定平衡點上，是檢驗極限控制器的經典基準。
2. **既有文獻缺口**：LQR、Linear MPC、NMPC 與 RL 在過去研究常使用不同車型、簡化 Fiala 輪胎、不同約束與測試條件，缺乏**單一非線性輪胎與統一評測規格下的公平橫向比較**，尤其在「2D 穩定域（RoA）、未知摩擦失配、控制平穩性、單步延遲與跨半徑泛化」上的真實取捨尚缺完整基準。

---

## 二、物理建模、平衡點分岔與 5D 極座標架構
- **車型與輪胎**：D-segment 中型後驅房車（ $m=1{,}750\text{ kg}$ 、 $I_z=2{,}875\text{ kg}\cdot\text{m}^2$ 、軸距 $L=2.85\text{ m}$ 、配重 50.9/49.1），搭配 MathWorks MF52 `235/45R18` 前後單輪精確靜載荷擬合（Option B，零載荷外推）與含 5% 保護底限之摩擦圓複合滑移（ $\epsilon_F=0.05$ ；全域 $C^0$ 分段平滑、名義箱內嚴格 $C^\infty$ ）。
- **旋轉不變 5D 極座標狀態**： $x_5 = [v_x, v_y, r, e_r, e_{\chi}]^\top$ ，同時鎖定車身姿態與圓周位置誤差（避免 LQR-3D 永久圓心漂移，並消除世界座標 $(X,Y,\psi)$ 導致 RL 無法換半徑的缺陷）。
- **鞍結分岔窗口與 7 項前置可行依據（Exp 3）**：在跑後續所有控制模擬前，先通過 7 道檢查把目標基準釘死在 **$R^{\ast}=25.0\text{ m}, V^{\ast}=15.0\text{ m/s}$**（ $r^{\ast}=0.600\text{ rad/s}, a_c=9.00\text{ m/s}^2=0.917g$ ；排除一開始乾地無反打解的 $V=12\text{ m/s}$ ）：
  1. **平衡殘差**： $\lVert\dot x_3\rVert_{\infty} = 3.16\times 10^{-15} < 10^{-8}$ ，開迴路跑 $0.5\text{ s}$ 漂移 $<10^{-9}$ 。
  2. **反打型態與分岔視窗**： $\beta^{\ast}=-12.416^\circ, \delta^{\ast}=-6.602^\circ$ ，居中落在乾地存在視窗 $a_c/(\mu_r g)\in[0.805, 0.900]$（名義值 `0.841`）；對照正常過彎分支 $\beta^{\ast}=+0.609^\circ, \delta^{\ast}=+6.566^\circ, F_{x,r}^{\ast}=755.0\text{ N}$（開迴路穩定）。
  3. **致動器餘裕**： $|\delta^{\ast}|=6.60^\circ \le 35^\circ$ 、 $F_{x,r}^{\ast}=2{,}480.7\text{ N}$（僅佔後軸抓地力 `27.0%`，留足救車空間）。
  4. **官方輪胎有效域**： $\alpha_f^{\ast}=+2.65^\circ, \alpha_r^{\ast}=+15.62^\circ$ 皆嚴格落於 MF52 $\pm 18.56^\circ$ 內（具 `2.94°` 餘裕）。
  5. **一階 Jacobian 鞍點不穩定＋非線性實測**： $\lambda(A_3)=\lbrace -12.609, +0.051, +4.264\rbrace \text{ s}^{-1}$（1 穩定＋2 不穩定，時間常數 `0.234 s`、誤差每 `0.16 s` 翻倍；5D 另含 $\pm 0.600i$ 中性圓軌跡模態），沿主導不穩定特徵向量加 $10^{-4}$ 微擾實測發散率吻合 $e^{\lambda_u T}$ 。
  6. **3D/5D 完全能控**：連續與離散皆滿秩（`3/3`、`5/5`），確認雙輸入理論上救得回來。
  7. **數值精度驗證**：解析 Jacobian 對有限差分誤差 `2.035e-8`，CW/CCW 鏡像對稱與官方 `fsolve` 交叉一致（`1.06e-12`）。
- **跨平台機器精度對齊**：Simulink 8D 等價誤差 `2.49e-13`；PyTorch RTX 5090 `float64` 4,096 環境吞吐達 `332,437 ctrl steps/s`、誤差 `2.31e-13`；RL 純 Level-5 `.mat` 匯出回 MATLAB/Simulink 閉迴路誤差達 `6.66e-16`。

---

## 三、統一目標函數與四大控制策略
- **模型控制組（LQR-5D / Linear MPC / NMPC）嚴格共用同一組凍結二次型 Cost**：

$$
J = \sum_{k=0}^{N_p-1}\left(\Delta x_k^\top Q_5 \Delta x_k + \Delta u_k^\top R \Delta u_k\right) + \Delta x_{N_p}^\top P_5 \Delta x_{N_p}, \quad N_p=25\ (0.50\text{ s})
$$

  其中 $Q_5=\mathrm{diag}(1,2,25,1,40)$ 、 $R=\mathrm{diag}(5, 5\times 10^{-8})$ （Bryson 尺度化）、 $P_5$ 取離散 DARE 解；顯式致動器限制 $|\delta|\le 35^\circ$ 、 $|\dot\delta|\le 90^\circ/\text{s}$ 、 $F_{x,r}\in[0,8500]\text{ N}$ 、 $|\dot F_{x,r}|\le 15\text{ kN/s}$ 。
- **強化學習組（PPO 三消融 × 3 種子，嚴格 161 點獨立驗證選模）**：9D 旋轉不變正規化誤差觀測＋ $K_{\mathrm{hist}}=6$ 歷史堆疊（54D）、有界增量 `tanh` 動作、非對稱特權 Critic $[\mu_f,\mu_r]$ 、嚴格正值三層門控 Laplace-Gaussian 獎勵＋二階平滑懲罰 `p_smooth`（`0.015||a||² + 0.030||a - a_prev||²`）；早停與跨種子選模皆僅看與 Exp 4A–6C 零重疊之 161 點離網格驗證集，所有主表分數皆為單盲評測。

---

## 四、官方 MathWorks Toolbox 交叉審計總結（§4.7）
於 MATLAB R2026a 補齊 Control System / Optimization / MPC Toolbox 後同條件實測（[toolbox_audit_summary.json](../results/exp09_toolbox_audit/toolbox_audit_summary.json)）：
- **平衡點 vs `fsolve`**： $|\Delta x^{\ast}|_\infty = 1.06\times 10^{-12}$ ，自寫阻尼牛頓殘差小 1,000×（`3.16e-15` vs `3.47e-12`）且快 **1.8×**（`10.57` vs `19.23 ms`）。
- **LQR-5D vs `dlqr`**：`rel|ΔK| = 8.33e-14`，Exp 4 軌跡差 `4.48e-13 m`，169 點 RoA **27 vs 27（0 差）**，自寫 DARE 快 **10.8×**（`0.172` vs `1.853 ms`）。
- **Linear MPC vs `quadprog`**：Exp 4 軌跡差 **`2.04e-5 m`（0.02 mm）**，169 點 RoA **59 vs 59（0 差）**，自寫 `solve_qp_base` 快 **~120×**（`0.041` vs `5.071 ms`）。
- **NMPC 內層 QP 替換 vs `quadprog`**：將自寫 RTI-SQP 內層 QP 直接替換為官方 `quadprog`，Exp 4 閉迴路軌跡與控制輸入差為 **`0`（完全一致）**，證實外層 RTI-SQP 迭代無數值偏差。
- **NMPC vs 官方 `nlmpc`（含公平縮放 `MV.ScaleFactor=[0.6,8500]` 與精確解析 Jacobian、`MaxIter=40`）**：Exp 4B `+3 m` 兩者皆恢復（`2.70` vs `2.82 s`；SS $e_r$ `0.0226` vs `0.2459 m`；`1.89` vs `223.93 ms`），9 點 RoA 單步中位數代價差 `4.11%`（`9.07` vs `587.76 ms`）；但在 **Exp 4A 反例 `4A_p3deg_p05m`** 中，自寫 RTI-SQP `0.44 s` 順利恢復，官方 `nlmpc` 於 `MaxIter=40` 與高條件數終端權重 $P_5$ 下**未恢復並越界（最大 $\lvert e_r\rvert = 6.23\text{ m}$ 、單步 `1,005 ms`）**。因此「169 點 RoA 零差異」嚴格適用於 LQR 與 Linear MPC。

---

## 五、口試高頻 7 大深度 Q&A

### Q0. 怎麼檢查甩尾平衡點是不是鞍點？是用二次式（Hessian）嗎？確認不穩定就代表一定很難控嗎？
- **不是二次式（Hessian），而是動態系統一階線性化（Jacobian）特徵值**：微積分／最佳化針對純量函數看 Hessian 二次式；但車輛動力學是微分方程 $\dot{x}=f(x,u)$ ，故在平衡點解析求出 Jacobian $A=\partial f/\partial x$ 後算特徵值（Lyapunov 第一方法）。甩尾點 $\lambda(A_3)=\lbrace -12.609,+0.051,+4.264\rbrace \text{ s}^{-1}$ 同時具負實部與正實部（對照正常過彎全負實部），因此是**雙曲鞍點不穩定**，且已直接在非線性 Plant 沿主導不穩定特徵向量加微擾驗證其發散符合 $e^{\lambda_u T}$ 。
- **與控制器難度的兩層邏輯**：(1) 鞍點本身直接證明「開迴路無法維持，必須用高頻低延遲閉迴路控制」（ $\tau=0.234\text{ s}$ ，每 `0.16 s` 誤差翻倍）；(2) 但小擾動下其實最簡單的 `LQR-5D` 就能穩住（Exp 4A 精度 `4.7 mm`），真正拉開 LQR / LMPC / NMPC / RL 差距的是**鞍點疊加「後輪峰值後強烈非線性＋致動器硬上限＋5D 路徑耦合＋窄分岔存在視窗」**。

### Q1. 什麼是消融實驗（Ablation Study）？為什麼 `RL-DR` 反而受限，且如何確保選模無洩漏？
- 消融實驗即控制變因逐項拆解，且三組早停與代表種子均**僅依 161 點與 Exp 4A–6C 零重疊之離網格驗證集選出**。`RL-Base`（固定 $\mu$ 、 $K=1$ ）3 種子單盲 RoA 為 `34.9 ± 26.1%`；只開摩擦隨機化但仍看單步（`RL-DR`）在 3 種子單盲 RoA 仍卡在 `35.7 ± 10.3%`、末輪退化至 `18.5 ± 12.8%`（驗證選中種子僅 `36/169`）、Exp 5B 全敗（`0/2`）、Exp 6B 全失敗且名義 Exp 4A 偏圓高達 `0.630 m`，因為單步狀態分不出現在是乾地還是濕地（POMDP 部分可觀測），被迫過度保守折衷；加入 6 步歷史窗（**`RL-DR-Hist`**）後能由近期狀態－動作反應隱式辨識路面摩擦，單盲 RoA 躍升至 **`75.5 ± 1.2%`**（末輪未選模亦達 `75.1 ± 1.7%`，種子標準差縮小逾 20×）。

### Q2. 為什麼 NMPC 已經有 Magic Formula 還會受路面摩擦影響？Exp 6A μ = 0.70 是打轉失控嗎？
- Magic Formula 只是公式骨架，無感測器時 NMPC 內部寫死名目乾地 $\mu_{\mathrm{model}}=1.0$ 。
- 檢查 `t = 3.20 s` 真實數據確認：**NMPC 並未打轉失控**（ $\beta=-18.88^\circ, \delta=-12.67^\circ$ ），而是**壓過 `+6.0 m` 外牆線（`e_r = +6.011 m`）**。因 2-input 模型沒有負煞車力（ $F_{x,r}\ge 0$ ），低摩擦時僅能靠收油＋橫滑阻力降速：`RL-DR-Hist` 全程收油（`0 kN`）降速至 **`11.08 m/s`** 險守 `5.72 m` 後拉回 `1.02 m`；而 NMPC 因乾地模型過早補油（`1.70 kN`）使車速仍達 **`12.12 m/s`**（離心力高約 20%），多推 `0.3 m` 撞牆。

### Q3. 為什麼 Table II 裡 LQR-5D 和 Linear MPC 在 Exp 4A 與 6A 數字一樣，但在 Exp 5A 差兩倍？
- 因為我們刻意將 `Linear MPC` 設為平衡點固定線性化（LTI-MPC）且終端權重 $P_5$ 取離散 DARE 解：當約束未觸發時，QP 解析解數學上嚴格等價於 `LQR-5D`；一旦大擾動觸及轉向／推力或速率限制，QP 轉為分段線性（Piecewise Affine）動態重分配，單純隔離出顯式約束將 RoA 從 `16.0%` 翻倍至 `34.9%` 的貢獻。

### Q4. 為什麼沒有單獨做一個 LTV-MPC？
- 我們的 Tier 2 `NMPC` 採 **Adaptive RTI-SQP**：小中誤差時單步沿預測軌跡線性化＋解一次 QP，數學上**已嚴格等價於軌跡型 LTV-MPC**；大擾動時才自動擴展至 2–4 輪 SQP。故四控制器已正交涵蓋 `LQR → LTI-MPC → LTV-MPC / NMPC → RL`。

### Q5. 為什麼模型控制組沒有做 Cost Blending？
- 本研究聚焦單一穩態 Skidpad 分支，為嚴格保持控制變因不混權；RL 組則以連續高斯門控（`g_beta`, `g_er`）實現「大擾動先保姿態 → 貼圓後精細鎖點」的軟混合。Cost Blending（抓地 ↔ 甩尾模態切換）與線上摩擦估測器已明列為論文 Section V 未來延伸至變曲率賽道的關鍵方向。

### Q6. 控制平穩性（Smoothness）有何重要發現？
- 模型組凍結 Cost 未加入顯式輸入變化率權重 $R_{\dot u}$ ，導致 `NMPC` 在 Exp 4B (`+3 m`) 的 $t=1.9\text{–}3.1\text{ s}$ 暫態貼圓段出現劇烈來回修盤（`31.01°/s`，穩態則回落至 `0.01°/s`），Exp 5B-B1 亦高達 `31.20°/s`。反觀 `RL-DR-Hist` 受 `p_smooth` 與增量動作約束，在 Exp 5B-B1 僅 **`13.06°/s`**（比 NMPC 柔和 58%）、17 工況平均方向盤飽和率 **`0.00%`**，對實車 EPS 轉向馬達最友善。
