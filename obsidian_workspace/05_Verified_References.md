# 參考文獻實查驗證清單（18 篇全數核對 DOI／官方連結）

> 回到總控台：[00_Dashboard](00_Dashboard.md) ｜ 對應論文：`paper/main.pdf`（本機保留） ｜ BibTeX 檔：`paper/references.bib`<br>
> **查核日期**：2026-12-02（全數 18 篇已透過官方出版商、ASME、IEEE Xplore、ScienceDirect、SIAM、SAE、arXiv 與 MathWorks 線上實查核對完成，並逐一界定正文引用範疇）

---

## 一、全數 18 篇實查書目、引用定位與直連網址

| # | BibTeX Key | 作者與年份 | 篇名／書名與出處 | 正文引用定位（範疇界定） | 實查 DOI / 官方連結 |
|---:|---|---|---|---|---|
| 1 | `bakker1987tyre` | E. Bakker, L. Nyborg, H. B. Pacejka (1987) | *Tyre Modelling for Use in Vehicle Dynamics Studies*, SAE Technical Paper 870421 | Magic Formula 輪胎模型奠基文獻 | https://doi.org/10.4271/870421 |
| 2 | `pacejka2012tire` | H. B. Pacejka (2012) | *Tire and Vehicle Dynamics*, 3rd ed., Butterworth-Heinemann (ISBN `978-0-08-097016-5`) | 輪胎與車輛動力學標準教科書 | https://shop.elsevier.com/books/tire-and-vehicle-dynamics/pacejka/978-0-08-097016-5 |
| 3 | `hindiyeh2009equilibrium` | R. Y. Hindiyeh, J. C. Gerdes (2009) | *Equilibrium Analysis of Drifting Vehicles for Control Design*, Proc. ASME DSCC, pp. 181–188 | 甩尾平衡點分析與雙曲鞍點架構參考 | https://doi.org/10.1115/DSCC2009-2626 |
| 4 | `hindiyeh2014controller` | R. Y. Hindiyeh, J. C. Gerdes (2014) | *A Controller Framework for Autonomous Drifting: Design, Stability, and Experimental Validation*, ASME J. Dyn. Syst., Meas., Control, Vol. 136, No. 5, 051015 | 自主甩尾雙輸入控制框架與實驗驗證 | https://doi.org/10.1115/1.4027471 |
| 5 | `velenis2011steady` | E. Velenis, D. Katzourakis, E. Frazzoli, P. Tsiotras, R. Happee (2011) | *Steady-State Drifting Stabilization of RWD Vehicles*, Control Engineering Practice, Vol. 19, No. 11, pp. 1363–1376 | 後驅車穩態甩尾平衡線性化與全狀態 LQR 穩態控制（含前轉向與後縱向協調） | https://doi.org/10.1016/j.conengprac.2011.07.010 |
| 6 | `goh2020toward` | J. Y. M. Goh, T. Goel, J. C. Gerdes (2020) | *Toward Automated Vehicle Control Beyond the Stability Limits: Drifting Along a General Path*, ASME J. Dyn. Syst., Meas., Control, Vol. 142, No. 2, 021004 | 非線性模型反演與輪速／狀態導數追蹤之一般路徑自主甩尾（非 RTI-SQP NMPC） | https://doi.org/10.1115/1.4045320 |
| 7 | `rawlings2017mpc` | J. B. Rawlings, D. Q. Mayne, M. M. Diehl (2017) | *Model Predictive Control: Theory, Computation, and Design*, 2nd ed., Nob Hill Publishing (ISBN `978-0-9759377-3-0`) | 一般 MPC 理論與終端代價方法學教科書（本專案將其延伸至自主甩尾 Linear MPC） | https://sites.engineering.ucsb.edu/~jbraw/mpc/ |
| 8 | `jelavic2017autonomous` | E. Jelavić, J. J. Gonzales, F. Borrelli (2017) | *Autonomous Drift Parking Using a Switched Control Strategy With Onboard Sensors*, IFAC-PapersOnLine, Vol. 50, No. 1, pp. 3714–3719 | 結合 NMPC 與線性回饋／前饋之切換式控制於**自主甩尾停車**任務 | https://doi.org/10.1016/j.ifacol.2017.08.568 |
| 9 | `diehl2005realtime` | M. Diehl, H. G. Bock, J. P. Schlöder (2005) | *A Real-Time Iteration Scheme for Nonlinear Optimization in Optimal Feedback Control*, SIAM J. Control Optim., Vol. 43, No. 5, pp. 1714–1736 | 即時疊代（RTI）非線性最佳控制方法學（本專案將其延伸至自主甩尾 NMPC） | https://doi.org/10.1137/S0363012902400713 |
| 10 | `cutler2016autonomous` | M. Cutler, J. P. How (2016) | *Autonomous Drifting Using Simulation-Aided Reinforcement Learning*, Proc. IEEE ICRA, pp. 5442–5448 | 模擬輔助強化學習於自主甩尾 | https://doi.org/10.1109/ICRA.2016.7487756 |
| 11 | `cai2020highspeed` | P. Cai, X. Mei, L. Tai, Y. Sun, M. Liu (2020) | *High-Speed Autonomous Drifting With Deep Reinforcement Learning*, IEEE RA-L, Vol. 5, No. 2, pp. 1247–1254 | 深度強化學習於高速自主甩尾 | https://doi.org/10.1109/LRA.2020.2967299 |
| 12 | `acosta2018teaching` | M. Acosta, S. Kanarachos (2018) | *Teaching a Vehicle to Autonomously Drift: A Data-Based Approach Using Neural Networks*, Knowledge-Based Systems, Vol. 153, pp. 12–28 | 基於人類駕駛示範資料之**監督式神經網路**結合前饋／MPC 與路面分類器（**非強化學習**） | https://doi.org/10.1016/j.knosys.2018.04.015 |
| 13 | `mathworks2026vdynblks` | The MathWorks, Inc. (2026) | *Vehicle Dynamics Blockset — Built-In Tire Models (MF52 235/45R18 Mid-Size Passenger Car), MATLAB R2026a* | 僅作為純側偏角域內（ $\pm 18.56^\circ$ ）之名義 MF52 參考曲線來源，不含本專案外插或 5% 摩擦圓底限之實車驗證 | https://www.mathworks.com/help/vdynblks/ug/tiremodel.builtin.html |
| 14 | `boyd2011admm` | S. Boyd, N. Parikh, E. Chu, B. Peleato, J. Eckstein (2011) | *Distributed Optimization and Statistical Learning via the Alternating Direction Method of Multipliers*, Foundations and Trends in Machine Learning, Vol. 3, No. 1, pp. 1–122 | ADMM 凸最佳化原理（對應混合 QP 求解器第一階段） | https://doi.org/10.1561/2200000016 |
| 15 | `schulman2017ppo` | J. Schulman, F. Wolski, P. Dhariwal, A. Radford, O. Klimov (2017) | *Proximal Policy Optimization Algorithms*, arXiv:1707.06347 | PPO 策略最佳化演算法原理 | https://arxiv.org/abs/1707.06347 |
| 16 | `pinto2018asymmetric` | L. Pinto, M. Andrychowicz, P. Welinder, W. Zaremba, P. Abbeel (2018) | *Asymmetric Actor Critic for Image-Based Robot Learning*, Proc. RSS | 非對稱 Actor–Critic 一般方法概念（不作為本專案特權摩擦訓練增益之直接證明） | https://doi.org/10.15607/RSS.2018.XIV.008 |
| 17 | `tobin2017domain` | J. Tobin, R. Fong, A. Ray, J. Schneider, W. Zaremba, P. Abbeel (2017) | *Domain Randomization for Transferring Deep Neural Networks from Simulation to the Real World*, Proc. IEEE/RSJ IROS, pp. 23–30 | 域隨機化一般方法概念（本專案之獨立驗證由 $2\times 2$ 消融實驗提供） | https://doi.org/10.1109/IROS.2017.8202133 |
| 18 | `mehrotra1992implementation` | S. Mehrotra (1992) | *On the Implementation of a Primal-Dual Interior Point Method*, SIAM J. Optim., Vol. 2, No. 4, pp. 575–601 | Mehrotra 預測—校正主對偶內點法（對應混合 QP 求解器第二階段精煉） | https://doi.org/10.1137/0802028 |

---

## 二、實查與引用範疇修正紀錄
1. **`hindiyeh2009equilibrium`**：修正 DOI 尾碼 `DSCC2009-2698` → **`10.1115/DSCC2009-2626`**。
2. **`velenis2011steady`**：修正第二作者名 `Diomidis` → **`Dimitrios Katzourakis`**，並明述其為穩態甩尾平衡線性化與全狀態 LQR 控制。
3. **`goh2020toward` 與 `jelavic2017autonomous`**：明確區分 `[6]` 為非線性模型反演／輪速與狀態導數追蹤之一般路徑甩尾，而 `[8]` 為切換式 NMPC 自主甩尾停車（不混歸為同類 NMPC 圓弧控制）。
4. **`acosta2018teaching`**：實查確認其核心為**人類示範資料監督式神經網路**結合前饋／MPC 與路面分類器，正式自強化學習分類移除並獨立歸為監督式資料驅動控制。
5. **`mehrotra1992implementation`（新增 `[18]`）**：補入 Mehrotra (1992) SIAM 原始文獻，與 `[14] Boyd (2011)` 分別支撐本專案 ADMM + Mehrotra IPM 混合 QP 求解器之兩階段。
6. **`rawlings2017mpc`、`diehl2005realtime`、`pinto2018asymmetric`、`tobin2017domain`、`mathworks2026vdynblks`**：全數明確區分「一般方法學／標準參考曲線來源」與「本專案延伸設計與實證結果」。
