# 核心參考文獻實查清單（12 篇精簡版，全數核對 DOI／官方連結）

> 回到總控台：[00_Dashboard](00_Dashboard.md) ｜ 完整中文報告：[06_Chinese_Full_Report](06_Chinese_Full_Report.md)<br>
> **查核日期**：2026-12-02（保留與本研究模型、輪胎參考曲線、四大控制器演算法與內部求解器直接對應之 **12 篇核心文獻**，移除非直接對應之延伸書目；全數經官方出版商、ASME、IEEE Xplore、ScienceDirect、SIAM、arXiv 與 MathWorks 實查核對）

---

## 一、12 篇核心實查書目、引用定位與直連網址

| # | BibTeX Key | 作者與年份 | 篇名／書名與出處 | 正文引用定位（範疇界定） | 實查 DOI / 官方連結 |
|---:|---|---|---|---|---|
| 1 | `pacejka2012tire` | H. B. Pacejka (2012) | *Tire and Vehicle Dynamics*, 3rd ed., Butterworth-Heinemann (ISBN `978-0-08-097016-5`) | Magic Formula 輪胎模型與車輛動力學標準參考 | https://shop.elsevier.com/books/tire-and-vehicle-dynamics/pacejka/978-0-08-097016-5 |
| 2 | `hindiyeh2009equilibrium` | R. Y. Hindiyeh, J. C. Gerdes (2009) | *Equilibrium Analysis of Drifting Vehicles for Control Design*, Proc. ASME DSCC, pp. 181–188 | 3-DOF 甩尾平衡點分析與鞍點結構參考 | https://doi.org/10.1115/DSCC2009-2626 |
| 3 | `hindiyeh2014controller` | R. Y. Hindiyeh, J. C. Gerdes (2014) | *A Controller Framework for Autonomous Drifting: Design, Stability, and Experimental Validation*, ASME J. Dyn. Syst., Meas., Control, Vol. 136, No. 5, 051015 | 後驅雙輸入自主甩尾控制框架參考 | https://doi.org/10.1115/1.4027471 |
| 4 | `velenis2011steady` | E. Velenis, D. Katzourakis, E. Frazzoli, P. Tsiotras, R. Happee (2011) | *Steady-State Drifting Stabilization of RWD Vehicles*, Control Engineering Practice, Vol. 19, No. 11, pp. 1363–1376 | 後驅穩態甩尾平衡線性化與 LQR 控制先例（對應 Tier 1A） | https://doi.org/10.1016/j.conengprac.2011.07.010 |
| 5 | `rawlings2017mpc` | J. B. Rawlings, D. Q. Mayne, M. M. Diehl (2017) | *Model Predictive Control: Theory, Computation, and Design*, 2nd ed., Nob Hill Publishing (ISBN `978-0-9759377-3-0`) | 受限線性 MPC 與 DARE 終端代價一般方法學（延伸至 Tier 1B） | https://sites.engineering.ucsb.edu/~jbraw/mpc/ |
| 6 | `diehl2005realtime` | M. Diehl, H. G. Bock, J. P. Schlöder (2005) | *A Real-Time Iteration Scheme for Nonlinear Optimization in Optimal Feedback Control*, SIAM J. Control Optim., Vol. 43, No. 5, pp. 1714–1736 | 即時疊代 RTI-SQP 非線性最佳控制方法學（延伸至 Tier 2） | https://doi.org/10.1137/S0363012902400713 |
| 7 | `cutler2016autonomous` | M. Cutler, J. P. How (2016) | *Autonomous Drifting Using Simulation-Aided Reinforcement Learning*, Proc. IEEE ICRA, pp. 5442–5448 | **模擬輔助強化學習（simulation-aided RL）**自主甩尾先例 | https://doi.org/10.1109/ICRA.2016.7487756 |
| 8 | `cai2020highspeed` | P. Cai, X. Mei, L. Tai, Y. Sun, M. Liu (2020) | *High-Speed Autonomous Drifting With Deep Reinforcement Learning*, IEEE RA-L, Vol. 5, No. 2, pp. 1247–1254 | 深度強化學習高速自主甩尾先例（對應 Tier 3） | https://doi.org/10.1109/LRA.2020.2967299 |
| 9 | `mathworks2026vdynblks` | The MathWorks, Inc. (2026) | *Vehicle Dynamics Blockset — Built-In Tire Models (MF52 235/45R18 Mid-Size Passenger Car), MATLAB R2026a* | 官方純側偏角域（ $\pm 18.56^\circ$ ）參考曲線來源，不含越域外插或 5% 摩擦圓底限實車驗證 | https://www.mathworks.com/help/vdynblks/ug/tiremodel.builtin.html |
| 10 | `boyd2011admm` | S. Boyd, N. Parikh, E. Chu, B. Peleato, J. Eckstein (2011) | *Distributed Optimization and Statistical Learning via the Alternating Direction Method of Multipliers*, Foundations and Trends in Machine Learning, Vol. 3, No. 1, pp. 1–122 | 混合 QP 求解器第一階段 ADMM 熱啟動原理 | https://doi.org/10.1561/2200000016 |
| 11 | `mehrotra1992implementation` | S. Mehrotra (1992) | *On the Implementation of a Primal-Dual Interior Point Method*, SIAM J. Optim., Vol. 2, No. 4, pp. 575–601 | 混合 QP 求解器第二階段 Mehrotra 主對偶內點法精煉 | https://doi.org/10.1137/0802028 |
| 12 | `schulman2017ppo` | J. Schulman, F. Wolski, P. Dhariwal, A. Radford, O. Klimov (2017) | *Proximal Policy Optimization Algorithms*, arXiv:1707.06347 | Tier 3 PPO 策略最佳化演算法 | https://arxiv.org/abs/1707.06347 |

---

## 二、實查與精簡說明
1. **精簡原則（18 篇 → 12 篇）**：移除 6 篇非本研究直接實作或具替代性之延伸文獻（`bakker1987tyre` 已由 Pacejka 2012 教科書涵蓋；`goh2020toward` 非線性模型反演、`jelavic2017autonomous` 甩尾停車、`acosta2018teaching` 監督式 NN+MPC 均非本專案四組對照架構；`pinto2018asymmetric` 與 `tobin2017domain` 屬影像機器人一般概念，本專案之歷史窗與域隨機化效應由 2×2 消融實驗直接驗證）。
2. **精準分類**：`[7]` Cutler & How (2016) 明確標註為原論文所定義之**模擬輔助強化學習甩尾（simulation-aided RL）**，不籠統歸入純無模型 RL；`[9]` MathWorks MF52 明確限定於 $\pm 18.56^\circ$ 純側偏參考曲線來源。
