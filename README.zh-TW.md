# 自主定圓甩尾控制

[互動實驗室](https://ihave2brush.github.io/autonomous-drifting-control/?lang=zh-TW) · [期末報告 · PDF，13 頁](docs/Autonomous_Drifting_Final_Report.pdf) · [English](README.md)

後驅車在甩尾時突然受到衝擊，或遇到抓地力下降，還能穩定繞圓嗎？在標稱工況下（半徑 25 m、車速 15 m/s），甩尾平衡點是**不穩定的鞍點**。即使維持相同的轉向角與驅動力，某些方向的微小偏差仍會逐漸放大。

本專案在同一套非線性單軌車輛模型上比較四種控制器，統一致動器限制、50 Hz 控制頻率與 500 Hz RK4 積分。**NMPC 能從最多種起始狀態恢復。PPO 能適應較多種摩擦條件，線上計算時間也比兩種 MPC 短。**

## 主要結果

| 測試 | LQR-5D | Linear MPC | NMPC（自適應 RTI-SQP） | PPO（RL-DR-Hist） |
| :--- | ---: | ---: | ---: | ---: |
| 5A · 起始狀態恢復數 | 27/169 (16.0%) | 59/169 (34.9%) | **146/169 (86.4%)** | 127/169 (75.1%) |
| 5B · 車身拉直衝擊 B2 後的恢復時間 | 8.30 s | 5.42 s | **1.74 s** | 12.08 s |
| 6A · 達到恢復標準的摩擦等級 | 3/6 | 3/6 | 2/6 | **5/6** |
| 8 · 半徑 20 m 與 30 m 的恢復數 | 16/20 | **20/20** | **20/20** | 18/20 |
| 相同 17 個案例的桌機平均單步耗時 | **1.6 µs** | 87.2 µs | 2,300 µs | 7.0 µs |

**恢復**要求跑完 20 秒，且最後 1.5 秒內，半徑、行進方向、側滑角與偏航角速度的誤差都持續落在容許範圍內。車速另行觀察。5A 用 13 × 13 組初始側滑角與偏航角速度測試有限時間內的恢復能力。Exp 8 提供各半徑對應的平衡參考，PPO 在 20 組中都跑完全程。

![突發衝擊後四種控制器的同步軌跡回放](media/impulse.gif)

第 5 秒的衝擊讓車身突然拉直，NMPC 最快回穩。在互動網站點選任一張車況曲線，就能同步查看四輛車在該時刻的狀態。

<details>
<summary>觀看另外兩個情境</summary>

**起步時偏離目標圓外側 3 m**

![起步偏離](media/offset.gif)

**抓地力比預期低 15%**

![低抓地力](media/grip.gif)

</details>

## 哪些因素影響結果？

- **抓地力**下降 15% 時，四組都跑完全程，只有 PPO 在降速後達到恢復標準。PPO 訓練時隨機改變摩擦係數，並使用六幀觀測歷史。NMPC 採用固定的標稱摩擦係數，高估了可用抓地力。表中列出選定的 PPO 策略，三個訓練種子平均為 4.3/6。
- **觀測歷史（Exp 7）** 在訓練時隨機改變摩擦係數的組別中，從一幀改為六幀後，網格恢復率從 **0.6 ± 0.8% 提升至 75.7 ± 1.7%**。固定摩擦組則分別為 47.3 ± 33.5% 與 75.3 ± 1.7%（三個種子的平均值 ± 標準差）。
- **致動延遲（Exp 10）** 共測試 2,480 次。取零雜訊與標稱量測雜訊兩組，合併四種控制器後，無延遲恢復率為 **80.7%**（142/176），延遲 40 ms 時降至 **18.2%**（32/176），同樣延遲下加入共用的前向預測補償後回升至 **68.2%**（120/176），其中 173/176 跑完全程。若納入所有雜訊等級，三者恢復率依序為 53.4%、7.7%、45.8%。
- **計算時間**方面，NMPC 每步都需在線求解帶有限制條件的非線性控制問題。PPO 只需執行一次小型神經網路的前向運算。桌機計時不含離線訓練。以上皆為模擬結果，尚未驗證實車即時性能。

## 求解器與跨平台驗證

Exp 9 的平均單步耗時採用獨立測試，與上方 17 個案例分開計算。

| 比較項目 | 自製版本 | MATLAB 基準 | 加速比 |
| :--- | ---: | ---: | ---: |
| Linear MPC · 自製 QP 對 `quadprog` | 0.0405 ms | 5.668 ms | 140× |
| NMPC · 替換內層 QP 求解器，對照 `quadprog` | 1.611 ms | 7.171 ms | 4.45× |
| 完整 NMPC 對 `nlmpc` · 兩個案例 | 1.687 ms | 267.902 ms | 159× |

Linear MPC 的 169 個恢復判定全部一致。NMPC 替換內層求解器後，徑向軌跡最大差異為 8.19 mm。完整控制器的實作不同，且 `nlmpc` 在 4A 未通過，因此 159× 的比較包含閉迴路行為差異。

附錄 C 記錄 MATLAB 與 PyTorch 在 Exp 2 四條軌跡上的最大狀態絕對差約為 5 × 10⁻¹¹（float64）。MATLAB 與 Simulink 在相同輸入下開迴路模擬 5 秒，最大差異約為 2.49 × 10⁻¹³。

## 快速開始

以下指令從全新副本執行車輛模型實驗與測試。MATLAB 測試使用 R2026a、Simulink 與 Symbolic Math Toolbox。Python 測試需要 NumPy 與 PyTorch。詳見[測試說明](tests/README.md)與[實驗計畫](docs/research_plan.md)。

```bash
git clone https://github.com/Ihave2brush/autonomous-drifting-control.git
cd autonomous-drifting-control
matlab -batch "addpath(genpath(pwd)); run_exp02(); out=runtests('tests'); assertSuccess(out)"
python3 tests/test_ppo_truncation_bootstrap.py
```

## 實驗目錄

| 實驗 | 研究問題 |
| --- | --- |
| [exp01_tire](experiments/exp01_tire/) | 輪胎力如何飽和？ |
| [exp02_plant](experiments/exp02_plant/) | 開迴路輸入如何影響車身動態？ |
| [exp03_equilibrium](experiments/exp03_equilibrium/) | 甩尾平衡點在哪裡？是否穩定？ |
| [exp04_lqr](experiments/exp04_lqr/) | 局部 LQR 回授效果如何？ |
| [exp05_linear_mpc](experiments/exp05_linear_mpc/) | 加入約束的線性預測有多少幫助？ |
| [exp06_nmpc](experiments/exp06_nmpc/) | 非線性預測在哪些情況改善恢復能力？ |
| [exp07_rl](experiments/exp07_rl/) | 摩擦隨機化與歷史觀測如何影響 PPO？ |
| [exp08_generalization](experiments/exp08_generalization/) | 改變半徑後還能穩定甩尾嗎？ |
| [exp09_toolbox_audit](experiments/exp09_toolbox_audit/) | 自製求解器與 MATLAB 求解器的差異有多大？ |
| [exp10_sensing_delay](experiments/exp10_sensing_delay/) | 量測含雜訊時，延遲補償能恢復多少控制能力？ |

國立臺灣大學機械工程學系課程專案 · Chen-Shuo Hsu、Jun-Yu Yang。
