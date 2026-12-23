# 實驗設計與評分

所有控制器使用相同的非線性車輛模型、致動限制及[評測規格](../config/test_protocol.json)。控制器實作與評測情境分開編號，互動展示中的 4B、5B、6A 等是共用情境代號。

| 實驗 | 目的 | 入口 |
| --- | --- | --- |
| 1–3 | 驗證輪胎力與車體動力學，求解平衡點並分析局部穩定性 | [輪胎](../experiments/exp01_tire/) · [車體](../experiments/exp02_plant/) · [平衡點](../experiments/exp03_equilibrium/) |
| 4–7 | 在相同起始偏差、擾動與摩擦條件下比較控制器 | [LQR](../experiments/exp04_lqr/) · [Linear MPC](../experiments/exp05_linear_mpc/) · [NMPC](../experiments/exp06_nmpc/) · [PPO](../experiments/exp07_rl/) |
| 8 | 改變半徑，提供對應平衡參考，評估跨工況表現 | [跨半徑測試](../experiments/exp08_generalization/) |
| 9 | 以官方工具箱對照控制與最佳化求解結果 | [求解器對照](../experiments/exp09_toolbox_audit/) |
| 10 | 比較量測雜訊、致動延遲與模型預測補償 | [實驗設定及執行方式](../experiments/exp10_sensing_delay/) |

車輛積分頻率為 500 Hz，控制頻率為 50 Hz。全程未觸發終止條件才算存活。恢復另要求最後 1.5 秒內，徑向誤差、行進方向、側滑角及偏航角速度誤差持續符合容許值。展示使用降採樣資料，判定來自原始試次。

數值測試與 Simulink 重播用於確認實作一致性。桌機耗時和模擬表現不能直接推論實車安全或硬即時能力。
