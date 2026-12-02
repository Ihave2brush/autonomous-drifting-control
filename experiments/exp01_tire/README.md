# exp01_tire — S1 輪胎實驗規格

狀態：S1 已授權並完成技術交付，待人工驗收。已有 run_exp01.m，三類圖、14 tests / 14 metrics 與獨立工作階段重跑皆通過。歷史原規格見 ../../docs/history/s0_intake/experiments/exp01_tire/README.md。

唯一完整 S1 任務與驗收見 [research_plan](../../docs/research_plan.md) 的工作包 A–G；本文件只定義實驗介面，不重複維護關卡。

- 輸入：有來源的單輪側向參數與固定工況、alpha 有效區間、外部指定 Fx、mu / Fz 定義、掃描與容差設定。
- 第一版不要求純縱向 kappa 曲線、輪速動態或 alpha×kappa 掃描；舊規格相關項目由目前 delta / Fx_r 範圍取代。
- 實驗 A：純側偏 Pacejka / linear / 官方參考對照，標示近零斜率與偏移差異。
- 實驗 B：alpha×縱向力使用率，檢查側向力減少、純側偏極限與邊界。
- 實驗 C：Fx–Fy 與摩擦圓圖，含正負 Fx、零載重 / 超限測試。
- 數值驗證：有效域、有限性、符號、斜率、連續性、峰值 / 網格加密、摩擦界線、官方曲線誤差與獨立重跑。資料不支持時不得外推載重或摩擦縮放。
- 輸出：results/exp01_tire/<run_id>/ 的 config.json、metadata.json、metrics.json、results.mat、figures/、summary.md。三類圖具 SI / 角度單位、參數來源、工況與 run ID。

資料與門檻已記入 config / s1_validation_protocol，完整實驗紀錄規範見 ../../docs/experiment_tracking.md。既有 results/exp01_tire 根層產物不符合新 run 結構，先保留審查，不能改名冒充新 run。


## 執行與證據

```matlab
addpath('/data/autonomous-drifting/experiments/exp01_tire');
runFolder = run_exp01();
```

每次建立獨立目錄，失敗時保留 metadata / failure.txt；確定性流程無隨機種子。單獨執行測試不需要官方 solver，實驗重新擬合需要官方支援套件。兩個 run 可用 `compare_exp01_runs(firstFolder,secondFolder)` 比較，相同設定 / 原始碼 / 套件才接受。

採用單輪 Fz=4300 N，alpha ±0.3239 rad，linear ±0.01 rad。其他正載重與超域輸入明確拒絕。物理來源、實際指標、圖表及 S2 前限制見 [S1 驗收摘要](../../docs/s1_validation_summary.md)。
