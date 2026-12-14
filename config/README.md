# 設定與凍結規格目錄（`config/`）

本目錄存放全專案唯一來源的凍結物理參數、評測規格、平衡點線性化矩陣與模型式控制器共用權重（內部統一採 SI 單位與 rad）。

| 檔案 | 用途 |
|---|---|
| `vehicle_params.json` | 基準 D-segment 中型後驅房車（1,750 kg）、Option B 前後輪精確靜載荷 MF52 參數、含底限摩擦圓與致動器上下限（`v1.0`） |
| `equilibrium_spec.json` | Exp 3 名義工況（`R* = 25 m, V* = 15.0 m/s`）與 `R = 20, 30 m` 之平衡點、3D/5D 解析 Jacobian、特徵值與能控性（`v1.0`） |
| `test_protocol.json` | 500 Hz 積分、50 Hz 控制及 Exp 2–7 測試矩陣。每個積分子步檢查終止條件，判定恢復須全程通過檢查且至終點連續至少 1.5 s 留在四維恢復帶（`v1.4`） |
| `tier1_weights.json` | LQR-5D、Linear MPC 與 NMPC 共用之凍結 Bryson 尺度化權重 `(Q_5, R, P_5, N_p = 25)` 與 DARE 增益（`v1.0`） |
| `eval_schema.json` | 九類評估指標與 30 欄時序 CSV，含前後軸摩擦倍率、終點恢復狀態與求解器收斂紀錄（`v1.1`） |
| `tire_parameters.m` / `exp01_settings.m` / `parameter_registry.csv` | S1 單輪 4,300 N 基準輪胎設定、驗證門檻與參數來源登錄表（保留原封未動，14/14 測試通過） |
| [exp10_sensing_delay.json](exp10_sensing_delay.json) | Exp 10 獨立設定（`v1.0`），含雜訊來源與推導、固定致動延遲、補償、案例與種子 |
