# 物理模型與分析目錄（`models/`）

所有控制器（LQR、Linear MPC、NMPC、RL）均於本目錄定義之單一物理真值 Plant 上評估，統一採 SI 單位、ISO 右手車體座標系與弧度（rad）。

| 類別 | 檔案 | 說明 |
|---|---|---|
| **參數載入** | `load_vehicle_params.m` | 載入並檢核 `config/vehicle_params.json` |
| **輪胎模型** | `pacejka_lateral.m`、`combined_slip.m`、`linear_tire.m` | S1 單輪 4,300 N 純側偏與摩擦圓驗證模組 |
| | `vehicle_tire_axle.m` | Option B 前後軸獨立靜載荷 MF52 與平滑摩擦圓（支援分軸 $[\mu_f, \mu_r]$） |
| **整車與路徑** | `vehicle_dynamics.m`、`vehicle_kinematics.m` | 3-DOF 非線性單軌車體動力學與全域運動學 |
| | `polar_error_kinematics.m` | 旋轉不變 5D 極座標路徑誤差 $[e_r, e_\chi]$ 轉換與微分方程 |
| | `apply_actuator_limits.m` | 統一轉角／推力幅值與變化率致動器限制 |
| **積分與開迴路** | `rk4_step.m`、`simulate_open_loop.m` | 固定步長 RK4 積分與開迴路模擬工具 |
| **平衡與線性化** | `solve_equilibrium.m`、`linearize_vehicle.m` | 阻尼牛頓法平衡點求解、Symbolic 3D/5D 解析線性化、ZOH 離散化與能控性分析 |
