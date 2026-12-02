# 自動化測試目錄（`tests/`）

本目錄包含 8 套 MATLAB `functiontests` 驗證套件（共 **62 項測試，全數 PASS**），涵蓋輪胎模型、3-DOF Plant、平衡點與鞍點線性化、Simulink 等價、以及四大控制器。

```bash
matlab -batch "results = runtests('tests'); disp(table(results)); assert(all([results.Passed]))"
```

| 測試檔案 | 測試數 | 驗證重點 |
|---|---:|---|
| `test_tire_model.m` | 14 | S1 純側偏、小角斜率、摩擦圓、超限與重現性 |
| `test_vehicle_model.m` | 11 | 3-DOF 符號對稱、步長收斂、極座標等價與開迴路現象 |
| `test_equilibrium.m` | 6 | 平衡殘差、Symbolic vs 有限差分 Jacobian、鞍點發散、能控性與鏡像對稱 |
| `test_eval_harness.m` | 9 | 評測框架規則、恢復帶判定與 Simulink 8D 等價對齊 |
| `test_lqr.m` | 5 | 離散 DARE 殘差、閉迴路極點、3D vs 5D 回圓修正 |
| `test_linear_mpc.m` | 6 | 自寫 ADMM+IPM QP 精度、無約束區 LQR 等價性與約束啟動 |
| `test_nmpc.m` | 6 | 離線編譯變分 RK4 導數精度、平衡點定點與 RTI-SQP 恢復 |
| `test_rl_policy.m` | 5 | PyTorch↔MATLAB（`4.55e-13`）與 Simulink 閉迴路（`6.66e-16`）精度對齊 |
