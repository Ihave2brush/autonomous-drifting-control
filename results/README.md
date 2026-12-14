# 實驗產出與文字證據目錄（`results/`）

本目錄按實驗編號分類保存各階段輸出。依 `.gitignore` 規則，Git 預設僅追蹤可審閱之輕量文字證據（`.json`、`.csv`、`.tex`、`.md`），大型二進位檔（`.mat`、獨立圖檔）預設留存本機，重要圖表已整理至 `obsidian_workspace/figures/` 與 `web/assets/`。

| 子目錄 | 內容說明 |
|---|---|
| `exp01_tire/` & `p0_option_b_fit/` | S1 4,300 N 輪胎正式基準與重跑證據、Option B 前後輪靜載荷擬合 JSON |
| `exp02_plant/` & `simulink_parity/` | 開迴路 Power Oversteer 摘要、MATLAB／Simulink／PyTorch 等價參考軌跡 |
| `exp03_equilibrium/` | 平衡點求解摘要、`sweep_{V,R,mu,mu_V12}.csv` 分岔掃描表 |
| `exp04_lqr/` | LQR-3D / LQR-5D 全套 Exp 4A–6C 指標、RoA 網格與時域 CSV |
| `exp05_linear_mpc/` | LTI Linear MPC 全套 Exp 4A–6C 指標、RoA 網格與時域 CSV |
| `exp06_nmpc/` | Adaptive RTI-SQP NMPC 全套 Exp 4A–6C 指標、RoA 網格與時域 CSV |
| `exp07_rl/` | 三組 PPO 消融訓練統計、匯出策略 JSON、MATLAB/Simulink 對齊與評測 CSV |
| `exp08_generalization/` | `R* = 20 m, 30 m` 跨半徑泛化（含零樣本 RL）摘要與 CSV |
| `exp09_toolbox_audit/` | §4.7 自寫求解器 vs 官方 MathWorks Toolbox 交叉審計 JSON |
| [exp10_sensing_delay/](exp10_sensing_delay/) | 量測雜訊與致動延遲敏感度輸出：含 16 組基準、96 次快速版、24 案警告審計，以及已完成驗證之 **2,480 次／320 組完整版矩陣**（`REPORT.md`、`validation.json`、`nmpc_warning_steps.csv`） |
| `ieee_tables/` | 由凍結 JSON 自動生成之 LaTeX 比較表格（`table2`、`table3`、`table4`） |
