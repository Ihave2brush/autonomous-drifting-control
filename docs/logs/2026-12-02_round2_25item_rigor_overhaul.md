# 2026-12-02 第二輪 25 項外部審查全面修正、Protocol v1.4 重跑與乾淨 Clone 驗證日誌（ADR-020）

## 1. 任務範圍與人工授權
- 針對 GitHub 公開版本 `05a66b6` 之 25 項外部技術審查意見（4 項程式／重現性缺陷、9 項評測協議與遙測升級、12 項宣稱邊界／追加消融／圖表與文獻修正），經使用者明確拍板：
  1. 恢復判準採**選項 A（嚴格終點持續整定 $\ge 1.5\text{ s}$ 至 $t=20\text{ s}$ ）**；
  2. 一併補跑 **`#17` 無約束 Linear MPC 169 點消融** 與 **`#18` 完整 2×2 RL 消融（新增 `RL-Hist`）**；
  3. 依後續明確指示，**本輪暫不更新與重編本機英文 IEEE 論文原稿與 PDF（`paper/main.tex` / `paper/main.pdf` / `obsidian_workspace/paper/main.pdf`）**，改明確標注於進度與交接文件待下輪處理。

## 2. 程式碼與規格修改摘要
- **固定規格檔升級**：`config/test_protocol.json` → `v1.4`（500 Hz 子步終止＋選項 A 嚴格終點整定）；`config/eval_schema.json` → `v1.1`（30 欄時序 CSV、穩態視窗完整旗標、完整恢復與求解器遙測）。
- **核心程式修復與升級**：
  - `controllers/nmpc_controller.m`：保留呼叫端指定 `qp_opts.solver_backend` 並回傳執行期後端名稱（#1），增列嚴格收斂／MaxIter／SQP 重試／保留前值遙測（#11）。
  - `controllers/linear_mpc.m`：新增 `opts.unconstrained` 模式（#17）與求解收斂遙測（#11）。
  - `controllers/rl_policy_controller.m`、`experiments/exp07_rl/run_exp07_rl.m`、`tests/test_rl_policy.m`：改為優先載入已納入版本控制之 `_policy.json`（#5）。
  - `eval/run_closed_loop_sim.m`、`eval/evaluate_run.m`、`eval/save_run_outputs.m`：加入 500 Hz RK4 子步邊界監控（#9）、記錄 `sim.u_init` 補算首步控制變化率（#3）、實作選項 A 嚴格終點整定與全量恢復遙測（#6）、加入穩態視窗完整旗標（#8）、匯出 30 欄 CSV 含 `mu_scale_f/r`（#10）。
  - `python/train_rl_ppo.py`、`python/export_rl_policy.py`、`tests/test_ppo_truncation_bootstrap.py`：修復逾時截斷 `next_obs_pre_reset` / `next_priv_pre_reset` 遭原地覆寫缺陷（#2）、同步加入 500 Hz 子步邊界與選項 A 評分、新增 `RL-Hist`（#18）及分通道 `f64`/`f32` 匯出對齊（#22）。
  - `experiments/exp04_lqr/run_exp04_lqr.m`、`exp05_linear_mpc/run_exp05_lmpc.m`、`exp06_nmpc/run_exp06_nmpc.m`、`exp08_generalization/run_exp08_radius_gen.m`、`exp09_toolbox_audit/run_exp09_toolbox_audit.m`：補齊 17 案同組 vs. 186 案全套計時（#4）、域內／外插恢復數（#14）、無約束 LMPC 消融（#17）、`roa_recomputed` 旗標（#12）與 NMPC 內層真切換 `quadprog` 執行期斷言（#1）。
  - `plotting/{plot_fig5_all_roa,plot_fig6_robustness,generate_ieee_tables}.m`：圖五疊加 `|α_r| > 18.56°` 外插白點與域內點數、圖六與表二並列 `V` RMSE、表三升級為 4 欄 2×2 消融並分列 `f64`/`f32` `rad`/`N` 對齊誤差。
  - `paper/references.bib` 與 `obsidian_workspace/05_Verified_References.md`：補入 `[18] Mehrotra (1992)`（DOI `10.1137/0802028`）並嚴格界定全部 18 篇文獻引用範疇（#23–#25）。

## 3. 實測執行與驗證結果
1. **Docker PyTorch PPO 截斷與子步測試**：`tests/test_ppo_truncation_bootstrap.py` 於 `pytorch/pytorch:2.7.1-cuda12.8-cudnn9-runtime`（`--user "$(id -u):$(id -g)" --gpus all`）執行 **5 / 5 PASS**（`pre_reset_err = 0.00e+00`, `priv_err = 0.00e+00`, 非共用記憶體位址確認）。
2. **Docker RTX 5090 2×2 RL 消融全套重訓（12 種子）與匯出**：
   - `RL-Base`：單盲 5A `47.3 ± 33.5%`（選中 seed 1：`118/169`, 域內 `31`）。
   - `RL-Hist`（新增）：單盲 5A `75.3 ± 1.7%`（末輪 `76.1 ± 0.7%`，選中 seed 0：`124/169`, 域內 `44`, 4A `0.042 m`, 6A `3/6`, `0.85/1.15` 未恢復）。
   - `RL-DR`：單盲 5A `0.6 ± 0.8%`（選中 seed 1：`3/169`, 4A `0.739 m`, 5B `0/2`, 6B/6C 全敗）。
   - `RL-DR-Hist`：單盲 5A **`75.7 ± 1.7%`**（末輪相同 `75.7 ± 1.7%`，選中 seed 1：**`127/169`, 域內 `74`, 面積 `113.50/144`**, 4A `0.135 m / 0.037°`, Exp 6A **`5/6` 恢復**含 `0.85: 0.329 m / V=1.30 m/s` 與 `1.15: 0.074 m / V=1.16 m/s`, `0.70: 1.050 m` 存活, 4B `+3 m` 轉向 `1.73°/s` / 推力 `1.30 kN/s` 與 5B-B1 `12.32°/s` / `2.72 kN/s` 均居全場最平順）。
3. **MATLAB Exp 4–9 重跑與圖表重建**：
   - 無約束 Linear MPC：`27/169`（`22.75/144`）＝ LQR-5D → 有約束 `59/169`（`+32` 點全源自約束）。
   - Exp 9 真實後端審計：LQR `27 vs 27`、Linear MPC `59 vs 59`（`roa_recomputed: true`, 快 `140×`）；NMPC 內層真切換 `quadprog` 皆 6/6 恢復，RMSE 差 `0.00174 m`、軌跡差 `0.00819 m`、暫態輸入差 `5.089° / 678.7 N`，自寫內層快 **`4.45×`**（`1.611` vs `7.171 ms`）；官方 `nlmpc` 4B `8.02 s`（`226.15 ms`），4A 反例越界 `6.006 m`（`987.68 ms`）。
   - Exp 8 跨半徑：`Linear MPC` 與 `NMPC` 皆 `20/20`；凍結權重 `RL-DR-Hist` `18/20` 嚴格整定／`20/20` 存活（`R=20 m: 10/10`, `R=30 m: 8/10`）；`LQR-5D` `16/20`。
   - `Fig. 4–6` 皆已重新輸出並完成高解析 PNG 視覺檢核（零標題／標籤重疊）；`web/data/showcase_data.js`（`1,288.5 KB`）與 `web/index.html` 同步重建。
4. **乾淨 Clone 純 JSON 全套 MATLAB 測試**：將 `results/exp07_rl/policies/*.mat` 全數暫移後執行 `runtests('tests')`：**`65 / 65 PASS, 0 Failed`**（含更新後 `Simulink 8D` 閉迴路誤差 `1.44e-15`）。

## 4. 未執行項目與下一步
- **英文 IEEE 雙欄論文（`paper/main.tex` / `paper/main.pdf` / `obsidian_workspace/paper/main.pdf`）**：依使用者明確指示本輪暫不修改與重編（目前仍為 ADR-019 舊版），已明確標注於 `docs/progress.md`、`docs/handoff.md`、`obsidian_workspace/00_Dashboard.md`、`02_Master_Task_Plan.md` 與 `04_Verification_and_Experiment_Log.md`，待下輪同步最新數據重編。
