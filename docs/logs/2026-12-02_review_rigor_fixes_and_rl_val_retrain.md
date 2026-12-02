# 2026-12-02 審查 5 項嚴謹性修正與 RL 獨立驗證集重訓日誌

## 任務背景與授權
針對外部技術與文獻審查列出之 5 項實查問題，使用者明確核准全面執行修正並以**方案 C（嚴格獨立驗證集重訓 RL）**處理問題四，同步更新中英文報告、LaTeX 表格、網頁與 GitHub 發布分支（`paper/` 仍保留本機不推送）。

## 五項修正與實作內容

1. **問題一｜輪胎摩擦圓 `max` 底限可微性敘述**
   - 保持凍結物理模型 `models/vehicle_tire_axle.m` 不變（名義乾地 $\mu=1.0$ 致動器上限 $8{,}500\text{ N}$ 遠低於切換點 $9{,}187.0\text{ N}$，分析線性化與名義 NMPC Jacobian 嚴格位於 $C^\infty$ 區間內）。
   - 修正 `models/vehicle_tire_axle.m` 註解、`obsidian_workspace/{01,03,06}_*.md`、`README.md` 與本機 `paper/main.tex`：由「全域 $C^1$ 可微」更正為「全域連續（$C^0$）分段平滑（切換點 $0.99875\,q_r$ 左右導數 $-19.975$ 與 $0$），於名義乾地致動器箱 $[0, 8{,}500\text{ N}]$ 內嚴格為 $C^\infty$」。

2. **問題二｜Exp 5A 2D RoA 面積指標修正（滿域 `144.0 deg·rad/s`）**
   - 新增共用邊界加權二維梯形積分函式 `eval/compute_roa_area_trapz.m`（內點權重 `1.0`、邊點 `0.5`、角點 `0.25`，滿域精確為 $60^\circ \times 2.4\text{ rad/s} = 144.0\text{ deg}\cdot\text{rad/s}$）。
   - 更新 `experiments/exp0{4,5,6,7}_*/run_*.m`、`config/eval_schema.json`、`eval/evaluate_run.m`、`plotting/generate_ieee_tables.m` 並於 `tests/test_eval_harness.m` 新增 `testTrapezoidalRoAAreaDomainBounded`。
   - 修正後面積（原恢復點數 `27 / 59 / 146 / 130 / 169` 不變）：LQR-5D **`22.75`**、Linear MPC **`50.25`**、NMPC **`126.50`**、RL-DR-Hist **`115.00`**（`/ 144.0`）。

3. **問題三｜§4.7 官方 MathWorks Toolbox 交叉審計反例揭露**
   - 依 `results/exp09_toolbox_audit/toolbox_audit_summary.json` 原始數據，於 `obsidian_workspace/{01,02,04,06}_*.md`、`README.md` 與本機 `paper/main.tex` 如實補充：
     - NMPC 內層 QP 替換官方 `quadprog` 達成 Exp 4 軌跡 **`0 m` 零差**；
     - 官方 `nlmpc`（`fmincon`, `MaxIter=40`, 公平縮放與解析 Jacobian）雖於 Exp 4B 恢復（`2.82 s` vs `2.70 s`），但在 Exp 4A 反例 `4A_p3deg_p05m` **未恢復並越界（最大 $|e_r|=6.229\text{ m}$、單步 `1,005.15 ms`）**；
     - 「169 點 RoA 零差異」明確限縮於 LQR-5D（`dlqr`, `27/27`）與 Linear MPC（`quadprog`, `59/59`）。

4. **問題四｜RL 嚴格獨立驗證集選模與 Docker RTX 5090 全套重訓（方案 C）**
   - 於 `python/train_rl_ppo.py` 新增 `build_disjoint_validation_suite()` 與 `evaluate_policy_validation()`，建立 **161 點離網格獨立驗證集**（4 點離網格小擾動、2 點 $\pm 2.4\text{ m}$ 徑向偏移、144 點 `12×12` 錯位網格中心、2 點 $t=4.2\text{ s}$ 脈衝、6 點互斥常數摩擦 `{0.74,0.82,0.90,0.97,1.08,1.12}`、1 點 `[5.2, 6.5] s, mu=0.73` 斑塊、2 點 $t=5.4\text{ s}, \mu=0.54$ 坑洞），並以斷言保證與 `config/test_protocol.json` Exp 4A–6C 零重疊。
   - 訓練迴圈內早停與跨種子選模僅看 `val_score`；Exp 4A–6C 僅於訓練完成、權重凍結後執行一次單盲評測。
   - 於 Docker 容器（`pytorch/pytorch:2.7.1-cuda12.8-cudnn9-runtime`、`--gpus all --user "$(id -u):$(id -g)"`）在 RTX 5090 完成全部 3 消融 × 3 種子重訓（`~230 s/seed`）與策略匯出，並於 MATLAB 重跑 `test_rl_policy`、`run_exp07_rl`、`run_exp08_radius_gen`、`generate_ieee_tables`、`plot_fig{4,5,6}_*` 與 `web/build_web_data.py`：
     - `RL-Base`（驗證選中 `seed 2`）：3 種子驗證 RoA `37.0 ± 27.7%`、單盲 Exp 5A `34.9 ± 26.1%`（末輪 `34.9%`），選中種子 `71/169`（梯形面積 `64.50`）。
     - `RL-DR`（驗證選中 `seed 0`）：3 種子驗證 RoA `37.3 ± 11.3%`、單盲 Exp 5A `35.7 ± 10.3%`（末輪退化至 `18.5 ± 12.8%`），選中種子 `36/169`（梯形面積 `33.00`）、Exp 4A `0.630 m`、Exp 5B `0/2`、Exp 6B 失敗。
     - `RL-DR-Hist`（驗證選中 `seed 2`）：3 種子驗證 RoA `78.9 ± 1.4%`、單盲 Exp 5A **`75.5 ± 1.2%`**（末輪未選模 `75.1 ± 1.7%`），選中種子 **`130/169`**（梯形面積 `115.00`）、Exp 6A $\mu=0.85$ `0.058 m`、Exp 8 Zero-Shot **`20/20`**、PyTorch↔MATLAB `4.55e-13`、Simulink 8D `6.66e-16`。

5. **問題五｜文獻先例與拓展定位修正**
   - 逐篇實查 `[3]`–`[12]`，於 `obsidian_workspace/06_Chinese_Full_Report.md` 與本機 `paper/main.tex` 明確區分：
     - 甩尾先例：非線性平衡／回授與模型反演 `[3], [4], [6]`、穩態 LQR `[5]`、切換式甩尾停車 `[8]`、監督式前饋 NN + MPC `[12]`、無模型強化學習 `[10], [11]`；
     - 本研究移植與拓展：將一般受限 MPC／DARE 穩定性理論 `[7]`（Rawlings et al.）與 RTI-SQP 即時最佳化架構 `[9]`（Diehl et al.）拓展至極限穩態甩尾，並於 `[10], [11]` 基礎上拓展旋轉不變 5D 歷史堆疊與摩擦域隨機化（`RL-DR-Hist`）。

## 驗證結果
- **MATLAB 單元測試**：單一全新 R2026a 工作階段執行全 8 套件取得 **63 / 63 PASS**（0 Failed / 0 Incomplete）。
- **GitHub Markdown / MathJax 稽核**：經線上 `gh api /markdown` 檢查 `README.md` 與 `obsidian_workspace/*.md`（872 個數學區塊）**0 渲染錯誤、0 禁用巨集、0 殘留 `$`、0 斷裂連結**。
- **本機 LaTeX 編譯**：於 `texlive/texlive:latest-medium`（非 root）重編 `paper/main.pdf`（904,722 bytes），**0 Warning / 0 Overfull hbox**，並維持 `.gitignore` 排除不推送至 GitHub。
- **禁止詞彙與隱私檢查**：現行文件 0 命中禁止用語、0 私人 IP、`paper/` 0 追蹤。
- **二次全倉收尾稽核（同日補齊）**：全面清零殘留「平滑摩擦圓 / `smooth friction circle`」舊稱（全改為「含底限摩擦圓 / `floor-regularized friction circle`」）、將 `README.md` / `web/` / `02_Master_Task_Plan.md` 殘留測試數更新為 `63/63 PASS`、並將中文報告與網頁 `μ=0.85` 精準限定為「主力四組唯一恢復 / 達標」，重跑 `web/build_web_data.py` 與線上 GitHub Markdown API（10 檔、872 數學區塊 0 錯誤）。
