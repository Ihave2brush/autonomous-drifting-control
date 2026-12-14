# Research Progress

## 2026-12-14 Exp 10 完整版（2,480 次量測雜訊與致動延遲矩陣）

已完成 28/28 區塊共 2,480 次唯一試驗與 320 個條件組（總存活 1,913、恢復 922）；`verify_full_matrix.py` 確認與 16 組基準、96 次快速版重疊鍵全數相符，NMPC 16/620 試次警告步經 `quadprog` 重播確認存活與恢復判定零翻盤，並已同步更新 `web/` 互動探索器（Exp 10 + Table V）、[完整繁體中文報告](../obsidian_workspace/06_Chinese_Full_Report.md) 5.7 節與 [最終口頭報告指引](../obsidian_workspace/07_Oral_Presentation_Guide.md)。見 [完整版紀錄](logs/2026-12-14_exp10_full_matrix.md) · [REPORT.md](../results/exp10_sensing_delay/20261214T060001Z_full_matrix_a9d73443/REPORT.md)。

## 2026-12-14 Exp 10 NMPC 警告診斷

24 個快速版 NMPC 案例重播一致；兩個警告步經獨立 QP 後端交叉驗證，控制輸出與恢復判定相同。見 [診斷紀錄](logs/2026-12-14_exp10_nmpc_warning_audit.md)。

## 2026-12-14 Exp 10 獨立實驗

包裝器測試 5/5、歷史基準對照 16/16，快速版 96 次中 84 次存活、77 次恢復。見 [實驗紀錄](logs/2026-12-14_exp10_sensing_delay.md)。

## 2026-12-14 研究計畫與設定說明同步

已依 Exp 1–9 的既有結果更新研究計畫，並核對五份設定 JSON 的版本。見 [核對紀錄](logs/2026-12-14_plan_config_sync.md)。

## 2026-12-02 第二輪 25 項外部審查全面修正（ADR-020，Protocol v1.4 / Schema v1.1）

針對 GitHub 版本 `05a66b6` 之 25 項外部綜合審查逐一修復程式碼、升級評測協議並重跑全部實驗（Exp 4–9）、圖表與網頁，並同步更新 `README.md` 與 `obsidian_workspace/` 全套中文文件（**註：依使用者指示，本輪暫不更新／重編本機英文 IEEE 雙欄論文 `paper/main.tex` 與 `paper/main.pdf`，已於下方明確標注為待辦**）：

- **四項程式與重現性缺陷修復（#1, #2, #5, #12）**：
  - `#1` 修復 `controllers/nmpc_controller.m` 無條件覆寫 `qp_opts.solver_backend` 為 `'base_matlab'` 的缺陷，並於 `run_exp09_toolbox_audit.m` 執行期斷言雙後端名稱；真實切換官方 `quadprog` 後 Exp 4 六案全數恢復，最大穩態 $e_r$ RMSE 差 `0.00174 m`、軌跡差 `0.00819 m`、暫態輸入差 `5.089° / 678.7 N`，且自寫 `solve_qp_base`（`1.611 ms`）較官方 `quadprog`（`7.171 ms`）快 **`4.45×`**。
  - `#2` 修復 `python/train_rl_ppo.py` 逾時截斷時 `next_obs_pre_reset` 與重設緩衝區共用張量遭 `_reset_envs` 原地覆寫的缺陷，新增 `tests/test_ppo_truncation_bootstrap.py`（Docker PyTorch **5/5 PASS**），並於 RTX 5090 全套重訓 4 組消融 × 3 種子。
  - `#5` `controllers/rl_policy_controller.m`、`experiments/exp07_rl/run_exp07_rl.m` 與 `tests/test_rl_policy.m` 改為優先讀取倉庫已追蹤之 `_policy.json`；實測將 `results/exp07_rl/policies/*.mat` 全部移走之乾淨 clone 狀態下，全套 8 組 MATLAB 測試 **`65 / 65 PASS`**。
  - `#12` 修復 `run_exp09_toolbox_audit.m` 當 `skip_lmpc_roa=true` 時硬寫 `59, 59, 0` 的問題，改誠實輸出 `roa_recomputed` 旗標（完整實測 `roa_recomputed: true`, `59 vs 59`, `0` 差）。
- **Protocol v1.4 / Schema v1.1 指標與遙測升級（#3, #4, #6–#11）**：
  - `#3` 平滑度補算初始控制指令 $u_0 \to u_1$ ：Exp 4B (`+3 m`) 中 Linear MPC 升至 `1.88°/s`、`RL-DR-Hist` 以 **`1.73°/s` / `1.30 kN/s`** 躍升全場轉向與推力雙通道最平順（5B-B1 亦為 `12.32°/s` / `2.72 kN/s` 雙冠）。
  - `#4` CPU 耗時分列「共同 17 案命名集」與「186 案全套」並附步數與早退數（17 案：`LQR 0.0016`、`RL 0.0070`、`LMPC 0.0872`、`NMPC 2.300 ms`；186 案：`LQR 0.0015`、`RL 0.0071`、`LMPC 0.339`、`NMPC 2.016 ms`, Max `21.14 ms`）。
  - `#6`（使用者拍板選項 A）恢復判準收緊為**全程通過 500 Hz 子步邊界且至 $t=20\text{ s}$ 終點連續維持 $\ge 1.5\text{ s}$ 於四維路徑–姿態恢復帶**，並加記 `first_hold_1_5s_s`、`in_band_at_end`、`last_exit_time_s`、`final_in_band_duration_s`（`NMPC_6A_mu_095` 正確翻轉為未恢復）。
  - `#7` 明確命名「路徑–姿態恢復帶（不含車速 $V$ ）」並於主表、圖六與報告並列 Exp 6A $V$ RMSE（揭示固定 $R^{\ast}=25\text{ m}$ 下 $V_{\mathrm{phys}}(\mu)\approx 15\sqrt{\mu}$ 物理定律：`RL-DR-Hist` 於 $\mu=0.85$ 達 `0.329 m` / `V=1.30 m/s`、於 $\mu=1.15$ 達 `0.074 m` / `V=1.16 m/s`，5/6 恢復）。
  - `#8–#11` 補齊 `ss_window_complete` 旗標、MATLAB 與 PyTorch 雙平台 **500 Hz RK4 子步終止**（於 `t=3.190 s` 攔截 `NMPC_6A_mu_070`）、30 欄時序 CSV 匯出 `mu_scale_f/r`，以及分離的求解器收斂遙測（LMPC 嚴格收斂 `99.997%` / `4` MaxIter；NMPC 嚴格收斂 `99.994%` / `20` MaxIter / `2` 重試 / `0` 無解與備援）。
- **追加因果消融、宣稱精準化與文獻補齊（#13–#25）**：
  - `#17` 新增**無約束 Linear MPC 169 點消融**：精確得 `27/169`（面積 `22.75/144`）與 LQR-5D 100% 相同，因果證明有約束版 `59/169` 全 `+32` 點源自顯式約束。
  - `#18` 補齊完整 **2×2 RL 消融**（新增 `RL-Hist`，固定 $\mu, K=6$ ）：`RL-Base` `47.3±33.5%`、`RL-Hist` `75.3±1.7%`（證明純歷史即可消滅崩潰，但 6A `0.85/1.15` 均不收斂且域內僅 `44` 點）、`RL-DR` `0.6±0.8%`、`RL-DR-Hist` `75.7±1.7%`（選中 `127/169`, 域內 `74` 點, Exp 6A `5/6` 恢復）。
  - `#13–#16, #19–#25` 全面收緊宣稱邊界（2D 有限時間恢復域、圖五／表二分列域內與外插恢復點、數值反打平衡存在視窗、3D 雙曲條件與 $V>0, \rho>0$ 條件、Exp 8 給定平衡參考下 `RL-DR-Hist` `18/20` 嚴格整定／`20/20` 存活、不外推未測 ECU 延遲、分精度分通道報告 `f64`/`f32` 對齊誤差、補入 `[18] Mehrotra (1992)`）。
- **最終收尾微調（2026-12-02 課堂報告交付精簡）**：於 `controllers/solve_qp_base.m` 補上官方 `quadprog` 達迭代上限（`exitflag == 0`）時須先檢查約束違背量 `viol <= 1e-3` 方可標為可用，於 `run_exp09_toolbox_audit.m` 補寫 Exp 4 逐案恢復計數並通過 `test_linear_mpc` + `test_nmpc` 13/13 測試；收緊三處表述（Simulink 重播相同控制命令之 8D 軌跡一致、名義點線性化模型具局部能控性、本次 3 種子表現較穩定）、補註 `5/6` 為驗證選中代表種子（3 種子 `4, 5, 4 / 6`）、清除 `03`/`04` 舊版殘留圖說數字、於摘要與結論明列「結果來自 3-DOF 單軌定圓模擬且部分大擾動跨越輪胎純側偏參考角域」，並依使用者指示將參考文獻由 18 篇精簡為直接對應本研究之 **12 篇核心實查文獻**（明確將 `[7]` Cutler & How 標為模擬輔助 RL）。
- **待辦事項（尚未執行，明確標注）**：
  - **`[ ]` 英文 IEEE 雙欄論文原稿與編譯 PDF（`paper/main.tex`、`paper/main.pdf`、`obsidian_workspace/paper/main.pdf`）**：依使用者指示本輪先跳過，本機現存檔案仍為 ADR-019 舊版；待下輪直接引入本輪已自動生成之 `results/ieee_tables/table{2,3,4}_*.tex` 與 `results/ieee_figures/fig{4,5,6}_*.pdf` 同步更新內文並以 TeX Live 容器重編 PDF。
- 詳見日誌：[2026-12-02_round2_25item_rigor_overhaul.md](logs/2026-12-02_round2_25item_rigor_overhaul.md)。

---

## 2026-12-02 外部審查 5 項嚴謹性修正與 RL 獨立驗證集重訓（ADR-019）

針對外部技術審查指出之 5 項問題逐一核實並完成全套修正與實驗重跑，同步更新中文報告、網頁、LaTeX 表格與本機英文論文（`paper/` 仍保留本機不推上 GitHub）：

- **問題一（輪胎摩擦圓可微性敘述）**：修正 `models/vehicle_tire_axle.m` 註解與中英文報告，精確描述 `max` 下界為全域連續（ $C^0$ ）分段平滑函數（切換點 $0.99875\,q_r$ 左右導數 $-19.975$ 與 $0$ ），並註明在名義乾地致動器區間 $[0, 8{,}500\text{ N}]$ 內嚴格為 $C^\infty$ 。
- **問題二（Exp 5A RoA 面積指標 `146 > 144`）**：新增邊界加權二維梯形面積函式 `eval/compute_roa_area_trapz.m`（滿域嚴格 $60\times 2.4=144.0\text{ deg}\cdot\text{rad/s}$），更新 4 支實驗腳本、`config/eval_schema.json`、`eval/evaluate_run.m`、`tests/test_eval_harness.m` 與 `plotting/generate_ieee_tables.m`；四控制器梯形面積修正為 LQR `22.75`、Linear MPC `50.25`、NMPC `126.50`、RL-DR-Hist `115.00`（恢復點數 `27 / 59 / 146 / 130 / 169` 不變）。
- **問題三（§4.7 工具箱審計反例揭露）**：補列官方 `nlmpc`（`fmincon`, `MaxIter=40`）於 Exp 4A 案例 `4A_p3deg_p05m` 未恢復反例（最大 $|e_r|=6.23\text{ m}$、單步 `1,005 ms`），補充 NMPC 內層 QP 替換官方 `quadprog` 零軌跡差驗證，並將「169 點 RoA 零差異」明確限縮於 LQR（`dlqr`）與 Linear MPC（`quadprog`）。
- **問題四（RL 嚴格獨立驗證集重訓，方案 C）**：於 `python/train_rl_ppo.py` 實作與 Exp 4A–6C 及 Exp 8 零重疊之 **161 點離網格獨立驗證集**（含 `12×12` 錯位網格中心與互斥摩擦／脈衝／坑洞參數，程式斷言驗證零交集），在 Docker（`pytorch/pytorch:2.7.1-cuda12.8-cudnn9-runtime` + RTX 5090）重訓全部 3 組消融 × 3 種子並匯出；重跑 MATLAB `test_rl_policy`（5/5 PASS）、`run_exp07_rl`、`run_exp08_radius_gen`（`RL-DR-Hist` Zero-Shot 仍 `20/20`）及全套 `Fig. 4–6` / `Table II–IV` / `web/`。`RL-DR-Hist` 3 種子單盲 Exp 5A RoA 達 **`75.5 ± 1.2%`**（末輪未選模 `75.1 ± 1.7%`；驗證選中 seed 2 達 `130/169`），`RL-DR` 驗證選中 seed 0 僅 `36/169` 且末輪跌至 `18.5 ± 12.8%`。
- **問題五（文獻定位精準化）**：明確區分甩尾先例（`[3]–[6], [8], [10]–[12]`，修正 `[6]` 為非線性回授／模型反演、`[8]` 為切換式甩尾停車、`[12]` 為監督式 NN + MPC）與本研究移植拓展之通用理論（`[7]` Rawlings 受限 MPC 理論、`[9]` Diehl RTI-SQP 架構）。
- **全面驗證**：8 套 MATLAB 單元測試 **63 / 63 PASS**；線上 GitHub Markdown API 檢查 8 份核心文件（872 個數學區塊）**0 錯誤**；本機 `paper/main.pdf` 於 TeX Live 容器重編 **0 Warning / 0 Overfull**。詳見日誌 [2026-12-02_review_rigor_fixes_and_rl_val_retrain.md](logs/2026-12-02_review_rigor_fixes_and_rl_val_retrain.md)。

---

## 2026-12-02 GitHub 上傳歸檔整理與乾淨發布分支建立（`github-main`）

依使用者指示完成 GitHub 推送前全專案歸檔、隱私清理與文件整併，並依確認方案暫時排除最終英文論文／PDF（`paper/`、`obsidian_workspace/paper/`，本機原檔完整保留），同步建立不含歷史論文 PDF 與本機私人 IP 的乾淨發布分支 `github-main`（原 `main` 完整開發歷史保留未動；未建遠端、未 push）。

- **排除與清理**：更新 `.gitignore` 排除 `/paper/`、`/obsidian_workspace/paper/` 與 `/obsidian_workspace/.obsidian/`；於 `obsidian_workspace/00_Dashboard.md` 清除私人 Tailscale IP 與主機帳號；將 `obsidian_workspace/01..04` 之 `file:///` 本機絕對連結改為 GitHub / Obsidian 相對連結。
- **目錄與說明更新**：全面改寫根目錄 [README.md](../README.md) 與 4 份過時子目錄說明（`config/`、`models/`、`tests/`、`results/`），修正 `results/` 兩處早期禁用詞彙，清楚呈現專案結構、成果總表、快速啟動指令與中文報告主入口（[06_Chinese_Full_Report.md](../obsidian_workspace/06_Chinese_Full_Report.md)）。
- **詳見日誌**：[2026-12-02_github_release_prep.md](logs/2026-12-02_github_release_prep.md)。

---

## 2026-12-01 中文完整報告與口試總整理改寫（定義＋白話＋實測架構）

延續 2026-11-30 已完成之 P6 10 頁英文 IEEE 雙欄論文（`paper/main.pdf`）、§4.7 官方 MathWorks Toolbox 交叉審計（`run_exp09_toolbox_audit.m`）、Exp 8 跨半徑泛化（`20/20` 含零樣本 RL）、互動展示網站（`web/`）與 Obsidian 知識庫（`obsidian_workspace/`），本次完成文件改寫與同步：

- 重寫 [06_Chinese_Full_Report.md](../obsidian_workspace/06_Chinese_Full_Report.md)：採「先列清楚嚴格定義／目的 → 再白話講物理解釋與原因 → 附完整實測數據與圖表」結構，新增研究六步驟全局藍圖、Exp 3「Jacobian 特徵值 vs. 二次式 Hessian」鞍點判定說明、鞍點不穩定與控制器難度之兩層邏輯、建立後續模擬可行依據的 **7 項前置檢查條件**，以及 Exp 4–8 統一考場成功／失敗判準與全實驗機理解析。
- 同步更新 [01_Executive_Summary_and_QA.md](../obsidian_workspace/01_Executive_Summary_and_QA.md)（補齊 7 項前置檢查與新增口試 Q0）及 [00_Dashboard.md](../obsidian_workspace/00_Dashboard.md)。
- 文件檢查全數通過：8 張 Markdown 表格欄數 0 錯位（表內絕對值／範數全面採 `\lvert/\rvert/\lVert/\rVert`）、9 項 Obsidian 圖檔與文件連結全數存在、禁止用語 0 命中、`git diff --check` 0 警告。本次為純文件任務，未啟動 MATLAB、未改動任何程式碼、凍結 JSON 或英文論文。詳見日誌 [2026-12-01_chinese_report_rewrite.md](logs/2026-12-01_chinese_report_rewrite.md)。

---

## 2026-11-29 Batch 2 完成（Gate P4 NMPC + Gate P5 RL 獨立驗收通過）

Batch 2 已完成 Tier 2 NMPC（P4）與 Tier 3 RL（P5，Exp 7 三組消融 × 3 種子）之實作、全套 Exp 4A–6C 統一評測、IEEE 向量圖表與自動 LaTeX 表格生成，並通過獨立稽核。所有歷史 S0 / S1 紀錄保留於下方。本次依規定停於未提交狀態（未執行 `git commit` / `git push`）。

| 階段 | 狀態 | 關鍵量化驗收結果 |
| --- | --- | --- |
| P0–P3（Batch 1） | 已通過並凍結 | Option B 輪胎、3-DOF Plant、平衡點（ $V^{\ast}=15.0\text{ m/s}, R^{\ast}=25\text{ m}$ ）、Simulink/PyTorch 等價、LQR-5D（RoA `27/169`）與 Linear MPC（RoA `59/169`） |
| **P4（Tier 2 NMPC）** | **已通過 Gate P4** | `test_nmpc.m` 6/6 PASS；Symbolic 變分 RK4 + 自適應 RTI/SQP，沿用凍結 Tier 1 權重；Exp 5A RoA **146/169 (86.39%)**；163,282 步 0 無解／0 備援；CPU Mean `1.911 ms` / P95 `4.406 ms` |
| **P5（Tier 3 RL）** | **已通過 Gate P5** | `test_rl_policy.m` 5/5 PASS；RTX 5090 4,096 envs × 19.66M 步/種子 × 3 種子（`~208 s/seed`）；`RL-DR-Hist` 3 種子 RoA `75.7 ± 1.3%`（最佳 **130/169, 76.92%**）；Exp 6A $\mu=0.85$ 唯一恢復（`e_r=0.058 m`）；PyTorch↔MATLAB 差 `4.55e-13`；Simulink 閉迴路 8D 差 `6.66e-16`；CPU 推論 `0.0072 ms` |
| **全套測試與圖表** | **62/62 PASS** | 8 套 MATLAB 單元測試全數通過；產出並視覺檢查 `fig4_all_waveforms`、`fig5_all_roa`、`fig6_robustness`（PDF + PNG）及自動生成 `table2_controller_comparison.tex`、`table3_rl_ablation.tex` |
| P6 & §4.7（Batch 3） | Pending | 待人工審閱後啟動 IEEE 雙欄論文撰寫與選用之官方 Toolbox 交叉審計 |

完整驗收日誌見 [2026-11-29_batch2_p4_p5.md](logs/2026-11-29_batch2_p4_p5.md)；專案總活文件已同步更新於 `02_methodology_and_tool_decisions.md` (`v1.2`) 與 `03_verification_and_experiment_log.md` (`v1.4`)。

---

## S1 歷史進度（2026-11-18 – 2026-11-19，保留原紀錄）

更新 2026-11-18，本次任務 S1，使用者已明確授權執行與本地 commit。S0 基礎提交 `b1de0a7` 已確認，開始時 main 乾淨。

| 階段 | 狀態 | 下一步 |
| --- | --- | --- |
| S0 | 已完成文件與本地提交 | 本次 S1 執行授權滿足後續啟動前置 |
| S1 | S1.1–S1.4 / A–G 技術交付完成，待人工驗收 | 審閱來源、誤差、假設及重現性 |
| S2–S9 | 未開始 | S1 人工驗收及逐階段授權 |

已採用官方乘用車 MF52 輸出擬合，完成 linear、pure lateral、combined-slip 與實驗入口。兩個全新 MATLAB 工作階段各 14/14 tests、14/14 metrics 通過，重跑差為零。圖表及證據見 [S1 驗收摘要](s1_validation_summary.md)。正式 runs 為 `20261117T160530638Z_1d6ba464`、`20261117T160612199Z_58c6a8a6`。

未解問題屬 S2 或研究限制，包括車體與軸載參數、單輪至車軸、後軸力可達性、摩擦等向性假設的人工接受。S1 固定工況的必要來源與驗證欄位已填。未取得量測資料，不宣稱真車精度。完成後停止等待人工驗收。

## 2026-11-19 技術文件整理

新增 [S1 技術報告](s1_technical_report.md)，整合研究目標、官方模型操作與擬合、公式 / 參數、三類圖、實際測試及重現性，以及車輛模型 / NMPC 的後續用途。依使用者追加要求列出尚需分析的載重適配、完整 combined-slip 對照、候選甩尾域誤差、NMPC 導數 / 邊界與敏感度，均標為待分析建議。

本次為文件任務，引用既有 S1 結果，未啟動 MATLAB 或執行新數值分析。S1 仍待人工驗收，S2 保持未開始。本次未建立新 commit。

## 2026-11-19 用語修訂與 S1 待確認事項

S1 技術報告更新為 1.1，現行文件改用「規格」、「介面」、「使用條件」或「紀錄規範」等具體說明。第 10 節分為 S1 驗收待確認事項、建議補強的輪胎分析，以及後續階段所需工作。

S1 現有數值檢查已完成，仍待人工接受誤差預算、固定單輪工況、等向摩擦圓假設與 IP 單位歧義的紀錄方式。分區誤差、完整 combined-slip 對照及導數曲線列為補強建議，尚未執行；車體與輪載適配歸入 S2 前準備。

## S0 歷史進度（保留原紀錄，以下非目前狀態）

更新：2026-11-17；本次任務 S0。文件與管理架構完成，等待人工驗收；不啟動 S1。Git 初始為 main / 無 commit / 全部未追蹤；本次本地 commit 結果以最終回報及 git log 為準。

## 階段與驗收

| 階段 | 狀態 | 驗收 / 下一步 |
| --- | --- | --- |
| S0 | 文件交付完成 | 結構、保留雜湊、連結、JSON / CSV、Git 忽略規則與 whitespace 查核見本次 log；待人工確認 |
| S1 | 未由本次啟動；既有內容待審查 | 先人工授權，再執行工作包 A–G；不把既有程式當已驗收 |
| S2–S8 | 未開始 | 各自前置階段驗收及人工授權 |
| S9 | 選擇性，未開始 | 核心後另行立案 |

## 已完成

- 檢查所有既有文字文件、MATLAB 原始碼、JSON 與 Git 分支 / 狀態；MAT 僅盤點檔案與 hash，未載入分析。
- 建立單一 research_plan，S0–S9 每階段八項要求；S1 詳細任務及數值 / 來源 / 重現性關卡。
- 更新 README、AGENTS、實驗與目錄說明；建立模型規格、來源索引、決策、交接、實驗紀錄規範及未執行樣板。
- 舊計畫完整快照留存，implementation_plan 改索引，歷史規格加註過時狀態。
- .gitignore 允許 results 文字證據，預設排除二進位 / 大型結果與敏感設定。

## 接手衝突與處理

1. 舊文件稱無模型 / 測試，但已存在 config/tire_parameters.m、models/pacejka_lateral.m、models/combined_slip.m、tests/test_tire_model.m 及 experiments/exp01_tire/fit_official_lateral.m。原檔未改，全部待查核。
2. results/exp01_tire 已有 initial_fit.json、initial_fit.mat、official_probe.mat，舊紀錄稱僅 CLI 探測。原產物未改，未確認來源、環境、擬合或數值結論；JSON 保留版本控制，MAT 依規則忽略，hash 留存清冊。
3. 舊狀態稱 S1 已授權；本次明確只授權 S0，現行停止點取代舊續作文字。
4. 舊 proposal / exp01 考慮 kappa、純縱滑及輪速；現行核心為 delta / Fx_r，不要求這些動態。原文字保留為歷史，不作現行規格。
5. 舊規則不擅自 commit；本次使用者明確要求可行時 commit，故允許本地初始化提交；不推送、不建立遠端。

## 阻礙與 Pending

- 物理參數 / 車型 / 輪胎未正式核定，需來源、單位、有效工況與單輪 / 軸對照。
- 既有擬合數字缺完整 run provenance；舊 MATLAB CLI 失敗記錄不是本次環境檢查，也不是確定授權問題。
- MathWorks 指定網頁本次顯示 R2026b，R2026a 的資料 / API 可用性未驗證。
- 數值門檻、有效域、低速處置、軸載、摩擦縮放、控制限制與設計半徑皆 Pending。

## 測試狀態

S0 文件檢查通過項目及數量見 [研究紀錄](logs/2026-11-17_s0_harness.md)。MATLAB / Simulink / 輪胎數值測試本次全部未執行；無新的模型、圖表、數值實驗結果。下一步僅人工審閱 S0；收到明確 S1 授權後先查核來源與既有內容。
