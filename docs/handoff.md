# Handoff

## 2026-12-14 Exp 10 完整版結案與交接

Exp 10 完整版（2,480 次 / 320 組）驗證、`REPORT.md` 與 `recovery_matrix.png`（亦副本整理至 `obsidian_workspace/figures/exp10_recovery_matrix.png`）、互動網站 `web/`（Exp 10 探索器與 Table V）與 [最終口頭報告指引](../obsidian_workspace/07_Oral_Presentation_Guide.md) 皆已完成並依授權納入 Git 與同步 GitHub `origin/main`。後續待辦：(1) 階段人工正式簽核驗收（現維持未簽核狀態）；(2) `40×` 未濾波白雜訊因高頻修盤打斷終點 `1.5 s` 持續入帶致四控制器皆 `0/200` 恢復（仍各有 `95–147/200` 存活），若要評估強雜訊實車濾波表現須另行納入狀態觀測器／低通濾波實驗；(3) 英文雙欄論文 `paper/main.tex` 與 PDF 依 Exp 4–10 最新數據同步重編。見 [完整版紀錄](logs/2026-12-14_exp10_full_matrix.md)。

## 2026-12-14 Exp 10 NMPC 警告診斷

完整版評估為可有條件執行，建議保留逐步警告與求解狀態供複核。完整版尚未啟動。見 [診斷紀錄](logs/2026-12-14_exp10_nmpc_warning_audit.md)。

## 2026-12-14 Exp 10 獨立實驗

基準與快速版已完成。完整版尚未執行；解讀快速版請保留 12 次側滑角超限與 NMPC 求解器警告。見 [實驗紀錄](logs/2026-12-14_exp10_sensing_delay.md)。

## 2026-12-14 研究計畫與設定說明同步

查閱研究計畫首頁可確認 Exp 1–9 的交付範圍與人工驗收依據。英文論文同步重編仍待辦。見 [核對紀錄](logs/2026-12-14_plan_config_sync.md)。

## 2026-12-02 第二輪 25 項審查修正、Protocol v1.4 全重跑與乾淨 Clone 驗證完成（英文 PDF 標注待辦）

更新 2026-12-02，已完成針對 GitHub `05a66b6` 之全部 **25 項外部審查修正（ADR-020，Protocol v1.4 / Schema v1.1）**，含 4 項程式／重現性缺陷修復、無約束 Linear MPC 消融、2×2 完整 RL 消融於 Docker RTX 5090 重訓、Exp 4–9 全數重跑、Fig. 4–6 與 Table II–IV 自動更新、互動網站重建、`README.md` 與 `obsidian_workspace/` 全套更新並同步 GitHub。

### 本次驗證狀態
- **乾淨 Clone 純 JSON 全套測試（#5）**：移除全部 gitignored `results/exp07_rl/policies/*.mat` 後，8 套 MATLAB 單元測試 **65 / 65 PASS, 0 Failed**（`Simulink 8D` 閉迴路誤差 `1.44e-15`）；Docker PyTorch `tests/test_ppo_truncation_bootstrap.py` **5 / 5 PASS**。
- **核心實驗與審計**：無約束 Linear MPC `27/169` vs. 受限 `59/169`（因果隔離 `+32` 點）；NMPC 內層真換官方 `quadprog` 差 `1.74 mm` RMSE / `8.19 mm` 軌跡且自寫快 `4.45×`；2×2 RL 消融 `RL-Base 47.3% / RL-Hist 75.3% / RL-DR 0.6% / RL-DR-Hist 75.7%`（選中 `127/169`, 域內 `74` 點, Exp 6A `5/6` 恢復含 `0.85: 0.329 m` 與 `1.15: 0.074 m`, 4B/5B 雙雙拿下最平順排名）；Exp 8 `RL-DR-Hist`（凍結權重＋目標平衡參考）達 `18/20` 嚴格整定／`20/20` 存活（`Linear MPC` 與 `NMPC` 皆 `20/20`）。
- **最終收尾精簡**：已補齊 `solve_qp_base.m` 達迭代上限之約束檢查（`test_linear_mpc` + `test_nmpc` 13/13 PASS）、收緊 Simulink 重播／局部能控性／3 種子穩定性三處措辭、加註 `5/6` 代表種子（3 種子 `4, 5, 4 / 6`）、清除舊圖說殘留數字、於摘要與結論補齊定圓模擬與輪胎外插總括說明，並將參考文獻由 18 篇精簡至直接相關之 **12 篇核心實查文獻**。
- **GitHub 呈現與隱私稽核**：線上 `gh api /markdown` 驗證全套追蹤 `.md` 文件 0 數學錯誤、0 殘留 `$`、0 禁用詞、0 斷裂連結；`paper/` 與 `obsidian_workspace/paper/` 維持 `.gitignore` 排除。

### 下一個明確動作（待辦標注）
- **`[Pending]` 同步更新並重編英文 IEEE 雙欄論文（`paper/main.tex` → `paper/main.pdf` 與 `obsidian_workspace/paper/main.pdf`）**：依使用者指示本輪先跳過英文 PDF；自動生成之 `results/ieee_tables/table{2,3,4}_*.tex` 與 `results/ieee_figures/fig{4,5,6}_*.pdf` 皆已就緒，下輪僅需同步 `paper/main.tex` 內文並以本機 `texlive/texlive:latest-medium` 容器重編即可（待日後確認公開時再解除 `.gitignore` 中 `/paper/` 規則）。

---

## 2026-12-02 審查 5 項嚴謹性修正與 RL 獨立驗證集重訓完成並同步 GitHub

更新 2026-12-02，已完成外部審查 5 項問題（輪胎 $C^0/C^\infty$ 精確描述、二維梯形 RoA 面積 `/144.0`、§4.7 `nlmpc` Exp 4A `6.23 m` 反例揭露、RL 161 點互斥獨立驗證集 Docker RTX 5090 全套重訓與 MATLAB Exp 7/8 重跑、文獻先例與拓展定位修正）以及全套文件、網頁與本機英文論文同步。

### 本次驗證狀態
- **MATLAB 全套單元測試**：8 套件 **63 / 63 PASS**（新增 `testTrapezoidalRoAAreaDomainBounded`）；Simulink 8D 閉迴路誤差 `6.66e-16`；PyTorch↔MATLAB 動作差 `4.55e-13`。
- **RL 單盲評測（161 點互斥獨立驗證集選模）**：`RL-DR-Hist` 3 種子獨立驗證 RoA `78.9 ± 1.4%`、單盲 Exp 5A RoA `75.5 ± 1.2%`、末輪未選模 `75.1 ± 1.7%`，驗證選中 seed 2 達 `130/169`（梯形面積 `115.00/144.0`）、Exp 8 Zero-Shot `20/20`；`RL-DR` 驗證選中 seed 0 僅 `36/169` 且末輪退化至 `18.5 ± 12.8%`。
- **GitHub 呈現與隱私稽核**：線上 `gh api /markdown` 驗證 `README.md` 與 `obsidian_workspace/*.md`（872 個數學區塊）0 錯誤、0 殘留 `$`、0 斷裂連結；`paper/` 與 `obsidian_workspace/paper/` 仍嚴格維持 `.gitignore` 排除（本機 `paper/main.pdf` 已同步重編，0 Warning / 0 Overfull）。

### 下一個明確動作
- 若未來確定公開英文雙欄論文 `paper/main.pdf`，解除 `.gitignore` 中 `/paper/` 規則後提交並同步 `github-main` 即可；現階段無待辦阻礙。

---

## 2026-12-02 GitHub 推送整備完成（本地雙分支：`main` 保留全歷史 ＋ `github-main` 乾淨發布分支）

更新 2026-12-02，已完成 GitHub 推送前歸檔整理、隱私清理、README 更新與乾淨發布分支 `github-main` 建置。嚴格遵守規則**未建立遠端、未執行 `git push`、未刪除本機任何 `paper/` 檔案、未啟動 MATLAB**。

### 分支配置說明
- **`main`（本機完整開發歷史）**：已提交本次 `.gitignore` 排除、隱私清理、README 與文件同步，完整保留所有歷史 commit 與本機 `paper/`、`obsidian_workspace/paper/` 原檔。
- **`github-main`（乾淨單一初始 commit，推薦推送至 GitHub）**：由整理後的乾淨工作樹建立 orphan 分支，歷史紀錄中完全不含 `paper/`（最終英文 PDF / TeX）、私人 Tailscale IP 或本機帳號資訊。

### 下一個明確動作（使用者開完 GitHub 空 Repo 後）
1. 在 GitHub 建立一個**空白**新 repository（先不勾選 README / `.gitignore` / License）。
2. 於本機執行（或提供 repo URL 由人工確認後執行）：
   ```bash
   git remote add origin <YOUR_GITHUB_REPO_URL>
   git push -u origin github-main:main
   ```
3. 未來待最終英文論文 PDF 確認可公開後，再將 `.gitignore` 中的 `/paper/` 移除並新增 commit 推送即可。

---

## 2026-12-01 中文完整報告重寫與本地文件提交交接

更新 2026-12-01，最後完成 **Obsidian 中文完整研究報告改寫與相關專案文件同步**，並依使用者明確授權建立本次本地 `docs` commit（不 push、不建遠端、不建 stage tag）。

### 本次更新與審閱交付物
- **中文完整研究報告重寫**：`obsidian_workspace/06_Chinese_Full_Report.md`（與 `paper/main.pdf` 全部公式、數據、圖一～圖六、17 篇文獻 100% 同步；全面改為「嚴格定義＋白話物理解釋＋實測數據」雙軌表達，詳列 Exp 3 一階 Jacobian 鞍點檢查、7 項前置可行依據與 Exp 4–8 考場成功／失敗規則）。
- **Obsidian 總覽與口試 Q&A 同步**：`obsidian_workspace/01_Executive_Summary_and_QA.md`（補齊 7 項前置檢查與新增 Q0 鞍點判別／控制器難度兩層邏輯）、`obsidian_workspace/00_Dashboard.md`（同步日期與導覽說明）。
- **專案管理紀錄**：`docs/progress.md`、`docs/handoff.md`、`docs/decisions.md`（新增 `D029`）與 `docs/logs/2026-12-01_chinese_report_rewrite.md`。

### 驗證與工作區狀態說明
- **文件檢查全部通過**：8 張表格 0 欄數錯位、9/9 Obsidian 連結與圖片檔存在、禁止用語 0 命中、`git diff --check` 0 警告。未啟動 MATLAB，未改動任何 `.m`/`.py`/`.json`/`.tex` 或數值結果。
- **保留既有未提交狀態**：工作區原已存在的 `D paper/OBSIDIAN_SETUP.md`、`D paper/build_pdf.sh` 與未追蹤 `obsidian_workspace/.obsidian/` 原封保留，未納入本次 commit。

### 下一個明確動作
- 若使用者需於 Obsidian 檢視或匯出中文 PDF，直接開啟 `obsidian_workspace/06_Chinese_Full_Report.md` 即可；如需進一步同步調整英文 `paper/main.tex` 敘事或清理前述兩個已刪除的舊腳本檔，待人工明確指示後再處理。

---

## 2026-11-29 Batch 2 → Batch 3 交接（Gate P4 + Gate P5 停靠點）

更新 2026-11-29，最後完成 **Batch 2（P4 Tier 2 NMPC + P5 Tier 3 RL + 獨立稽核 + IEEE 圖表與 LaTeX 總表）**。依明確指示停止於未提交狀態（未執行 `git commit` / `git push`），等待人工審閱後決定提交與啟動 Batch 3（P6 IEEE 雙欄論文撰寫）。

### 本次已驗證交付物
- **全套測試（62/62 PASS, 0 Failed）**：單一全新 MATLAB R2026a 工作階段通過 `test_tire_model` (14)、`test_vehicle_model` (11)、`test_equilibrium` (6)、`test_eval_harness` (9)、`test_lqr` (5)、`test_linear_mpc` (6)、`test_nmpc` (6)、`test_rl_policy` (5)。
- **檔案完整性稽核**：既有 S1 檔案與 5 份凍結 JSON 零修改；無 `__pycache__`/`.pyc`/暫存檔；無未授權 Toolbox 呼叫；所有新增／更新檔案禁止用語檢查 0 命中。
- **NMPC (Tier 2)**：`controllers/{generate_nmpc_dynamics,nmpc_controller}.m`、`controllers/generated/`、`experiments/exp06_nmpc/run_exp06_nmpc.m`、`tests/test_nmpc.m`、`results/exp06_nmpc/nmpc_tier2_summary.json`（RoA **146/169, 86.39%**，0 無解，Mean `1.911 ms`）。
- **RL (Tier 3)**：`python/{train_rl_ppo,export_rl_policy}.py`、`controllers/rl_policy_controller.m`、`experiments/exp07_rl/run_exp07_rl.m`、`tests/test_rl_policy.m`、`results/exp07_rl/{training_summary,rl_tier3_summary,simulink_rl_parity}.json`、`results/exp07_rl/policies/*.{mat,json}`（`RL-DR-Hist` 3 種子 RoA `75.7 ± 1.3%`、最佳 **130/169, 76.92%**、Exp 6A $\mu=0.85$ `0.058 m` 唯一恢復、Simulink 8D 差 `6.66e-16`、CPU `0.0072 ms`）。
- **IEEE 圖表與 LaTeX 表格**：`plotting/{plot_fig4_all_waveforms,plot_fig5_all_roa,plot_fig6_robustness,generate_ieee_tables}.m`、`results/ieee_figures/{fig4_all_waveforms,fig5_all_roa,fig6_robustness}.{pdf,png}`（皆完成高解析度 PNG 視覺檢查）、`results/ieee_tables/{table2_controller_comparison,table3_rl_ablation}.tex`。
- **研究日誌與活文件**：[2026-11-29_batch2_p4_p5.md](logs/2026-11-29_batch2_p4_p5.md)、`docs/{progress,handoff,decisions}.md`，以及 `/data/wheeledlab/drift_control_project/{02_methodology_and_tool_decisions,03_verification_and_experiment_log}.md`。

### 下一個明確動作
1. 人工審閱 `git status` / diff、三張 IEEE PNG 圖表與兩份 `.tex` 表格，確認後再執行本地 Git commit。
2. 獲准後進入 **Batch 3（P6）**：使用現成向量圖 `Fig. 1–6` 與自動生成 `Table II–III` 撰寫 IEEE 雙欄論文（含 3-DOF 單車假設邊界與 WheeledLab 隔離說明）；若未來補裝 MathWorks Control / Optimization / MPC Toolbox，則以預留之 `opts.solver_backend = 'mathworks_toolbox'` 執行 §4.7 求解器交叉審計。

---

## S1 歷史交接（2026-11-18 – 2026-11-19，保留原紀錄）

更新 2026-11-18，最後完成 S1 Tire Model Development and Validation，待人工驗收。本次提交 hash 以 git log / 交付回報為準。

## 下一個明確動作

等待人工審閱 [S1 驗收摘要](s1_validation_summary.md)、來源表與 [重現性結果](../results/exp01_tire/20261117T160612199Z_58c6a8a6/reproducibility.json)。人工接受誤差預算、固定單輪域與摩擦圓假設後，另行授權 S2。不得因 S1 通過自動實作車體或控制器。

正式 run `20261117T160612199Z_58c6a8a6` 包含完整配置、metadata、14 tests、14 metrics、MAT 與 PNG；獨立基準 `20261117T160530638Z_1d6ba464` 差異為零。MATLAB R2026a Update 5，Extended Tire Features 26.1.3，須沿用可用的沙箱外 CLI。已知圖形加速警告未阻止 PNG 輸出。

S2 前確認 m/Iz/lf/lr/g、前後單輪載重與輪胎來源，不能將固定 4300 N 擬合外推到不同載重。確認軸力分配、低速域、前軸縱向力假設、Fx_r / delta 限制。S1 的 pressure API 文件單位歧義與 MF52 輸出不變性已記錄，轉 MF62 時重查。

## 2026-11-19 文件補充

已新增 [S1 技術報告](s1_technical_report.md)。先讀第 1–3 節理解任務及官方模型流程，第 6–7 節查看圖表與既有驗證，第 9–10 節查看後續 NMPC 用途與建議分析。後續分析表不表示已執行或新增階段授權，仍依 research_plan 與人工確認推進。

本次僅整理 Markdown 及研究管理紀錄，未重新執行 MATLAB；沒有新數值結果或 commit。接下來仍是人工審閱 S1 與確認 S2 前的車體參數與輪載設定。

## 2026-11-19 修訂後的審閱重點

優先讀技術報告第 10.1 節，確認 S1 誤差、使用工況、摩擦圓假設及 IP 說明是否可接受。第 10.2 節列出可要求補強的輪胎分析，第 10.3–10.4 節說明 S2、S3 與 NMPC 的後續需求。這些分析仍待對應範圍確認，S1 狀態維持待人工驗收。

## S0 歷史交接（以下等待 S1 文字已由本次明確授權取代）


更新：2026-11-17。最後完成任務：S0 Research Project Harness and Planning。

## 現在的狀態

文件與研究管理架構完成；現行計畫為 research_plan.md，S1–S9 未由本次啟動。沒有啟動 MATLAB、安裝軟體、改模型、建立遠端、push 或 stage tag。本次本地 commit 結果請查看 git log 與最終回報，避免把 commit 自身 hash 回寫造成循環。

既有輪胎程式、設定、測試、擬合函數及產物原封保留，未驗證 / 未採認；詳見 progress.md 的衝突表與 history/s0_intake/manifest.json。歷史文件快照只供追溯，不能當續作授權。

## 下一個明確任務

**等待人工確認 S0 與明確授權 S1，停止自動工作。**

獲准後先做 research_plan.md 的 S1 工作包 A / B：查核既有原始碼與 initial_fit 產物的來源及可重現性，確認可取得的 MathWorks 乘用車資料 / 官方模型、MF 版本與 R2026a 相容性。只確認該階段必要環境能力；不得自行安裝或修復系統。若來源不足先報告具體缺口，不用既有數字或假設補齊。

之後才核定輪胎符號、公式 / 單位、適用域、單輪 / 軸與力輸入規則及容差，再審核 / 實作函數與 run_exp01.m。不能跳到 S2 或控制器。

## 未解問題

- 目標車種 / 輪胎、側向 B/C/D/E、Fz、mu 與工況，既有數字是否能由官方來源重現。
- 原始曲線偏移與無偏移簡化模型如何取捨；摩擦圓等向假設是否適用。
- 固定載重與前後軸合成；低速有效域、超限處理、驗收容差。
- 半徑、車體參數、限制與後軸力可達性；各後續階段工具需求。

## 接手流程

閱讀 AGENTS → research_plan → progress / handoff → git status / diff → 確認本次階段與授權。完成時做適用測試，更新進度 / 交接 / 決策 / 日期 log，檢查 diff，按授權 commit，回報結果與限制並停止。未執行的測試不得報通過。
