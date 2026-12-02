# 技術決策紀錄

日期：2026-11-17。Confirmed 表示本次範圍已確認，不表示物理模型已驗證。

| ID | 決策 / 狀態 | 理由 | 替代方案 / 再評估條件 |
| --- | --- | --- | --- |
| D001 | Confirmed：現行主要計畫僅 research_plan.md | 避免 implementation_plan 與 proposal 平行維護 | 原內容快照保留 history；變更方向須人工確認 |
| D002 | Confirmed：S0 文件後停止 | 本次明確範圍 | 不因既有 S1 程式或舊授權文字繼續實作 |
| D003 | Confirmed：3-DOF 後驅乘用車、delta / Fx_r | 對應研究核心，避免額外輪速狀態 | 扭矩 / kappa 或輪速動態需新增規格與人工授權 |
| D004 | Confirmed：MathWorks 官方參數 / 模型 / 資料優先 | 可追溯及符合需求 | 不足時記阻礙；其他來源需明確核定，不能任填參數 |
| D005 | Proposed：無偏移四係數 lateral MF + 等向摩擦圓 | 可測試的簡化第一版候選 | 偏移模型 / 橢圓 / 完整 MF；依資料與誤差再決定 |
| D006 | Pending：目標車種、輪胎、MF 版本與所有物理數值 | 既有係數未有完整核定證據 | S1 重現來源、擬合與適用域後採用 |
| D007 | Proposed：平路、固定軸載、零外傾、理想量測 | 控制研究初版候選假設 | 載重轉移 / 阻力 / 估測依證據與階段另定 |
| D008 | Confirmed：共用 Plant 與公平比較 | 避免為控制器改物理條件 | 預測模型可近似但必須記差異 |
| D009 | Confirmed：保留接手檔案，程式 / 擬合結果待查核 | 舊文件與檔案事實衝突，不能刪除或假稱通過 | S1 來源審查；原文及 hash 留存 history |
| D010 | Confirmed：文字 metadata / metrics / summary 可追蹤，大型產物預設忽略 | 兼顧研究證據與 repository 體積 | 必要大型資料逐檔另議；不得全忽略 results |
| D011 | Confirmed：本次允許本地初始化 commit，不 push、不設遠端 / 全域 identity | 使用者本次明確授權，取代舊「不擅自提交」的無授權限制 | 未來 commit 依任務授權；本次不建 stage tag |
| D012 | Pending：誤差門檻、時間步長、求解器、控制週期 / 限制 | 需來源、數值誤差或研究需求依據 | 既有 fit_*_limit 只是待查核設定，不能直接當驗收依據 |

每次新增決策需記日期、狀態、理由、替代方案與驗證條件；歷史狀態不可覆寫成已驗證。

## 2026-11-17 S1 決策與驗證結果

以下由本次明確 S1 授權執行，S0 當時 Pending / Proposed 紀錄保留為歷史。S1 技術採用與後續人工階段驗收分開記錄。

| ID | 決策 / 狀態 | 理由 | 替代方案 / 再評估條件 |
| --- | --- | --- | --- |
| D013 | Adopted S1，待人工驗收，MathWorks Mid-size passenger car 235/45R18 / MF52 | 官方乘用車模型可執行，重新擬合完全重現既有係數 | MF62、官方量測或 TIR 可於新增研究需求時另核定 |
| D014 | Adopted S1，無偏移四係數直接擬合原始曲線 | 符合既定公式與零點條件，保留官方 -204.54 N 偏置於對照誤差 | 偏移模型需變更規格；不擅自去中心化 |
| D015 | Adopted S1，Fz=4300 N 單輪固定域、零載重特例 | 只驗證此工況，不以假定線性載重縮放推展 | S2 不同輪載須重取曲線 / 新擬合或另外核定載重相依模型 |
| D016 | Adopted S1，mu_eff=D/Fz、等向力圓、超限拒絕 | 自洽保證純側力與力圓界線，不重複縮放 D | 實測縱向摩擦 / 橢圓 / 完整 MF 耦合須另驗證 |
| D017 | S1 numerical criteria adopted，待人工接受近似預算 | 新 run 前固定 4%Fz RMS / 6%Fz max / 1% stiffness，理由見事前協定，已知歷史數字的限制明列 | 不依正式輸出放寬；不通過則記失敗及研究阻礙 |
| D018 | Verified S1，公開 ISO alpha 反號、Fy 不變 | 專案 heading-minus-velocity 定義及正斜率數值核對 | 換座標或來源時重新轉換 |
| D019 | Verified at current MF52 condition，IP API input 262000；單位歧義保留 | compute 範例與 property 文字不同，兩種數值輸入 Fy 差為零 | 壓力敏感性或 MF62 前重新核對單位及有效域 |
| D020 | Verified S1，兩次全新工作階段獨立重跑 | 來源 / 設定相同，數值差為零 | 套件版本、模型、實作或配置變動後需重驗 |
| D021 | Authorized，本次本地 S1 commit，完成後停止 | 使用者明確要求 commit 與等待人工驗收 | S2 需新授權，stage tag 待人工驗收後另議 |

## 2026-11-19 技術文件整理

| ID | 決策 / 狀態 | 理由 | 替代方案 / 再評估條件 |
| --- | --- | --- | --- |
| D022 | Documented，新增 S1 技術報告，採 Markdown 並引用現有圖檔 | 使用者要求說明已完成項目及仍需進行的分析；整合研究目的、公式、程式、證據與後續用途 | Word / PDF 可依後續交付格式另行製作；目前維持單一研究計畫及原驗收標準 |
| D023 | Proposed analysis，按載重適配、耦合對照、甩尾工況誤差、NMPC 導數與敏感度排序 | 回應使用者後續分析問題，明列既有驗證邊界 | 各項尚未執行，依對應階段核定範圍，不改變現行模型、門檻或階段授權 |

## 2026-11-19 用語與 S1 待辦說明修訂

| ID | 決策 / 狀態 | 理由 | 替代方案 / 再評估條件 |
| --- | --- | --- | --- |
| D024 | Applied，研究文件使用規格、介面、使用條件與紀錄規範等具體用語 | 依使用者指定修訂，保留公式、假設、測試及結果 | 新增文件沿用此寫法，歷史原文快照維持可追溯性 |
| D025 | Documented，S1 驗收待確認事項與補強建議、後續階段工作分開說明 | 避免將尚未執行的建議分析寫成已核定的新驗收要求 | 仍依 research_plan 的既有驗收項目及人工確認推進 |

## 2026-11-29 Batch 2（Gate P4 NMPC & Gate P5 RL）技術決策

對應專案活文件 `02_methodology_and_tool_decisions.md`（`v1.2`）之 ADR-015 與 ADR-016；既有 S0/S1 紀錄原封保留。

| ID | 決策 / 狀態 | 理由 | 替代方案 / 再評估條件 |
| --- | --- | --- | --- |
| D026 | Verified P4（對應 ADR-015），Tier 2 NMPC 採離線 Symbolic 4-substep 變分 RK4 + 自適應 RTI/SQP，嚴格沿用 `config/tier1_weights.json` 權重 $(Q_5, R, P_5, N_p=25)$ | 消除線上符號計算開銷且與 LQR-5D / Linear MPC 維持完全同權重公平對照；實測 163,282 步 0 無解、RoA 達 146/169 (86.39%)、CPU Mean 1.911 ms | 預留 `solver_backend='mathworks_toolbox'`（`nlmpc`）待補裝 MPC Toolbox 後於 §4.7 交叉比對；Exp 6A $\mu=0.70$ 越界退出如實揭露，不改名義物理參數 |
| D027 | Verified P5（對應 ADR-016），Tier 3 RL 採 RTX 5090 PPO 三組消融（`RL-Base` / `RL-DR` / `RL-DR-Hist` × 3 種子）、非對稱 Critic、純 Level-5 `.mat` 匯出與 $K=6$ 歷史隱式摩擦辨識 | 嚴格隔離世界座標並以 `tanh` 增量平滑動作根除 Bang-Bang 飽和（轉向飽和 0.00%）；消融證明 DR 須搭配 $K=6$ 歷史方能隱式辨識 $\mu$（RoA 由 29.0% 躍升至 75.7% ± 1.3%， $\mu=0.85$ 達成 0.058 m 唯一恢復）；純 Base MATLAB 推論達 4.55e-13 / Simulink 6.66e-16 精度與 0.0072 ms 耗時 | 未來可於 §9 探索顯式線上摩擦估測器搭配 NMPC 或 7-DOF 四輪延伸；本階段不混合 WheeledLab MuSHR 物理數據 |
| D028 | Verified P4/P5，IEEE `Fig. 4–6` 獨立新增（保留 `fig1–fig3` 與 Tier 1 版）且 `Table II–III` 由凍結 JSON 自動生成 | 零手抄轉錄誤差，確保圖表、LaTeX 表格與活文件數值 100% 單一來源一致 | 若後續更新任何實驗 JSON，直接重跑 `plotting/generate_ieee_tables.m` 即可同步更新 `.tex` |

## 2026-12-01 中文完整報告架構改寫與口試總整理同步

| ID | 決策 / 狀態 | 理由 | 替代方案 / 再評估條件 |
| --- | --- | --- | --- |
| D029 | Applied，`obsidian_workspace/06_Chinese_Full_Report.md` 與 `01_Executive_Summary_and_QA.md` 改採「嚴格定義＋白話解釋＋實測數據」結構，獨立詳列 Exp 3 鞍點 Jacobian 檢查與 7 項前置可行依據 | 回應使用者審閱意見：讓報告同時保有 IEEE 論文級公式與數值精準度，又能直覺看懂「為何先驗證 7 項可行條件、動態系統鞍點為何不是二次式 Hessian、為何鞍點與非線性／限制疊加才考驗高階控制器」 | 英文雙欄 `paper/main.tex` 維持精簡學術篇幅不變；若後續重寫英文版本對應敘事須另行確認 |
| D030 | Confirmed，本次僅 stage 已審閱之 7 份文件檔建立本地 `docs` commit，保留既有未追蹤 `.obsidian/` 與先已刪除之 `paper/{OBSIDIAN_SETUP.md,build_pdf.sh}` | 遵循 `AGENTS.md` 保留既有工作區修改與只提交本次審閱檔案規範，避免混入非本次任務變動 | 待人工確認後再決定是否提交或還原該兩份舊 `paper/` 輔助檔 |

## 2026-12-02 GitHub 推送整備與最終論文暫不公開決策

| ID | 決策 / 狀態 | 理由 | 替代方案 / 再評估條件 |
| --- | --- | --- | --- |
| D031 | Confirmed，暫不上傳 `paper/` 與 `obsidian_workspace/paper/`（含 `.pdf` 與 `.tex`），本機原檔完整保留；另建乾淨 orphan 分支 `github-main` 作為 GitHub 推送基準，同時保留本機 `main` 完整歷史 | 使用者明確指示最終 PDF 報告暫緩上傳，且舊 `main` commit 紀錄曾含 `paper/main.pdf` 與私人 Tailscale IP；使用乾淨 `github-main` 分支推送可徹底避免敏感資訊或暫不公開論文進入 GitHub 歷史，同時不損及本機歷史追溯 | 未來英文論文定稿可公開時，解除 `.gitignore` 中 `/paper/` 規則並正常提交至發布分支；若需公開全歷史則另改寫或推送 `main` |
| D032 | Confirmed（ADR-019），依外部審查落實 5 項嚴謹性升級：輪胎 `max` 改稱 $C^0$ 分段平滑（名義箱嚴格 $C^\infty$ ）、RoA 面積改採測試域邊界加權二維梯形積分（滿域 `144.0`）、§4.7 明列 `nlmpc` Exp 4A `6.23 m` 反例、RL 訓練改以 161 點互斥離網格獨立驗證集選模並於 Docker RTX 5090 全面重訓（方案 C）、文獻明分既有甩尾先例與本研究自 `[7], [9]` 與 `[10], [11]` 之拓展 | 消除公式可微性誤述、邊界格重算導致 `146 > 144`、工具箱審計過度宣稱、RL 測試集選模偏差與文獻引用失準等 5 項可直接驗出之學術可信度缺口；保留原凍結物理模型不動，確保單一物理真值與重現性 | 問題四原另備零重跑揭露（方案 A）與補跑 200 點隨機 Held-out（方案 B），使用者明確拍板採最嚴謹之獨立驗證集重訓（方案 C）並全線同步 |
| D033 | Confirmed（ADR-020），依第二輪 25 項外部審查全面升級至 Protocol v1.4 / Schema v1.1：修復 `nmpc_controller.m` 內層後端覆寫（#1）、`train_rl_ppo.py` 逾時截斷張量覆寫（#2）、Exp 7 與測試純 JSON 乾淨 clone 重現（#5）及 Exp 9 `skip_lmpc_roa` 硬寫（#12）；升級為選項 A 嚴格終點持續 1.5 s 恢復判準、雙平台 500 Hz RK4 子步邊界、含首步 $u_0$ 平滑度、17 案同組 vs. 186 案全套計時、30 欄分軸 CSV 與求解收斂分離遙測；補跑無約束 Linear MPC 169 點消融（#17）與 2×2 完整 RL 消融（#18，新增 `RL-Hist`）；全面收緊宣稱邊界與補入 `[18] Mehrotra (1992)`；並依使用者指示將英文 `paper/main.tex` / `paper/main.pdf` 標注為下輪待辦 | 根除四項程式／重現缺陷，消除舊版暫態短暫入帶即判恢復、漏算首步控制變化、混算不同案例耗時、缺乏無約束 LMPC 與 `RL-Hist` 對照組等方法學漏洞，使公開倉庫在純 JSON 乾淨 clone 下 100% 可重現與可獨立稽核 | 恢復判準原另備選項 B（保留原判準另增欄位），使用者明確拍板採最嚴格之選項 A 並核准追加 #17 與 #18 實驗，且明確指示本輪暫不重編英文 PDF 僅標注進度 |
