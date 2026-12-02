# S1 Tire Model Development and Validation

完成日期 2026-11-18，Asia/Taipei。工作於 2026-11-17 開始，run IDs / metadata 依規範用 UTC。使用者明確授權 S1 與適當本地 commit。開始時 main 乾淨，S0 commit b1de0a7；未啟動 S2。

## 工作與決策

依序讀取 AGENTS、README、research_plan、progress、handoff、decisions、model_specification，核對 intake 雜湊。接手輪胎程式與根層歷史 MAT / JSON 保留。新擬合前寫入 s1_validation_protocol，明列門檻依研究近似力預算制定，已知歷史數字而非盲測，未直接沿用舊 5% / 10%。

實際重取 MathWorks 乘用車 MF52 側向原始曲線，保留零角偏移。擬合重現四係數，補 linear 小角域、官方取樣 / 加密、14 tests、14 metrics、三類 PNG、數值 MAT、來源 manifest、設定、metadata、摘要與獨立重跑比較。

多次開發 run 的必要原因為 headless MATLAB 圖例 bounding box 不完整，最終明確配置圖 A / B 的 legend 位置，圖 C 於標題標示虛線圓及有效樣本。每次皆保存原 run，沒有刪除失敗輸出或放寬門檻。一次繪圖修正命令由 /tmp 執行時相對路徑未找到，該修改沒有生效；當次 run 的 metadata / snapshot 仍如實保留，之後以絕對路徑修正。模型數值不受該操作影響。

未啟用 Hooks、信任或執行未信任 Hooks，未掃描或建立 Graphify 圖譜，未操作其他研究專案、安裝、系統或授權設定。

## Run 清冊

所有列出的 run 均有實際 results.mat / metadata / tests / metrics，舊 probe / initial_fit 維持 legacy。下列 development 標示代表不作最終圖表版本，並非失敗數值結果。

| Run ID | 數值狀態 | Tests | 用途 |
| --- | --- | --- | --- |
| `20261117T155244876Z_tp193a4929_51ae_49a7_96f1_85baf84a90fa` | passed | 14/14 | development / plot review |
| `20261117T155521456Z_3225b4d5` | passed | 14/14 | development / plot review |
| `20261117T155554517Z_ddd66c1b` | passed | 14/14 | development / plot review |
| `20261117T160101946Z_4645fb21` | passed | 14/14 | development / plot review |
| `20261117T160144330Z_a9d11f56` | passed | 14/14 | development / plot review |
| `20261117T160333590Z_ba34d8d1` | passed | 14/14 | development / plot review |
| `20261117T160410360Z_ef2b0d3c` | passed | 14/14 | development / plot review |
| `20261117T160450904Z_ad6d0a8a` | passed | 14/14 | development / plot review |
| `20261117T160530638Z_1d6ba464` | passed | 14/14 | final |
| `20261117T160612199Z_58c6a8a6` | passed | 14/14 | final |

最終基準 `20261117T160530638Z_1d6ba464` 由 /tmp 的新 MATLAB 工作階段開始；最終獨立重跑 `20261117T160612199Z_58c6a8a6` 由專案目錄開始。相同設定、套件版本、來源 snapshot，14 metrics / 7 arrays / 官方及加密曲線差全部零，reproducibility.json 為 pass。最終三類 PNG 已視覺檢查。

## 實際結果及限制

每次 14 tests passed，0 failed / incomplete。最終 14 metrics 全 pass。官方 RMSE 130.288461 N，保留點 RMSE 130.291864 N，最大誤差204.915049 N，近零斜率差 -0.244401%，峰值4679.987459 N、5.00201633 deg。36421 組力樣本的摩擦圓最大超出0 N²。數值判準與來源局限見 s1_validation_summary.md。

IP 文件 Pa / kPa 描述歧義保留，本次 MF52 在262/262000 API 輸入 Fy 差零。只驗證4300 N單輪固定工況；等向摩擦圓及mu=D/Fz是明確假設。原始偏置未被簡化模型重現，不宣稱量測精度或真車安全性。無硬體圖形加速警告未阻止最終PNG輸出。

## 收尾檢查與 Git

本地 Markdown 連結、JSON / CSV、必要 Harness 欄位、參數來源與單位、run 原始碼 / 二進位 / 圖表 SHA-256、Git diff whitespace 及忽略規則均檢查。最終 source snapshot 保存實際執行版本。Git 格式檢查後僅去除 plot_exp01.m 檔尾多餘空行，沒有數值或繪圖行為變動，不為此重跑數值測試；其餘執行程式與 snapshot 一致。metadata 的 parent commit 仍為S0，dirty與snapshot如實保留。

MAT / PNG / source_snapshot / raw source_diff 本機保留且預設忽略，參數、程式、測試、重要文字 metadata / metrics / summary / manifests 納入本地提交。source_diff 含 Git context 空白，不作一般文字文件格式化；以來源snapshot與hash保存精確內容。credentials / keys / license資訊不提交。未改全域Git identity，未建立遠端、push或tag。

本次 commit 預定 `exp: complete S1 tire model validation and research records`，實際 hash以git log與交付回報為準。S1人工驗收與S2授權保持待確認，下一步僅人工審閱。
