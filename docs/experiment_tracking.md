# Experiment Tracking Specification

這是未實作的紀錄規範；S0 不建立追蹤 framework、不執行實驗。樣板位於 docs/templates，null / pending 必須在正式 run 中填寫或註明不適用理由。

## 身分與輸出

Experiment ID 用穩定題目如 exp01_tire；Run ID 建議 `YYYYMMDDTHHMMSSZ_<unique-suffix>`，UTC 時戳加唯一後綴避免覆蓋。每次建立新目錄，不覆蓋成功或失敗 runs：

```text
results/<experiment_id>/<run_id>/
  config.json
  metadata.json
  metrics.json
  results.mat
  figures/
  summary.md
```

沒有數值結果或圖時可缺 results.mat / figures，但需在 metadata / summary 說明；失敗 runs 仍保存其餘紀錄。JSON 為 UTF-8，缺值用 null，不用 NaN / Inf。

## 必填紀錄

| 檔案 | 內容 |
| --- | --- |
| config.json | 模型 / 參數設定快照及來源、單輪 / 軸定義、單位、有效工況、初值、輸入 / 限制、情境、種子（不隨機則 null 並說明）、積分器 / 步長 / 容差、控制週期 / 求解設定 |
| metadata.json | schema_version、Experiment ID、Run ID、Timestamp（ISO8601 含時區）、Git commit hash、dirty flag、dirty diff / untracked 快照定位、MATLAB 執行版本、使用工具、命令、開始 / 結束、終止原因、測試狀態、檔案位置、限制、執行硬體（時間比較用） |
| metrics.json | 指標名稱、定義、單位、值、計算窗、門檻及來源理由、pass / fail / not_run / not_applicable；失敗值不可冒充零 |
| results.mat | 實際數值、時間軸、狀態、輸入、solver status；可重建大型產物不預設提交 |
| figures/ | 可重現繪圖，軸、單位、工況、模型 / run 識別清楚 |
| summary.md | 目的、方法、實際結果、測試狀態、限制、失敗 / 終止原因、重現步驟與產物連結 |

Git unborn 時 commit_hash=null 並說明；dirty=true 需保留相關 diff / 未追蹤原始碼快照或等效 hash 與可取得位置，注意不可包含 secrets。僅存 dirty flag 不足以重現。版本需來自實際執行，不把安裝路徑或靜態檔案版本當執行驗證。

## 重現與數值方法

入口由自身路徑解析專案根目錄；顯式載入設定，無隱含 workspace 或其他專案 path。記錄初值、種子 / 隨機性不適用原因、數值方法、容差、終止原因。重跑產生另一個 run_id，比較指定指標與容差，不要求 MAT 二進位逐 byte 相同。測試未執行明記 not_run；失敗不能刪除以改善失敗率。

## Git 產物政策

保留原始碼、模型規格、測試、實驗設定與重要摘要。results 中 JSON / CSV / Markdown 文字證據可追蹤，仍需逐檔檢查體積與敏感內容；MAT、圖片 / 影片、大型陣列與 cache 預設忽略。重要結論另寫 docs 驗證摘要，引用實際 run 路徑與外部產物位置 / hash。不把所有 results 排除，也不強制把全部文字產物提交。既有根層 exp01 產物未遵循新 run 紀錄格式，保持原位列為 legacy，不能把本次樣板當作實驗。
