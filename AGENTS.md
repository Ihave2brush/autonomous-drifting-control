# 專案工作規則

## 範圍與停止點

- 根目錄 `/data/autonomous-drifting/`，獨立於 F1TENTH、FSAE、WheeledLab、IsaacLab。
- 不修改其他研究專案、系統環境、MATLAB 安裝、全域路徑或 Git 全域設定。
- 不安裝軟體、不建立遠端、不 push；不建立 Docker 或 CI/CD。
- S0 僅文件、目錄與規格；完成後停止等待人工確認，不啟動 S1 或實作模型 / 控制器。
- MATLAB 指定路徑 `/usr/local/MATLAB/R2026a/bin/matlab`；S0 不啟動、不檢查 Toolbox。
- 現行計畫為 `docs/research_plan.md`；歷史文件與既有程式不是後續工作的授權。

## 每次開始工作前

1. 閱讀本文件。
2. 閱讀 `docs/research_plan.md`。
3. 閱讀 `docs/progress.md` 與 `docs/handoff.md`。
4. 檢查 `git status --short --branch`、當前分支及必要 diff；保留既有修改。
5. 確認任務階段、人工授權與驗收條件；不得自動開始下一階段。

## 執行規範

- 僅修改本次任務內容，不擅自改研究方向，不覆蓋或刪除既有研究內容。
- 區分實際完成、待驗證、假設、未完成與歷史陳述；不捏造參數、文獻、量測或結果。
- 每個物理參數須有符號、值、單位、來源版本與頁碼 / 表格 / 資料定位、適用工況及假設；未知值維持 Pending。推導值記錄公式與上游來源。
- 優先可測試 MATLAB `.m` 函數與明確實驗入口，再整合 Simulink。統一 SI、內部角度 rad；圖轉 deg 必須標註。
- 實作前定義輪胎符號、輪胎 / 車體座標轉換、單輪 / 單軸參數及驅動抽象。核心輸入 `delta`、`Fx_r`，第一版無輪速 / 縱向滑移率動態。
- 同一套輪胎與非線性 Plant 評估所有控制器，不為個別控制器更改摩擦或其他物理參數。
- 每個實驗獨立載入設定、建立 run 目錄，記錄版本、數值方法、初值、種子、終止原因，不依賴隱含 workspace 或其他專案路徑。
- 模型與控制器須有可重複測試；驗證物理合理性、極限、數值收斂及重現性。容差須有依據，不能隨意放寬限制 / 門檻以通過測試，不能宣稱真車精度。
- 生成產物放 `results/`；重要 metadata、metrics、summary 可納入 Git，驗證摘要另存 docs；大型可重建二進位預設排除。
- Toolbox 需求先記錄，於獲准的實作階段確認必要能力；不自行安裝。

## 每次完成後

1. 執行適用測試；文件任務做結構、連結、格式與 Git 檢查，不為此啟動 MATLAB。
2. 更新 `docs/progress.md`。
3. 更新 `docs/handoff.md`。
4. 在 `docs/decisions.md` 記錄重要決策、理由、替代方案與狀態。
5. 建立 `docs/logs/YYYY-MM-DD_<task>.md`。
6. 檢查 Git diff、未追蹤 / 忽略檔案及敏感內容；只 stage 已審閱檔案。
7. 建立清楚 commit（docs / feat / fix / test / exp / chore），但須有任務授權；本次使用者已明確授權 S0 初始化 commit。失敗時回報原因，不改全域 Git identity。
8. 回報實際結果、測試未執行 / 失敗、限制與下一步；通過階段驗收後仍須人工確認才進下一階段。

可在階段人工驗收後建立 `stage-XX-complete` tag；本次不建立 tag。不得提交 credentials、API keys 或授權資訊。
