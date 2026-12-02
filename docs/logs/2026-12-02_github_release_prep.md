# 2026-12-02 GitHub 發布歸檔整理與乾淨分支整備紀錄

## 任務範圍與授權
- 專案根目錄：`/data/autonomous-drifting/`
- 使用者授權與選定方案：
  1. 暫不上傳最終英文論文／報告（`paper/` 與 `obsidian_workspace/paper/`，含 `.pdf` 與 `.tex`），本機原檔完整保留；其餘程式、測試、設定、數據、互動網頁 `web/` 與中文完整報告 `obsidian_workspace/06_Chinese_Full_Report.md` 皆納入整理。
  2. 另建乾淨單一 commit 分支 `github-main` 供推送至 GitHub（避免舊 commit 歷史殘留 `paper/main.pdf` 與私人 Tailscale IP），同時完整保留本機 `main` 歷史。
  3. 僅整備本地歸檔與提交，不建立遠端、不執行 `git push`、不啟動 MATLAB、不修改外部專案。

## 本次整理與異動清單
1. `.gitignore`：新增排除 `/paper/`、`/obsidian_workspace/paper/` 與 `/obsidian_workspace/.obsidian/`。
2. 隱私與無效絕對連結清理：
   - `obsidian_workspace/00_Dashboard.md`：移除私人 Tailscale IP 與本機帳號，更新網頁開啟方式與 `paper/` 暫留本機備註。
   - `obsidian_workspace/{01,02,03,04,06}_*.md`：將所有 `file:///data/autonomous-drifting/...` 與 `file:///data/wheeledlab/...` 改為 GitHub／Obsidian 相對連結或文字路徑，移除指向被排除 `paper/main.pdf` 之失效連結。
3. 根目錄與子目錄說明更新（精簡歸檔，不新增多餘重複文件）：
   - 改寫根目錄 `README.md`（由過時 S1 說明全面更新為完整歸檔導覽、成果速覽與快速啟動指令）。
   - 更新 `config/README.md`、`models/README.md`、`tests/README.md`、`results/README.md` 與 `results/exp01_tire/README.md`（同步現況並移除早期禁用詞彙）。
4. 專案管理紀錄：`docs/progress.md`、`docs/handoff.md`、`docs/decisions.md`（新增 `D031`）與本紀錄檔。

## 驗證與檢查結果
- **MATLAB / 數值測試**：本次未改動任何 `.m`/`.py`/`.json`/`.slx` 程式與數值，依規則未啟動 MATLAB。
- **本機檔案保留確認**：`paper/main.pdf`、`paper/main.tex` 與 `obsidian_workspace/paper/main.pdf` 均安全保留於本機硬碟。
- **發布分支 `github-main` 稽核**：
  - `git ls-files` 不含任何 `paper/`、`obsidian_workspace/paper/`、`main.pdf`、`.obsidian/`、`slprj/` 或 `*.slxc`。
  - 全庫搜尋私人 IP、本機遠端帳號、`file:///` 與禁用詞彙（不含 `docs/history/`）全數 0 命中。
  - `git diff --check` 0 警告。
