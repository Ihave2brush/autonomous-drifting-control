# 既有 S1 產物 — 待查核

接手盤點發現 cli_probe.json、initial_fit.json、initial_fit.mat、official_probe.mat，與舊 README 的「無 MAT / 擬合結果」不一致。全部保持原位與原內容，本次不讀取 MAT 內部、不啟動 MATLAB、不驗證係數 / 擬合值。initial_fit.json 有數字，不代表已核定研究結果。

這些 legacy 檔案沒有完整新式 run provenance，不能判定來源與可重現性。S1 授權後先追查產生方法與參考資料。歷史 CLI 失敗只屬既有紀錄，本次未重跑。重要差異與清冊見 ../../docs/progress.md、../../docs/history/s0_intake/manifest.json。


## 已執行的 S1 runs

2026-11-17 新增的時間戳 run 目錄符合現行規格，正式基準為 `20261117T160530638Z_1d6ba464`，獨立重跑為 `20261117T160612199Z_58c6a8a6`。14 tests / 14 metrics 通過，重現性差為零。根層 initial_fit / probe 仍為保留的歷史產物。現行摘要見 [S1 驗收摘要](../../docs/s1_validation_summary.md)。
