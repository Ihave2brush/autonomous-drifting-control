# S1 既有內容審查

2026-11-17，S1 明確授權後執行。S0 已由 `b1de0a7fb11f3781ed82f1944dd56cf8ab5d4879` 提交，開始時 main 分支乾淨。使用者要求執行 S1 作為本階段授權，S0 文件停止點已滿足其前置授權條件。

## 接手檔案

以 `docs/history/s0_intake/manifest.json` SHA-256 核對，config/tire_parameters.m、兩個模型函數、fit_official_lateral.m、test_tire_model.m、cli_probe.json、initial_fit.json、initial_fit.mat、official_probe.mat 均與 intake 一致。results/exp01_tire/README.md 在 S0 已更新，因此不與 intake 原 README 相同。完整 S0 Git revision 可重建原始碼，既有根層產物保持原位。

| 內容 | 判定與 S1 動作 |
| --- | --- |
| pacejka_lateral / combined_slip | 公式及符號定義符合目前規格，沿用固定載重與超限拒絕，重新執行測試驗證 |
| tire_parameters | 保留既有四係數作候選，須由本機官方模型重新擬合及核對，新增小角 linear 域與明確來源版本 |
| fit_official_lateral | 保留多起點 fminsearch，拆出可獨立加密的官方取樣函數，保存原始含偏移曲線 |
| test_tire_model | 負載重錯誤由被呼叫的 pacejka_lateral 驗證，舊測試卻要求 combined_slip 的錯誤 ID；修正為確認確實拒絕，增加 linear 與連續性測試，力圓容差依事前協定記為 N² |
| initial_fit.json / MAT | 歷史數值有完整公式與腳本線索，但未含本次要求的版本 / run 紀錄格式。僅作歷史對照，新 runs 重新取得官方曲線，不改名冒充新實驗 |
| official_probe.mat | 僅為歷史探索產物，含模型物件及超過本次域的探索掃描，不能作正式有效域證據；正式工作用公開 solver 重新查詢 |
| cli_probe.json / 舊 stage1_status | 記錄早期沙箱內失敗。此次使用已證實可用的沙箱外 CLI，不能把歷史 failure 當現況 |

## 本次新增驗證要求

事前容差與近似預算見 s1_validation_protocol.md，未直接套用舊 5% / 10%。來源模型須實際讀取公開有效範圍，核對 ISO 角度符號。IP 的 Pa / kPa 文件歧義須保留並以 MF52 輸出差核對。取得的曲線屬官方數值模型輸出，無量測精度依據；等向摩擦圓及單輪固定工況由 S1 決策記錄，S2 車體 / 軸力仍待人工確認。
