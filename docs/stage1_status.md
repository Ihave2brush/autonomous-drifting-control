> S0 整合註記（2026-11-17）：以下為既有歷史內容，未在本次重新驗證；其中授權、無檔案或無結果等狀態陳述可能已過時。現行計畫見 [research_plan.md](research_plan.md)，模型規格見 [model_specification.md](model_specification.md)，實際盤點見 [progress.md](progress.md)。本次不啟動 S1。

# Stage 1 查核與停止紀錄

日期：2026-11-17。**Experiment 1 未完成；未開始正式輪胎模型實作。**

使用者本次指令已授權 Stage 1，取代初始化時禁止啟動 / 實作的階段停止點；不擴及車輛模型或控制器。停止原因是未取得可信的側向係數 / 曲線，且 MATLAB CLI 未成功執行標記。這不是模型數值測試失敗，也不是已確認的授權問題。

## 已執行查核

- 閱讀 README、AGENTS、proposal 與 implementation_plan。
- 安裝目錄掃描：TIR 為 0；未找到相關 TYDEX 資料；未發現 vdynblks 目錄。
- `VersionInfo.xml` 靜態資訊：R2026a Update 5，26.1.0.3346908；不是 MATLAB 執行輸出的版本驗證。
- 已查閱指定三個官方資源及相關資料 / 內建模型說明，見 [來源文件](vehicle_parameter_sources.md)。線上主要為 R2026b，未宣稱與本機版本一致。
- MATLAB 共進行三次有時間上限的 CLI 探測（60、30、20 秒上限），皆快速返回且無成功標記；未反覆等待、安裝或修復環境。
- 最後一次以 subprocess 直接擷取結果：exit code 1，耗時 0.635 秒，stdout / stderr 均空，未超時。原始紀錄：`results/exp01_tire/cli_probe.json`（忽略的執行產物）。第二次 shell 最終代碼不代表 MATLAB 成功，不能以 wrapper 的 0 作為通過依據。

## 結果與測試狀態

| 項目 | 狀態 |
| --- | --- |
| 可信側向係數 / 曲線 | 未取得 |
| 官方候選 | Mid-size passenger car 235/45R18；尚未核定 |
| 模型函數與實驗入口 | 未建立 |
| Experiment 1A、1B、1C | 未執行，無 PNG / MAT |
| 八項數值測試 | 0 項執行；沒有通過或失敗數值結論 |
| 官方模型擬合與誤差 | 未執行 |

未使用 Python 或示意參數替代 MATLAB 實驗；未將未執行測試記為通過。新增文件為本紀錄、參數來源與模型規格，既有專案索引亦更新。

## 可重複的環境探測指令

```bash
cd /data/autonomous-drifting
timeout --signal=TERM --kill-after=5s 20s /usr/local/MATLAB/R2026a/bin/matlab -batch "disp(version); disp('STAGE1_CLI_OK')"
```

這僅是 CLI 探測，不是 Experiment 1 指令。因入口未建立，目前沒有可如實提供的實驗重跑命令。恢復工作需先取得來源文件列出的側向資料及可用 MATLAB 執行環境；本次停止，不自行開始 Dynamic Bicycle Model 或控制器。
