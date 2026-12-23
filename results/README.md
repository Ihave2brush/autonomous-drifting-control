# 執行資料

[四組策略權重](exp07_rl/policies/) 供 MATLAB 控制器和測試直接載入。各實驗的輸出由執行時產生，逐筆軌跡、訓練日誌與評測報表留在執行端。

執行 Python 車體模型比對前，先執行 MATLAB 的 `run_exp02` 產生參考軌跡。其他實驗請參考[各實驗入口](../experiments/)。Exp 10 的檢查及製表工具需要先產生對應的[執行目錄](../experiments/exp10_sensing_delay/README.md)。

公開 JSON 保留推論權重、設定版本、種子及測試用參考向量。訓練耗時、硬體與評分明細僅留在執行端。缺少的訓練成本以缺值表示。
