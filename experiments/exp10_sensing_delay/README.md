# Exp 10 量測雜訊與固定致動延遲

在 Protocol v1.4 的同一套車輛模型、50 Hz 控制與 500 Hz 子步終止判定下，比較 LQR-5D、Linear MPC、NMPC 和 RL-DR-Hist。控制器讀取加入雜訊的五維狀態，車輛積分與評分使用真值。轉向與後軸力指令排隊 0、1 或 2 個控制週期後，再經共用致動器限幅。每次開局以平衡指令填滿佇列。補償開啟時，各控制器另搭配同一名義模型，依序使用佇列中的限幅指令預測未來狀態。基準見 [評測協議](../../config/test_protocol.json)。

## 雜訊的依據與適用範圍

1× 是參照規格建立的模擬情境。來源為 RT3000 v4 規格書第 2 頁的 GNSS 性能表及 IMU10 陀螺儀表。GNSS 性能以差分修正及 DMI 輸入為條件，航向規格使用 2 m 天線間距，側滑角規格的車速為 50 km/h。[OxTS 原廠規格書](https://www.oxts.com/wp-content/uploads/2025/07/RT3000-v4-Datasheet_WEB.pdf#page=2)

| 控制器輸入 | 1× 標準差 | 模擬換算假設 |
|---|---|---|
| 車體縱、橫向速度 | 各 0.00694 m/s | 速度 RMS 0.025 km/h 除以 3.6，兩個分量各自使用此尺度。 |
| 偏航率 | 0.000247 rad/s | 陀螺角度隨機漫步 0.12°/√hr，按 20 ms 白雜訊等效取樣換算。 |
| 徑向誤差 | 0.010 m | 直接取 RTK 水平位置 CEP 作徑向標準差。等向高斯下 CEP 約為單軸標準差的 1.18 倍，此處為近似。 |
| 航跡角誤差 | 0.00112 rad | 將航向 0.04° 與側滑角 0.05° 視為獨立誤差，按平方和開根號合成。 |

每控制步抽樣一次，各通道與各時刻獨立；相同種子在不同控制器間共用。10×、40× 是所有通道同步放大的敏感度情境，沒有對應的整機精度認證。此設計未涵蓋濾波相關性、偏置、定位中斷、感測時間戳延遲或致動延遲抖動。計時包含包裝器與啟用的預測器。[設定與推導](../../config/exp10_sensing_delay.json)

## 重現步驟

從專案根目錄執行。基準比對失敗時會保存結果並拋出錯誤，下面的快速版不會接續執行。

```matlab
addpath('experiments/exp10_sensing_delay');
assertSuccess(runtests('tests/test_sensing_delay_wrapper.m'));
run_exp10_sensing_delay(struct('preset','baseline'));
run_exp10_sensing_delay(struct('preset','quick'));
```

- 基準共 16 次。每個控制器重跑外偏 +3 m、B1、B2 與摩擦倍率 0.85，在原 CSV 輸出精度下逐點比對除耗時外的全部欄位，並逐項比對歷史 JSON 的恢復、存活與路徑指標。原案例未恢復時，正確重現該結果即可通過。
- 快速版共 96 次。案例為外偏 +3 m 與 B1，倍率為 0、10，延遲為 0、20 ms。有延遲時各跑有無補償；零雜訊每格跑一次，有雜訊使用種子 1001–1003。
- 完整版需明確選取 full，共 2,480 次。額外包含 B2、低摩擦、1×、40×、40 ms 及有雜訊時的十個種子。

## 輸出與分母

每次執行在 `results/exp10_sensing_delay/` 建立獨立的 UTC 時間、preset 與 UUID 子目錄。metadata.json 記錄 MATLAB 版本、Git HEAD、設計、平衡點與數值設定。exp10_runs.csv 保存每次試驗的種子、終止原因、恢復與穩態樣本數。基準另存 baseline_evidence 供逐點複核；快速版可用 save_timeseries 保存各條件第一個種子的時序。

exp10_summary.csv 與 JSON 按控制器、案例、雜訊、延遲、補償分組。存活與恢復以該組全部試次為分母；恢復時間只彙總已恢復試次。穩態 RMSE 僅納入完整觀測 5–20 s 視窗的試次，另列完整、部分、零樣本數。若完整數為零，穩態彙總為缺值；部分視窗的原始指標保留於逐次明細。

## NMPC 近奇異警告診斷

將快速版的 run 目錄傳給 `audit_exp10_nmpc_warnings(quick_dir)` 可單獨重播 24 次 NMPC 試驗。此診斷另需 Optimization Toolbox 的 quadprog。每次先核對原 CSV 的存活、終止、恢復時間、徑向 RMSE 與兩個輸入速率 RMS，再記錄含 RCOND 的警告、時刻、求解器狀態、計算指令及出列時的實際輸入。針對有警告的時步，另以同一控制器輸入與先前 SQP 狀態重算，僅替換這些時步的內層 QP 後端，再重播整條軌跡。各次輸出獨立存放；診斷攔截訊息的耗時不列入效能比較。

## 完整版與稽核輸出

從專案根目錄執行。預設從 PATH 尋找 `matlab`，也可將 `MATLAB_BIN` 設為 MATLAB 執行檔的完整路徑。

專案根目錄的 `python3 experiments/exp10_sensing_delay/run_full_matrix.py` 依同一份 JSON 配置啟動獨立 MATLAB 批次，各組使用相同的既有控制器與 Protocol v1.4，所有區塊完成才合併 2,480 筆主試驗及 320 組彙總。父目錄記錄來源雜湊、完整配置及並行數；各區塊留有 MATLAB 版本、平衡點、輸出日誌及每個種子的 metrics JSON。逐次 CSV 的 block 欄可直接定位這些證據。

完整模式需要 Optimization Toolbox 以重算 NMPC 近奇異警告。逐警告步保存原指令、替代指令差、求解狀態、最小 RCOND 與名義出列時刻；提前終止可能發生在出列之前。每個有警告的試次另存替換原警告步後的存活、恢復、時間與共同取樣時刻的軌跡差。交叉求解鑑別數值敏感性，主試驗一律依原後端計分。各步計時包含量測／延遲包裝及可能的診斷成本。

`verify_full_matrix.py FULL_DIR QUICK_DIR BASELINE_DIR` 重新核對矩陣與歷史重疊結果，產生 validation.json 與跨試次警告索引；`report_full_matrix.py FULL_DIR` 由該次 CSV／JSON 重建 REPORT.md。三個路徑均應指定到相應的單次執行目錄。
