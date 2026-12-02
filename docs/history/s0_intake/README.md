# Autonomous Drifting

獨立的 MATLAB / Simulink 車輛極限動態與主動安全研究專案。目標是後輪驅動乘用車於固定半徑 Skidpad 的穩態甩尾分析與控制。

## 目前狀態

2026-11-17 Stage 1 查核：已授權輪胎階段；因尚未取得可信的官方側向資料，停止正式模型實作。MATLAB CLI 限時探測未成功。詳見 [階段紀錄](docs/stage1_status.md)、[參數來源](docs/vehicle_parameter_sources.md) 及 [模型規格](docs/tire_model_specification.md)。Experiment 1 尚未執行，無圖表或數值結果。

- 僅完成專案初始化與研究規劃；沒有車輛模型、輪胎模型、控制器或實驗結果。
- MATLAB 安裝路徑：`/usr/local/MATLAB/R2026a/bin/matlab`（檔案存在；CLI 探測未成功，未完整驗證授權或 Toolbox）。
- 不依賴 F1TENTH、FSAE、WheeledLab 或 IsaacLab；不安裝額外軟體、不設定 GitHub 遠端。
- 優先使用 `.m` 函數與腳本，數值驗證後再整合 Simulink。

## 研究路線

輪胎特性 → 3-DOF 非線性動態單軌模型 → 甩尾平衡點與穩定性 → LQR → Linear MPC → Nonlinear MPC → 公平比較。Reinforcement Learning、Drift-to-Grip、Drift Parking 屬後續延伸，另行確認範圍。

## 目錄

```text
docs/                       研究提案與開發計畫
config/                     參數來源登錄與未來設定
models/                     未來共用非線性 Plant、輪胎及控制器函數
experiments/exp01_tire/      第一階段輪胎分析規格（尚未實作）
tests/                      未來單元與整合驗證
results/                    未來可重現的執行產物（目前無結果）
```

先閱讀 [研究提案](docs/proposal.md)、[實作計畫](docs/implementation_plan.md) 與 [第一個實驗規格](experiments/exp01_tire/README.md)。參數與工作規則見 [config/README.md](config/README.md) 及 [AGENTS.md](AGENTS.md)。

## 重現原則

未來每個實驗提供獨立入口，由入口檔位置解析專案路徑，明確載入設定，不依賴上一次執行的 workspace、目前工作目錄或其他實驗產物。每次執行保存設定快照、參數來源、Git revision / dirty 狀態、MATLAB 版本、隨機種子（若適用）、求解器設定及指標。入口尚未建立，目前沒有可執行實驗指令。

所有控制器皆在同一版本的非線性 Plant 上評估；控制器內部預測模型的近似須另行記錄。未確認參數保持空白，不以看似合理的數值替代資料。

**目前停止點：取得可信側向參數 / 曲線與可用 MATLAB 執行環境後，再繼續 Stage 1；不進入車輛模型或控制器。**
