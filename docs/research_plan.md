# Research Plan — 唯一現行研究計畫

## 研究進度（2026-12-14 核對）

**已完成的實驗。** S0 已完成文件架構與初始化提交。Exp 1–3 已完成輪胎模型驗證、3-DOF 車體模型測試與定圓甩尾平衡分析。Exp 4–6 已完成 LQR、Linear MPC 與 NMPC 評測，Exp 7–9 已完成 RL 策略比較、跨工況泛化測試與 Toolbox 求解器對照。另有相同控制命令下的 Simulink 軌跡重播對照。2026-12-02 的紀錄載明已依 Protocol v1.4 重跑 Exp 4–9，英文論文仍待同步重編。見 [S1 驗證摘要](s1_validation_summary.md)、[實驗結果](../results/)、[進度](progress.md) 與 [交接](handoff.md)。

**Exp 10 延伸實驗。** 量測雜訊與固定致動延遲已完成包裝器測試 `5/5`、16 組基準對照、96 次快速版（含 24 案 NMPC 警告審計），並完成 **2,480 次／320 組完整敏感度矩陣**與 `quadprog` 交叉核對。見 [完整版紀錄](logs/2026-12-14_exp10_full_matrix.md) · [REPORT.md](../results/exp10_sensing_delay/20261214T060001Z_full_matrix_a9d73443/REPORT.md)。

**人工驗收。** S1 已獲執行授權，最近明列的 S1 人工驗收狀態為待確認。後續紀錄包含個別技術決策及實驗授權，例如 D033 核准終點恢復判準及追加消融實驗。逐階段驗收以明確的人工紀錄為準；現有紀錄不足以將 S1–S9 一併標為通過。下方 S0–S9 列出原計畫的關卡與驗收條件，Exp 編號對應實際執行目錄。見 [決策紀錄](decisions.md)、[實驗目錄](../experiments/)。

S0 接手時的歷史文件見 [原計畫](history/s0_intake/docs/implementation_plan.md) 及 [原提案](history/s0_intake/docs/proposal.md)。

## Research Background

穩態甩尾涉及大側滑與輪胎縱橫向力耦合，需先建立來源明確的模型，再研究平衡、局部穩定與路徑控制。此為數值研究，未含真車量測或安全保證；不預設哪個控制器較佳。

## Research Objectives

建立可追溯輪胎與 3-DOF Plant；分析固定半徑可行甩尾平衡；比較 LQR、Linear MPC、Nonlinear MPC 在相同條件的恢復、追蹤、限制與計算成本；最後以 Simulink 重現 MATLAB 基準。

## Research Questions

1. 指定半徑、工況與物理限制下，哪些非零側滑平衡可行？是否存在多分支？
2. 平衡點的局部穩定性、控制能力與模型近似有效區域如何？
3. 三個控制器在共用 Plant、限制、擾動與調參預算下有何差異？
4. 摩擦、參數與離散化不確定性如何改變結論？簡化模型的證據支持到哪裡？

## Scope and Assumptions

核心為後驅乘用車、平面 3-DOF nonlinear dynamic bicycle、simplified lateral Pacejka、簡化 combined slip、固定半徑 Skidpad。輸入固定為 `delta [rad]` 與後軸總力 `Fx_r [N]`；第一版不要求輪速或 kappa 模型。S1 記錄單輪固定載重的驗證工況。後續實驗採 Option B 前後軸對應靜載的輪胎參數，車體及模擬致動限制見 [車輛設定](../config/vehicle_params.json)，名義半徑 25 m、速度 15.0 m/s 的設計點見 [平衡點設定](../config/equilibrium_spec.json)。模型假設與適用限制見 [模型規格](model_specification.md)。

RL、Drift-to-Grip、Drift Parking、F1TENTH / FSAE 整合只列 S9，不納入核心驗收。

## Mathematical Modeling Plan

先確認單輪資料與公式版本、座標及有效工況；再建立可測試輪胎函數、單軸合成、輪胎至車體力旋轉、力與力矩平衡、全域運動學。平衡求解使用車體導數為零與質心圓周幾何約束，全域位置不視為靜止。模型實作及數值驗證進度見上方 Exp 1–3。

## Controller Development Plan

S3 平衡與 Jacobian 通過後，先建立 LQR 局部基準，再加 Linear MPC 輸入 / 變化率限制，最後 NMPC 非線性預測與失解處置。路徑追蹤需明確誤差動態或外迴路，不能僅以速度 / 側滑穩定宣稱半徑追蹤。調參集與評估集分開，記錄權重尺度、搜尋預算及預測模型差異。

## Experiment Design

實驗入口依 [Exp 1–10 目錄](../experiments/) 編排。由名義工況進到初始擾動、輸入飽和、摩擦 / 參數偏差及可選雜訊。每次固定共用 Plant、初值、種子、物理限制、評估時段、積分器與控制週期；若週期不同須分組披露。遵循 [實驗紀錄規範](experiment_tracking.md)。

## Evaluation Metrics

目前模擬門檻見 [評測協議](../config/test_protocol.json)，輸出欄位見 [評估格式](../config/eval_schema.json)。

| 類別 | 定義與單位 | 門檻狀態 |
| --- | --- | --- |
| 路徑 | 質心有號徑向誤差 `sqrt((X-Xc)^2+(Y-Yc)^2)-R` 的 RMSE / 最大絕對值 [m] | 名義半徑 25 m，恢復帶徑向誤差上限 0.50 m |
| 動態追蹤 | 速度 [m/s]、beta [rad]、r [rad/s] 誤差 RMSE / 峰值 | 目標見平衡點設定；車速誤差另報，不列入恢復帶 |
| 恢復 | 進入並持續留在預定誤差帶的時間 [s]；觀測窗外記未恢復 | 全程通過子步終止檢查，至終點連續至少 1.5 s 留在四維恢復帶 |
| 輸入 | delta [rad]、Fx_r [N] 及變化率 [rad/s, N/s] 峰值 / RMS | 模擬致動限制見車輛設定，實車硬體限制待驗證 |
| 可行性 | 超限幅度、持續時間、失解 / 終止數；失敗率=失敗 runs / 全部 runs | 失敗規則試驗前固定 |
| 成本 | 每控制步 wall time 的 median、p95、max [s]，超週期比例 | 記硬體 / 執行模式；不宣稱即時保證 |
| 模型與數值 | 平衡殘差（依量綱縮放）、擬合誤差 [N]、Jacobian 差異、步長收斂 | 各階段先定並說明容差 |

## Validation Strategy

區分公式 / 單位查核、軟體數值驗證、官方模型對照與實車驗證；S0 為文件查核，S1 已完成輪胎軟體數值驗證與官方模型對照。先測極限與不變量，再做網格 / 步長加密、獨立初始化重跑及版本追溯。任何數值門檻須在看正式驗收輸出前依來源、浮點誤差、離散化或研究需求寫入設定；Pending 門檻未解決即不能通過關卡。失敗案例與不適用域必須保存。

## Risks and Limitations

官方資料 / 支援套件未必可取得；線上版本與本機不同；隱藏係數不能作已知值。無偏移四係數 MF 可能無法重現原始零點偏移。等向摩擦圓不等於完整 combined-slip MF，且固定軸載忽略載重轉移。後軸力為理想化致動器，無輪速 / 扭矩可達性保證。大側滑、低速與倒車需界定有效域。MPC 可行性、數值求解時間與局部控制域都不能外推為真車安全性。既有檔案與舊文件衝突須在 S1 接手審查。

## Research Milestones

所有階段使用下列八項要求；「驗收通過」與「人工允許下一階段」為兩個條件。

### S0 — Project Initialization and Research Harness

1. **目標：** 統一計畫、管理規範與交接，保留既有工作。
2. **前置：** 檢查所有現有文件與 Git；不啟動 MATLAB。
3. **內容：** 文件整合、來源狀態、實驗樣板、忽略規則與差異清冊。
4. **檔案：** README、AGENTS、research_plan、progress、decisions、handoff、model_specification、references、experiment_tracking、templates、logs、history、.gitignore。
5. **測試：** 本地 Markdown 連結、JSON / CSV 格式、樣板欄位、Git whitespace、保留檔案雜湊與忽略規則。
6. **驗收：** 必要文件全在；S0–S9 各含八項；現行計畫唯一；無新增 / 修改模型程式；結果分類真實；Git 狀態 / commit 如實回報。
7. **限制：** 不驗證既有輪胎程式、係數、MAT 內容或 MATLAB 環境。
8. **下一關：** 人工審閱 S0 與 S1 規格並明確授權 S1；本次到此停止。

### S1 — Tire Model Development and Validation

1. **目標：** 選擇官方乘用車輪胎資料，建立可追溯 simplified Pacejka 與力輸入 combined-slip，對照 linear tire。
2. **前置：** 人工授權；先審查接手檔案與結果來源。從 references 的兩個指定 MathWorks 入口確認版本、資料 / API 可取得性，只確認必要能力，不安裝或全面盤點 Toolbox。缺資料時記阻礙，不以假設係數代替。
3. **內容：** 依下列工作包 A–G；不納入完整輪速、縱向純滑移模型或控制器。
4. **檔案：** 審核 / 更新 config/parameter_registry.csv、config/tire_parameters.m、models/pacejka_lateral.m、models/combined_slip.m、tests/test_tire_model.m、experiments/exp01_tire/README.md；新增規劃入口 `experiments/exp01_tire/run_exp01.m`，必要時審核既有 fit_official_lateral.m；更新 model_specification、references、來源證據及 docs 驗證摘要；輸出 results/exp01_tire/<run_id>/。
5. **實驗：** A 純側偏與 linear 對照；B alpha × 縱向力使用率掃描；C Fx–Fy 摩擦圓；D 官方參考曲線對照與加密重跑。條件固定且落在來源有效域。只在資料支持時測載重 / 摩擦敏感度。
6. **驗收：** A–G 全數完成，下面數值檢查全部通過；圖表三類均有、帶單位與工況；來源與配置欄位無必要缺漏；獨立重跑指標在事先指定容差內一致；未解決必要 Pending 不可驗收。
7. **限制：** 四係數無偏移模型與摩擦圓是近似；官方模型輸出擬合不是量測；單一載重擬合不得外推；既有係數不自動採認。
8. **下一關：** S1 摘要、測試與來源由人工驗收，正式確認單輪與車軸力的定義及 S2 假設，再授權 S2。

#### S1 詳細工作包與關卡

| 包 | 任務與交付 | 明確驗收 |
| --- | --- | --- |
| A 既有內容審查 | 比對 intake 清冊、舊狀態、函數與 JSON / MAT 的產生路徑，列可沿用 / 需修正 / 無法證實 | 不刪歷史；每個數值結果標明證據狀態；無法重現不算通過 |
| B 官方資料選擇 | 優先官方係數 / TIR、官方量測，或官方可重現模型曲線；乘用車候選見來源文件 | 確切型號 / 模型、MF 版本、資料版本、單輪工況、來源 locator、使用限制都有紀錄；不能拿縱向 B,C,D,E 當側向係數 |
| C 公式及參數定義 | 對照來源座標、alpha 符號 / rad、Fy 方向、B,C,D,E 單位、偏移、Fz / mu 的意義 | 每個採用參數都可追溯；沒有默認零值；載重、速度、胎壓、外傾、alpha 域核定；mu 與峰值不重複縮放 |
| D 純側偏與 linear | 審核 / 建立四係數 law 與同原點斜率 linear 基準；若擬合保留原始含偏移資料及訓練 / 驗證拆分 | 記錄 RMSE、最大絕對誤差、近零斜率差；驗收門檻在新擬合前依資料精度 / 研究需求核定，不直接採用既有 5% 等門檻 |
| E 簡化 combined slip | 採明確核定之 Fx 輸入摩擦圓或另行審批方法；定義零載重與超限處置 | Fx=0 還原純側偏、正負 Fx 一致、縱向使用率增加時側向幅值不增、全域符合宣告力界線；不得以隱藏裁切掩蓋不一致 |
| F 自動數值驗證 | 下列檢查與網格 / 差分收斂；建立可獨立重跑入口 | 所有必要測試執行且通過，失敗 / 跳過如實保存；容差理由寫入設定及摘要 |
| G 證據與交接 | 三類圖、輸出、版本、指標、限制與 S1 驗收表 | 清潔 MATLAB 工作階段獨立重跑；完整 metadata / config / metrics / summary 與測試狀態；人工確認後才進 S2 |

必要數值檢查：

- 對所選無偏移模型，Fy(0)=0、奇對稱、正 alpha 對正 Fy；若選偏移版本則改用其已核定性質，不強制錯誤零點。
- 小角導數對照 `B*C*D`；多個差分步長確認收斂；linear 模型只在預先界定小角域比較。
- 全域有限實數、尺寸規則、有效域拒絕 / 明確處理；NaN、Inf、複數、負載重、錯尺寸與超限輸入測試。
- Fx=0 一致性、固定 alpha 下 abs(Fy) 對 abs(Fx) 非增、正負 Fx、邊界與零載重行為。
- 圓模型需 `Fx^2+Fy^2 <= (mu*Fz)^2 + epsilon_force_squared`，誤差項單位 N²；正規化測試在 Fz>0 使用；先確認 abs(Fy0)<=mu*Fz。
- 峰值與曲線隨網格加密穩定、連續性 / 邊界左右極限；摩擦圓邊界導數可能不光滑，不能要求不存在的光滑性。
- 對官方原始曲線及保留驗證點計算誤差，不只對擬合訓練點；無原始來源時不得算官方對照通過。
- 純側偏、combined-slip、friction circle 圖不得外推來源工況；圖表說明模型特性而非實車驗證。

### S2 — Nonlinear Dynamic Bicycle Model

1. **目標：** 建立共用 3-DOF Plant 與全域運動學。
2. **前置：** S1 人工驗收；車體參數、固定載重、軸力與速度有效域核定。
3. **內容：** 力旋轉、軸合成、動態 RHS、運動學、輸入與終止條件、數值積分。
4. **檔案：** 規劃 models/vehicle_dynamics.m、models/vehicle_kinematics.m、config/vehicle_parameters.m、experiments/exp02_plant/run_exp02.m、tests/test_vehicle_model.m 與驗證摘要。
5. **測試：** 直線、零力、左右鏡像、小轉角、力矩方向、座標旋轉、時間步長加密與獨立重跑。
6. **驗收：** 單位 / 符號檢查全通過；力與力矩合成可手算對照；低速 / 超域明確終止；步長加密差異低於事先核定容差。
7. **限制：** 平面、固定載重、理想軸力，無懸吊 / 輪速或實車精度證據。
8. **下一關：** 人工通過 S2 測試與參數表，授權 S3。

### S3 — Drifting Equilibrium and Stability Analysis

1. **目標：** 找可行非零側滑平衡、分支及局部穩定性。
2. **前置：** S2 驗收；半徑 / 速度範圍、輸入界線與殘差縮放核定。
3. **內容：** 固定半徑約束、多初值掃描、可行性篩選、Jacobian 與特徵值。
4. **檔案：** 規劃 models/solve_equilibrium.m、models/linearize_vehicle.m、experiments/exp03_equilibrium/run_exp03.m、tests/test_equilibrium.m、解目錄與摘要。
5. **測試：** 多初值 / 分支重算；RHS 殘差；在 Plant 從平衡初值積分；多步長有限差分 Jacobian 對照。
6. **驗收：** 每個解有殘差、限制、初值與求解器狀態；至少一個來源域內可行甩尾平衡，否則記研究阻礙而非虛構解；Jacobian 與維持誤差通過預定容差；不穩定點記積分誤差放大窗。
7. **限制：** 未找到不等於不存在；特徵值是局部分析，長時漂移不能單獨作殘差判斷。
8. **下一關：** 人工選定可行設計點與有效域，授權 S4。

### S4 — LQR Controller

1. **目標：** 建立可解釋的局部穩定與路徑控制基準。
2. **前置：** S3 驗收；誤差狀態、權重尺度、控制週期、限制與所需工具確認。
3. **內容：** 控制能力 / stabilizability 分析、增益、飽和策略、明確路徑誤差架構。
4. **檔案：** 規劃 controllers/lqr_controller.m、config/lqr_config.m、experiments/exp04_lqr/run_exp04.m、tests/test_lqr.m 與摘要。
5. **測試：** 線性閉迴路特徵值、非線性 Plant 擾動恢復、飽和與不同擾動幅度、路徑誤差。
6. **驗收：** 設計點可穩定；預定局部擾動集恢復門檻通過；硬限制不超出或由共用致動限制與處理規則處置；失敗域完整記錄。
7. **限制：** 局部線性、飽和後穩定性不自動成立。
8. **下一關：** 人工接受 LQR 基準及比較設定，授權 S5。

### S5 — Linear MPC

1. **目標：** 在一致基準加入顯式輸入 / 變化率限制。
2. **前置：** S4 驗收；離散化、時域、成本、QP 能力與失解政策核定。
3. **內容：** 線性預測、約束、求解器、可行性檢查、fallback。
4. **檔案：** 規劃 controllers/linear_mpc.m、config/linear_mpc_config.m、experiments/exp05_linear_mpc/run_exp05.m、tests/test_linear_mpc.m。
5. **測試：** 無約束區與 LQR 對照、限制啟動、不可行 / 超時注入、共用 Plant 恢復與追蹤。
6. **驗收：** QP 殘差及限制符合預定容差；每步記求解狀態 / 時間；失解依已定政策且有限輸出；比較不改物理參數，不要求一定優於 LQR。
7. **限制：** 線性預測域與遞迴可行性未必有保證。
8. **下一關：** 人工驗收限制處置與比較，授權 S6。

### S6 — Nonlinear MPC

1. **目標：** 評估非線性預測的性能與成本。
2. **前置：** S5 驗收；預測離散化、NLP 能力、初值與時間預算核定。
3. **內容：** 非線性預測、warm start、約束、失解 / 超時 fallback。
4. **檔案：** 規劃 controllers/nonlinear_mpc.m、config/nonlinear_mpc_config.m、experiments/exp06_nonlinear_mpc/run_exp06.m、tests/test_nonlinear_mpc.m。
5. **測試：** 預測對照 Plant、約束殘差、多初值、失解注入與基準情境。
6. **驗收：** 殘差通過預定門檻；失解可追溯且按政策處理；完整記每步成本、迭代與狀態；不隱藏未收斂解。
7. **限制：** 局部極值、計算成本、有限硬體上不保證即時性。
8. **下一關：** 人工核定三控制器版本與凍結比較矩陣，授權 S7。

### S7 — Unified Controller Evaluation

1. **目標：** 可重現且公平比較三控制器。
2. **前置：** S4–S6 驗收；凍結 Plant、參數、情境、調參預算、門檻與評估集。
3. **內容：** 名義 / 擾動 / 不確定性矩陣、重複 runs、指標彙整、失敗案例。
4. **檔案：** 規劃 experiments/exp07_comparison/run_exp07.m、config/evaluation_scenarios.json、docs/controller_evaluation.md、tests/test_evaluation_contract.m。
5. **測試：** 同情境同種子、版本 / 參數快照一致性、加密積分抽查、獨立重建彙總。
6. **驗收：** 矩陣每格有 run 或明確阻礙；全部失敗列入分母；指標可由輸出重算；差異不混入 Plant / 硬體不一致；未證實優勢也如實報告。
7. **限制：** 模擬情境涵蓋有限，不作統計或真車泛化保證。
8. **下一關：** 人工接受比較與限制，選定展示工況，授權 S8。

### S8 — Simulink Integration and Final Demonstration

1. **目標：** 重現已驗證 MATLAB 流程與最終展示。
2. **前置：** S7 驗收；必要 Simulink 功能、介面、sample times 與求解器核定。
3. **內容：** 包裝已驗證函數、排程、記錄、展示與最終研究報告。
4. **檔案：** 規劃 simulink/drifting_demo.slx、experiments/exp08_simulink/run_exp08.m、tests/test_simulink_parity.m、docs/final_report.md。
5. **測試：** 同初值 / 輸入 / 設定下 MATLAB–Simulink 時序對照；多步長與啟停重跑。
6. **驗收：** 軌跡與指標差在預定整合容差內；介面差異清楚；所有核心結論可追溯至 runs；演示可獨立啟動。
7. **限制：** 模擬展示不等同 HIL、真車或安全驗證。
8. **下一關：** 人工驗收核心研究；S9 另定範圍與授權，不自動啟動。

### S9 — Optional Research Extensions

1. **目標：** 選擇性探索 RL、Drift-to-Grip、Drift Parking、F1TENTH / FSAE 連結。
2. **前置：** 核心驗收，逐項人工核定問題、資源與安全 / 模型能力需求。
3. **內容：** 每個選項另立規格；可能需估測、低速 / 倒車、暫態、輪速或平台重參數化。
4. **檔案：** 規劃 docs/extensions/<topic>.md、獨立實驗 / 測試 / 設定；不修改外部專案。
5. **測試：** 每項先定模型適用性與新基準，再與核心方法對照。
6. **驗收：** 每項有明確假設、來源、可重現指標與獨立通過表；未核定者保持未開始。
7. **限制：** 現有乘用車模型不能直接宣稱適用縮尺競速車或真車。
8. **下一關：** 逐項人工驗收；無自動後續階段。
