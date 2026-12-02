> S0 整合註記（2026-11-17）：以下為既有歷史內容，未在本次重新驗證；其中授權、無檔案或無結果等狀態陳述可能已過時。現行計畫見 [research_plan.md](research_plan.md)，模型規格見 [model_specification.md](model_specification.md)，實際盤點見 [progress.md](progress.md)。本次不啟動 S1。

# Stage 1 輪胎模型規格（未實作）

狀態：來源關卡未通過。使用者已授權 Stage 1，但亦明確要求缺少可信側向資料時停止；目前沒有正式模型函數、擬合結果或已驗證參數。來源詳見 [參數來源查核](vehicle_parameter_sources.md)。

## 規劃座標與純側滑模型

規劃輪胎座標 x 向前、y 向左、z 向上；Fy 為路面施於輪胎的左向力，Fz 使用向上法向載重的非負幅值。前進速度為正時定義 alpha = -atan2(vy_tire, vx_tire)，即輪胎指向相對接地速度方向的角差，因此正 alpha 對應正 Fy。此為專案規格，尚未完成與來源 ISO / SAE 慣例的對照；取得資料時須明確轉換，不可直接假設相同符號。

依使用者指定：

```text
z = B * alpha
Fy0 = D * sin(C * atan(z - E * (z - atan(z))))
C_alpha = B * C * D
```

alpha 用 rad，B 用 rad^-1，C / E 無因次，D 為 N，C_alpha 為 N/rad。此規格為無水平及垂直偏移的簡化模型；完整 MF 的不對稱、偏移、載重 / 外傾 / 胎壓效應不能默默刪除後宣稱等效。若擬合，須保存原始曲線、工況、範圍、擬合權重、RMSE、最大絕對誤差與近零斜率差異，再判定是否可接受。未執行擬合，沒有誤差數值。

## 簡化 combined slip

```text
q = mu * Fz
Fy = Fy0 * sqrt(max(0, 1 - (Fx/q)^2))
abs(Fx) <= q
```

這是本研究指定的摩擦圓近似，並非 MathWorks 完整 MF combined-slip。Fx 為外部指定的單輪縱向力 [N]，本版不建立輪速或縱向滑移率模型。

僅限制 Fx 不足以保證完整摩擦圓：純滑移模型還必須在有效範圍滿足 abs(Fy0) <= mu*Fz。取得係數時須驗證此條件，或明確核定物理縮放；不得隱藏裁切來掩蓋不一致。零載重須避免除零：規劃只接受 Fx=0 並輸出零力；Fx 非零則拒絕。負載重、非有限值、複數、錯誤尺寸與超出有效範圍的輸入均須明確報錯；超出摩擦限制規劃直接拒絕，避免默默飽和。

## 驗證狀態

使用者要求的八項數值測試（零點、符號、斜率、Fx=0 一致性、幅值單調性、摩擦圓、有限實數、非法 / 零載重輸入）全部 **未執行**。原始與簡化模型對照亦未執行。未建立 `tests/test_tire_model.m`，因正式模型尚未獲得可用側向參數。

預定入口與函數仍為 `config/tire_parameters.m`、`models/pacejka_lateral.m`、`models/combined_slip.m`、`experiments/exp01_tire/run_exp01.m`；目前均未建立。Experiment 1A / 1B / 1C 的 PNG 與 MAT 結果尚不存在。
