# Stage 1 參數來源查核

查核日期：2026-11-17。狀態：未取得可信的側向係數或可供擬合的原始曲線，依本階段使用者停止條件，不進行正式模型實作。

## 候選資料與選擇理由

候選為 MathWorks `Mid-size passenger car 235/45R18`（優先評估 MF52，MF62 亦可）；乘用車定位符合研究範圍。這只是候選，尚未取得模型，並非已核定的參數組。

- [Extended Tire Features](https://www.mathworks.com/help/vdynblks/ug/get-started-with-the-extended-tire-features-for-vehicle-dynamics-blockset.html)：官方模型與資料工作流程入口。
- [tireModel.builtin](https://www.mathworks.com/help/vdynblks/ug/tiremodel.builtin.html)：確認候選名稱與 MF52 / MF62 選項。內建係數隱藏並顯示零值，且不可匯出；不可將這些零值作為實體參數。未來若環境可用，可利用官方計算出的曲線擬合，須保留工況與誤差。
- [Example Tire Data](https://www.mathworks.com/help/vdynblks/ug/example-tire-data.html)：另有 GCAPS 235/45R18 94V 乘用車資料說明。側向掃描列出單輪載重 2150、4300、5160、6450 N，速度 27.78 m/s，胎壓 262 kPa，外傾角 -6、0、6 deg，縱向滑移率為零。僅取得資料說明，未取得量測列，也未確認它與上述內建模型為相同資料集。
- [Import and View Tire Data](https://www.mathworks.com/help/vdynblks/ug/import-and-view-tire-measurement-data.html)：範例使用 TYDEX `.tdx` 資料與支援套件。本次未安裝或下載套件。
- [Magic Formula Tire Force and Torque](https://www.mathworks.com/help/sm/ref/magicformulatireforceandtorque.html)：區分單輪力、側偏角與完整 combined-slip 模型；文件列參數意義，未提供本專案可用的完整實體係數組。
- [Tire Parameterization and Performance](https://www.mathworks.com/help/sdl/ug/vehicle-tire.html)：所列擬合針對縱向力，不採用其係數作為側向 B、C、D、E。

線上頁面標示 R2026b；本機為 R2026a。R2026a 封存的 Example Tire Data 網頁讀取失敗，未宣稱線上內容已在本機版本驗證。

## 參數狀態表

| 項目 | 數值 / 狀態 | 單位與待補證據 |
| --- | --- | --- |
| MF 版本 | 候選 MF52；未取得模型 | 需模型檔與版本，或官方曲線產生紀錄 |
| 側向 B | 未取得 | rad^-1；須依公式與角度單位核對 |
| 側向 C | 未取得 | 無因次 |
| 側向 D | 未取得 | N；若來源為無因次峰值係數，須依載重及縮放轉換 |
| 側向 E | 未取得 | 無因次 |
| Fz | 未核定 | N、單輪；上述資料工況不是本模型已核定載重 |
| mu | 未取得 | 無因次；需區分摩擦峰值與 LMUY 等縮放因子 |
| alpha | 規格使用 rad；有效範圍未知 | 須取得來源 ALPMIN / ALPMAX 或量測掃描範圍 |
| 載重有效範圍 | 未取得 | 來源 FZMIN / FZMAX；不可將少數量測工況當成連續有效範圍 |
| 外傾 / 胎壓 / 速度 | 未核定 | 擬合時固定並保存；不可隱含忽略 |
| 單輪 / 車軸 | 規劃使用單輪 | 車軸需另定左右輪力合成及載重分配 |

未填入 `config/parameter_registry.csv` 的數值，因尚無已核定模型參數。未把通用類別預設範圍當成特定輪胎的實測適用範圍。

## 本機證據與解除缺口

安裝目錄 `/usr/local/MATLAB/R2026a` 內遞迴掃描未找到 `.tir`（不分大小寫），相關 `.tdx` / `.tyd` 掃描也未發現資料。`toolbox/vdynblks` 不存在；`toolbox/physmod` 僅見 `simscape`、`common`。這是檔案層檢查，不是所有 Toolbox 或授權盤點；其他使用者路徑與其他研究專案未掃描。

繼續前需提供其一：具來源及有效範圍的官方側向 TIR / 係數組；官方側向量測資料；或可在可用環境中取得的官方模型曲線（含模型名、版本、工況與單位）。另需有可執行 MATLAB 的環境，才能報告測試與實驗結果。本次不安裝、不修復系統或授權。

## 下一階段車體參數清單（未實作）

Dynamic Bicycle Model 需要：質量 m [kg]、橫擺慣量 Iz [kg m^2]、質心至前後軸距 lf/lr [m]、重力加速度 g [m/s^2]、前後輪胎資料與單輪載重 [N]、道路摩擦定義、轉向角 / 轉角速率限制 [rad, rad/s]、後軸縱向力與變化率限制 [N, N/s]。若建模阻力或載重轉移，另需相關來源參數；若使用扭矩 / 輪速輸入，另需有效半徑、輪慣量及致動器定義，不能在目前模型中默認存在。

情境設定還需 Skidpad 半徑、速度範圍、初值與低速有效界線，均不填猜測值。
