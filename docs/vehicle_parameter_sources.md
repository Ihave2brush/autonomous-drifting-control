# S1 採用輪胎與參數來源

更新 2026-11-18。S1 已由官方模型重新取樣及擬合，數值驗證完成，待人工驗收。以下為現行採用紀錄，後面的早期查核保留為歷史。

採用 MathWorks `Mid-size passenger car 235/45R18`，明確指定 MF52。一般乘用車定位符合 S1，四係數 law 為其側向輸出的簡化擬合。官方內建參數隱藏，透過公開 `tireModel.builtin` / `compute` 取得原始含偏移曲線，未匯出隱藏係數。環境為 MATLAB R2026a Update 5，Extended Tire Features 26.1.3。實際 API 路徑與 SHA-256 見各 run metadata。

| 符號 | 值 | 單位 | 來源與性質 |
| --- | ---: | --- | --- |
| B | 14.3983739698 | rad⁻¹ | 原始側向曲線的無偏移四係數擬合 |
| C | 1.46400708488 | 1 | 同上 |
| D | 4679.9874586 | N | 單輪力尺度，同上 |
| E | -1.62709298663 | 1 | 同上 |
| Fz | 4300 | N | 執行者選定且落於來源公開載重域的單輪工況 |
| mu_eff | 1.08836917642 | 1 | D/Fz，等效側向峰值；等向圓的縱向能力為假設 |
| C_alpha | 98650.9602674 | N/rad | B*C*D |
| alpha | [-0.3239,0.3239] | rad | 來源域內的對稱子集 |
| gamma | 0 | rad | 選定工況，未驗證外傾敏感性 |
| Vx | 27.78 | m/s | 選定合成工況，未驗證速度敏感性 |
| IP API input | 262000 | Pa-valued input | 依官方 compute 範例；文件單位歧義見下文 |
| linear alpha 域 | [-0.01,0.01] | rad | 事前小角線性比較域 |

來源 locator 為官方 builtin 文件的 Input Arguments / Output Arguments 及 compute 文件的 Examples；本機資料定位為 `reference`、`dense` in results.mat、config.json 與 source_manifest.json。可重建原始數值及採用設定。正式 run 為 `20261117T160530638Z_1d6ba464` 及 `20261117T160612199Z_58c6a8a6`，完整路徑與驗證摘要見 [S1 驗收摘要](s1_validation_summary.md)。

本機讀得來源 FZMIN=100 N、FZMAX=6537 N、ISO ALPMIN=-0.3265 rad、ALPMAX=0.3239 rad、CAMMIN=-0.1052 rad、CAMMAX=0.1052 rad、VXLOW=1 m/s。這些是模型公開界線，不是實測可信區間。簡化模型僅接受 Fz=4300 N 或零載重；無其他正載重的校準，不外推整個來源載重域。

官方 ISO alpha 是速度相對輪胎方向的角差，專案採 alpha=-atan2(vy_tire,vx_tire)，故 alpha_project=-alpha_ISO；Fy 仍沿左向 y。以三個差分步長核對來源斜率為正。官方零角度 Fy=-204.540983778229 N，直接保存並納入誤差，簡化公式採零偏移，不作隱含去中心化。

官方 compute 範例以 220000 等 Pa 量級數值供應 IP，但公開 tireData property 文字標 kPa。此次明確保留供應數值 262000 與其 Pa 詮釋假設，並以 262 / 262000 的兩組輸入對本次 MF52 工況核對，全部 Fy 差為 0 N。此結果解除了本次數值曲線受該單位歧義影響的疑慮，但未驗證真實胎壓效應，轉 MF62 或做壓力研究前需重新核對。

必要來源欄位、推導與假設另記於 config/parameter_registry.csv，車體參數維持 Pending。未取得該 builtin 的實測資料、內部係數精度、壓力有效域或速度上界，這些不作本次固定工況的驗證宣稱。

- 官方模型名稱與版本選項，以及隱藏係數限制。[tireModel.builtin](https://www.mathworks.com/help/vdynblks/ug/tiremodel.builtin.html)
- 官方 solver 的公開使用方法與 IP 供應範例。[tireModel.compute](https://www.mathworks.com/help/vdynblks/ug/tiremodel.compute.html)
- 支援套件的模型類型與工作流程。[Extended Tire Features](https://www.mathworks.com/help/vdynblks/ug/get-started-with-the-extended-tire-features-for-vehicle-dynamics-blockset.html)

---

## 早期查核歷史（已由上述 S1 實際執行狀態更新）

> S0 整合註記（2026-11-17）：以下為既有歷史內容，未在本次重新驗證；其中授權、無檔案或無結果等狀態陳述可能已過時。現行計畫見 [research_plan.md](research_plan.md)，模型規格見 [model_specification.md](model_specification.md)，實際盤點見 [progress.md](progress.md)。本次不啟動 S1。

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
