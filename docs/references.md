# 輪胎模型資料來源

驗證環境為 MATLAB R2026a Update 5 與 Extended Tire Features 26.1.3。

| ID | 來源 locator | 實際用途與證據 |
| --- | --- | --- |
| MW-S1-01 | tireModel.builtin，Input Arguments / Output Arguments | 指定 Mid-size passenger car 235/45R18、MF52；隱藏係數以 solver 輸出擬合，未將顯示零值採作係數 |
| MW-S1-02 | tireModel.compute，Examples / Compute Tire Forces Using Tire Model Solver | 公開取曲線介面，原始 alpha / Fy、工況與版本保存於各 run results.mat / metadata |
| MW-S1-03 | tireData Properties，CoordinateSystem / alpha / Fy / IP | ISO 座標、角度 rad / 力 N；IP 文字單位 kPa 與 compute 範例 Pa 量級不一致，保留歧義及 MF52 雙輸入輸出差為零的實驗 |
| MW-S1-04 | 本機 tireModel.builtin 模型公開屬性 | FZMIN / FZMAX / ALPMIN / ALPMAX / CAMMIN / CAMMAX / VXLOW；metadata.official_limits 保存實際數值 |

未取得測量原始資料或完整 hidden MF 係數，未把 GCAPS Example Tire Data 認定與此 builtin 同一資料集。側向 B/C/D/E 僅由側向曲線擬合，未採用縱向係數。來源版本、參數定位與公式詳見 [採用參數](vehicle_parameter_sources.md)。

- 內建模型 API、版本選項及輸出限制。[tireModel.builtin](https://www.mathworks.com/help/vdynblks/ug/tiremodel.builtin.html)
- 官方 solver 與範例工況。[tireModel.compute](https://www.mathworks.com/help/vdynblks/ug/tiremodel.compute.html)
- 座標與 channel 單位。[tireData Properties](https://www.mathworks.com/help/vdynblks/ug/tiredata-properties.html)
