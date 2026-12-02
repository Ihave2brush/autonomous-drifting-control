# References — 來源及證據狀態

S0 查閱日期：2026-11-17。官方資料優先；參考入口不等於已取得參數。HTML 無頁碼時記章節 / 表格；採用資料時需記檔名、版本、hash、工況、資料列與單輪 / 軸。此段為 S0 歷史查閱狀態；目前 S1 已採用的來源與係數證據見文末更新。

| ID | 來源 | 本次證據與用途 | 尚缺 |
| --- | --- | --- | --- |
| MW-01 | [Get Started with the Extended Tire Features for Vehicle Dynamics Blockset](https://www.mathworks.com/help/vdynblks/ug/get-started-with-the-extended-tire-features-for-vehicle-dynamics-blockset.html) | 本次已查閱，頁面標示 R2026b；Description / Workflow Options 列 tireData、tireModel、MF5.2 / MF6.2 與資料、擬合流程 | 本機 R2026a 可用性、可取得資料 / 模型；本次未下載套件 |
| MW-02 | [Magic Formula Tire Force and Torque](https://www.mathworks.com/help/sm/ref/magicformulatireforceandtorque.html) | 本次已查閱 Description、Ports、Parameters；TIR 參數結構、ISO 慣例與 combined-slip 的官方介面參考 | 實際完整參數檔、專案符號轉換、版本相容性；不是已選用本 block |
| MW-H1 | [tireModel.builtin](https://www.mathworks.com/help/vdynblks/ug/tiremodel.builtin.html) | 歷史來源：候選 Mid-size passenger car 235/45R18；歷史記載有隱藏係數限制 | S1 重查確切 API、版本、取曲線與可匯出性；本次未核定候選 |
| MW-H2 | [Example Tire Data](https://www.mathworks.com/help/vdynblks/ug/example-tire-data.html) | 歷史來源：乘用車資料候選，見 vehicle_parameter_sources.md 原紀錄 | 未在本次取得原始量測，不認定與 builtin 相同資料集 |
| MW-H3 | [Import and View Tire Data](https://www.mathworks.com/help/vdynblks/ug/import-and-view-tire-measurement-data.html) | 歷史資料流程入口 | 資料可用性與使用條件待查 |
| MW-H4 | [Tire Parameterization and Performance](https://www.mathworks.com/help/sdl/ug/vehicle-tire.html) | 歷史提醒：不要把縱向範例係數當側向係數 | 本次未重查數值或採用參數 |

## 歷史文獻候選（本次未重查全文）

保留原 proposal.md 記載：Bakker、Nyborg、Pacejka (1987)，Tyre Modelling for Use in Vehicle Dynamics Studies，[DOI 10.4271/870421](https://doi.org/10.4271/870421)；Pacejka (2012)，Tire and Vehicle Dynamics，第 3 版，[出版社入口](https://shop.elsevier.com/books/tire-and-vehicle-dynamics/pacejka/978-0-08-097016-5)。歷史僅記書目 / 摘要，不能當已讀全文或係數證據。S3–S6 的平衡與控制文獻待各階段搜尋確認，現在不捏造引用。

## 參數採用流程

先定位官方資料或模型 → 核對版本 / 座標 / 單位 / 工況 → 保留原始證據及 hash → 如需擬合保存原曲線、設定、誤差與驗證點 → 更新參數登錄、模型規格與決策 → 人工驗收。官方模型輸出、量測資料、擬合係數與示意假設分開標示。

既有 initial_fit.json 和 config/tire_parameters.m 有數值，但欠完整 run provenance；本次未執行或驗證，不升格為正式參數或研究結果。


## 2026-11-17 S1 實際採用與查核

重新查閱 MW-01、MW-02，官方線上仍標 R2026b。S1 使用本機 R2026a Update 5 / Extended Tire Features 26.1.3 的公開 API 實際運行驗證相容性。線上說明與本機數值證據分開記錄。

| ID | 來源 locator | 實際用途與證據 |
| --- | --- | --- |
| MW-S1-01 | tireModel.builtin，Input Arguments / Output Arguments | 指定 Mid-size passenger car 235/45R18、MF52；隱藏係數以 solver 輸出擬合，未將顯示零值採作係數 |
| MW-S1-02 | tireModel.compute，Examples / Compute Tire Forces Using Tire Model Solver | 公開取曲線介面，原始 alpha / Fy、工況與版本保存於各 run results.mat / metadata |
| MW-S1-03 | tireData Properties，CoordinateSystem / alpha / Fy / IP | ISO 座標、角度 rad / 力 N；IP 文字單位 kPa 與 compute 範例 Pa 量級不一致，保留歧義及 MF52 雙輸入輸出差為零的實驗 |
| MW-S1-04 | 本機 tireModel.builtin 模型公開屬性 | FZMIN / FZMAX / ALPMIN / ALPMAX / CAMMIN / CAMMAX / VXLOW；metadata.official_limits 保存實際數值 |

未取得測量原始資料或完整 hidden MF 係數，未把 GCAPS Example Tire Data 認定與此 builtin 同一資料集。側向 B/C/D/E 僅由側向曲線擬合，未採用縱向係數。來源版本、參數定位與公式詳見 [採用參數](vehicle_parameter_sources.md)，原始曲線 / fitted coefficients 的定位及 hash 見 [S1 驗收摘要](s1_validation_summary.md)。

- 內建模型 API、版本選項及輸出限制。[tireModel.builtin](https://www.mathworks.com/help/vdynblks/ug/tiremodel.builtin.html)
- 官方 solver 與範例工況。[tireModel.compute](https://www.mathworks.com/help/vdynblks/ug/tiremodel.compute.html)
- 座標與 channel 單位。[tireData Properties](https://www.mathworks.com/help/vdynblks/ug/tiredata-properties.html)

Bakker / Pacejka 書目仍僅為歷史文獻入口，本次沒有完整文獻回顧或宣稱已讀全文。
