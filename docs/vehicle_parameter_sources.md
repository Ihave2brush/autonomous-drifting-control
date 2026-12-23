# S1 採用輪胎與參數來源

Exp 1 單輪擬合與整車模型的參數分開管理。整車模型的前後軸靜載荷、參數來源與使用假設見 [vehicle_params.json](../config/vehicle_params.json)。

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

來源 locator 為官方 builtin 文件的 Input Arguments / Output Arguments 及 compute 文件的 Examples；本機資料定位為 `reference`、`dense` in results.mat、config.json 與 source_manifest.json。可重建原始數值及採用設定。驗證門檻見[輪胎驗證規格](s1_validation_protocol.md)。

本機讀得來源 FZMIN=100 N、FZMAX=6537 N、ISO ALPMIN=-0.3265 rad、ALPMAX=0.3239 rad、CAMMIN=-0.1052 rad、CAMMAX=0.1052 rad、VXLOW=1 m/s。這些是模型公開界線，不是實測可信區間。簡化模型僅接受 Fz=4300 N 或零載重；無其他正載重的校準，不外推整個來源載重域。

官方 ISO alpha 是速度相對輪胎方向的角差，專案採 alpha=-atan2(vy_tire,vx_tire)，故 alpha_project=-alpha_ISO；Fy 仍沿左向 y。以三個差分步長核對來源斜率為正。官方零角度 Fy=-204.540983778229 N，直接保存並納入誤差，簡化公式採零偏移，不作隱含去中心化。

官方 compute 範例以 220000 等 Pa 量級數值供應 IP，但公開 tireData property 文字標 kPa。此次明確保留供應數值 262000 與其 Pa 詮釋假設，並以 262 / 262000 的兩組輸入對本次 MF52 工況核對，全部 Fy 差為 0 N。此結果解除了本次數值曲線受該單位歧義影響的疑慮，但未驗證真實胎壓效應，轉 MF62 或做壓力研究前需重新核對。

必要來源欄位、推導與假設另記於 config/parameter_registry.csv。未取得該 builtin 的實測資料、內部係數精度、壓力有效域或速度上界，這些不作本次固定工況的驗證宣稱。

- 官方模型名稱與版本選項，以及隱藏係數限制。[tireModel.builtin](https://www.mathworks.com/help/vdynblks/ug/tiremodel.builtin.html)
- 官方 solver 的公開使用方法與 IP 供應範例。[tireModel.compute](https://www.mathworks.com/help/vdynblks/ug/tiremodel.compute.html)
- 支援套件的模型類型與工作流程。[Extended Tire Features](https://www.mathworks.com/help/vdynblks/ug/get-started-with-the-extended-tire-features-for-vehicle-dynamics-blockset.html)

---
