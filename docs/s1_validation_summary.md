# S1 驗收摘要

2026-11-18（S1 於 2026-11-17 開始），S1.1–S1.4 / 工作包 A–G 技術交付完成，等待人工驗收。S2 保持未開始。S0 起點 commit 為 `b1de0a7fb11f3781ed82f1944dd56cf8ab5d4879`；本次提交結果由 git log 與交付回報識別。

## 官方來源、公式與參數

採用 MathWorks `Mid-size passenger car 235/45R18`，MF52。所有值由本機 R2026a Update 5 / Extended Tire Features 26.1.3 的公開 solver 輸出重現。單輪固定工況，公式及來源詳見 [模型規格](model_specification.md) 與 [完整參數來源](vehicle_parameter_sources.md)。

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

## 實際 runs 與產物

- 開發整合 run `20261117T155244876Z_tp193a4929_51ae_49a7_96f1_85baf84a90fa` 已通過，用於檢視圖表及補齊來源 metadata。保留原位。其後為來源 metadata 與圖例排版做的開發 / 對照 runs 亦全部保留，完整清冊見本次 log。
- 正式基準 run `20261117T160530638Z_1d6ba464` 從 `/tmp` 開始的全新 MATLAB 工作階段執行。
- 獨立重跑 `20261117T160612199Z_58c6a8a6` 從專案目錄開始的另一個全新 MATLAB 工作階段執行，相同程式、設定與套件。
- 兩次正式 run 的 14 項數值指標、7 組實驗數值陣列、官方及加密曲線差均為零。容差及比較結果見 [重現性紀錄](../results/exp01_tire/20261117T160612199Z_58c6a8a6/reproducibility.json)。

每個 run 保有 config.json、metadata.json、metrics.json、tests.csv、summary.md、source_manifest.json、Git 差異、原始碼快照、results.mat 及三張 PNG。MAT / PNG / source_snapshot 本機保留，metadata、指標、摘要與 manifest 可追蹤。SHA-256 於 metadata 留存。正式 runs 的數學與數值程式及 CSV 與交付版一致；Git 格式檢查後僅去除 plot_exp01.m 檔尾多餘空行，執行快照保持原樣。較早開發 runs 保留當時快照。

## 三項實驗結果

A 純側偏峰值為 4679.987459 N，峰值角 0.08730165424 rad（5.00201633 deg）；正負奇對稱。原點斜率 98650.960267 N/rad，官方斜率 98892.655028 N/rad，差 -0.244401%。線性域 ±0.01 rad，最大力差相對 BCD*0.01 為 0.342691%，低於事前 2% 門檻。

B 使用率 0、0.25、0.5、0.75、0.9、1 的側向縮放依序為 1、0.968246、0.866025、0.661438、0.435890、0。Fx=0 還原純側偏，正負 Fx 對稱，全部 abs(Fy) 隨 abs(Fx) 非增。

C 共掃描 301*121=36421 組正負 alpha / Fx，max(Fx²+Fy²-q²)=0 N²；容差為 6.22500312e-7 N²。超限輸入明確拒絕。零載重僅接受 Fx=0 並回零力。

- [純側偏與官方誤差圖](../results/exp01_tire/20261117T160612199Z_58c6a8a6/figures/exp01a_pure_lateral.png)
- [Combined-slip 圖](../results/exp01_tire/20261117T160612199Z_58c6a8a6/figures/exp01b_combined_slip.png)
- [摩擦圓圖](../results/exp01_tire/20261117T160612199Z_58c6a8a6/figures/exp01c_friction_circle.png)
- [MAT 數值陣列](../results/exp01_tire/20261117T160612199Z_58c6a8a6/results.mat)、[指標](../results/exp01_tire/20261117T160612199Z_58c6a8a6/metrics.json)、[測試結果](../results/exp01_tire/20261117T160612199Z_58c6a8a6/tests.csv)

## 官方對照與測試

801 訓練點、800 交錯保留點，另取 3201 點官方加密曲線，不重擬合加密資料。直接對照保留含偏移原始力，RMSE=130.288461 N，max error=204.915049 N；保留點 RMSE=130.291864 N，max=204.915049 N。加密後 RMSE 差=0.00170079 N、max 差=0.000836513 N。三個最佳化起點均收斂，重擬合與既有候選係數相同。

自動測試 **14/14 passed、0 failed、0 incomplete**，每次正式 run 均實際執行。涵蓋零點 / 奇對稱 / 正向力、三步長 BCD、linear 域、連續性及摩擦邊界、Fx=0、使用率單調、正負 Fx 摩擦圓、有限實數 / 尺寸、零與非法載重、超限、NaN / Inf / 複數 / 空值 / 錯尺寸、參數非法、峰值與加密穩定性。另 14 個正式 metric 全通過，重現性 comparison 通過。無跳過或未執行的必要數值檢查。

## A–G 驗收對照

| 包 | 證據 | 狀態 |
| --- | --- | --- |
| A 接手 | s1_intake_review.md，原 hash / S0 revision，歷史產物保留 | 完成 |
| B 官方資料 | 新 runs 的 solver 曲線、套件版本、API hash、公開邊界 | 完成 |
| C 參數與使用條件 | model_specification、CSV、config、來源表；固定單輪工況 | 完成，假設待人工接受 |
| D 純側偏 / linear | 圖 A、原始及保留點誤差、零偏置差異保留 | 完成 |
| E Combined slip | 圖 B / C、力圓 / 超限 / 零載重驗證 | 完成，等向性為明列假設 |
| F 自動驗證 | 每 run 14 tests + 14 metrics，全通過 | 完成 |
| G 證據 / 交接 | 兩次全新工作階段、全部 run 紀錄、SHA-256、progress / handoff / log | 完成，待人工驗收 |

容差依據見 [事前協定](s1_validation_protocol.md)。4% Fz RMS / 6% Fz max 是執行者選定的名義力近似預算，已知歷史結果，因此不稱盲測，也沒有以量測精度為依據。未因結果放寬門檻。

## 限制與 S2 前問題

固定 Fz=4300 N、Vx=27.78 m/s、零外傾，alpha 對稱域內的單輪數值驗證。四係數 law 省略官方偏置與不對稱；mu=D/Fz 是簡化側向峰值比，縱向等容量為摩擦圓假設。未以量測或完整官方 combined slip 校準其耦合。IP 單位文件歧義對本次 MF52 輸出無影響，轉模型時仍須核對。MATLAB 產圖提示無硬體圖形加速，PNG 已實際產生及視覺檢查。

進入 S2 前須人工接受 S1 誤差預算及等向性，核定車型、m / Iz / lf / lr / g、前後軸法向載重與輪胎資料、單輪至軸力合成。不能把 4300 N 單輪擬合套用任意軸載。另需確認速度 / 低速終止、前軸 Fx=0、後軸總 Fx_r 的分配及上下限、轉向限制。S2 所需參數維持 Pending。

## 重現

```bash
cd /data/autonomous-drifting
timeout --signal=TERM --kill-after=5s 120s /usr/local/MATLAB/R2026a/bin/matlab -batch "addpath('/data/autonomous-drifting/experiments/exp01_tire'); run_exp01"
```

本機沙箱內 CLI 曾快速失敗，正式 runs 皆在已核准的沙箱外執行。入口自尋專案根目錄，退出時復原 MATLAB path，重跑建立新 run 目錄。只跑單元測試可用 `addpath('tests'); r=runtests('tests/test_tire_model.m'); assert(all([r.Passed]));`，從專案根目錄執行。
