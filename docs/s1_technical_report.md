# S1 技術報告：輪胎模型建立、驗證與後續分析

版本 1.1，整理日期 2026-11-19。數值結果取自 2026-11-18 完成的 S1 紀錄，對應程式提交 `e0b69697c05f7e0c6387fb2209a96c2428dfbbbb`。本報告整理既有成果與待分析項目；現行研究階段及授權依 [Research Plan](research_plan.md)、[Progress](progress.md) 與 [Handoff](handoff.md) 管理。

## 1. 研究目標與 S1 要回答的問題

整體研究目標，是讓後輪驅動乘用車在固定半徑 Skidpad 上維持指定的速度與側滑狀態，並比較 LQR、Linear MPC、Nonlinear MPC 的控制表現。車輛的加速、轉彎及甩尾都受輪胎力影響，因此需要先建立來源明確、適用域清楚、可重複計算的輪胎函數。

S1 的工作是建立與驗證這個輪胎模組。它接收輪胎側滑角、法向載重及指定縱向力，回傳側向力，讓後續車輛模型可以進一步計算速度與橫擺運動。

| S1 要確認的問題 | 已完成的工作 | 對後續研究的用途 |
| --- | --- | --- |
| 輪胎側滑角增加時，側向力如何變化？ | 純側偏曲線、原點斜率、峰值及大角度行為 | 甩尾平衡點與局部穩定性分析 |
| 輪胎同時提供驅動力時，側向力如何減少？ | 使用指定 Fx 的簡化 combined-slip 掃描 | 後輪驅動與側向力耦合計算 |
| 簡化模型與官方模型有多少差異？ | 原始曲線、保留點及加密網格對照 | 界定模型近似及有效域 |
| 函數是否遵守數值與力界線？ | 自動測試、摩擦圓檢查及獨立重跑 | 提供可追溯的共用輪胎基礎 |

目前 S1 技術交付已完成，等待人工驗收。整車動力學、甩尾平衡點與控制器屬後續階段。

## 2. 為什麼採用 Magic Formula

線性輪胎模型以側向力正比於側滑角描述小角度行為。研究甩尾時，需要描述接近輪胎極限的飽和、峰值，以及峰值後的曲線形狀。Magic Formula 可透過係數擬合這些非線性特性，本專案又能取得 MathWorks 官方乘用車模型作為數值參考，因此採用其簡化形式。

本階段同時保留線性模型，作為原點附近的比較基準。Magic Formula 的純側向曲線另配合簡化摩擦圓，描述指定縱向力下的側向力減少。這兩部分共同形成目前的力輸入輪胎模組。

官方完整模型本身也可用於數值分析。本階段擬合四係數版本的依據，是既定 S1 規格採 Simplified Pacejka，並使用 Fx 作為縱向力輸入。該模型選擇及近似誤差均保留於來源與決策紀錄。

## 3. 官方來源與實際操作

### 3.1 選定的參考模型

| 項目 | 採用內容 |
| --- | --- |
| 官方模型名稱 | Mid-size passenger car 235/45R18 |
| Magic Formula 版本 | 明確指定 MF52 |
| MATLAB | R2026a Update 5，26.1.0.3346908 |
| Vehicle Dynamics Blockset | 26.1 |
| Extended Tire Features | 26.1.3，已啟用 |
| 參考資料性質 | 官方公開 solver 產生的合成側向力曲線 |
| 簡化係數性質 | 由該側向曲線擬合所得的 B、C、D、E |

選擇理由是該模型定位為乘用車輪胎，符合本階段研究對象，且本機可透過公開 API 重複產生曲線。來源模型的內部係數隱藏，因此使用可重現的輸出曲線擬合。所有側向係數均來自側向曲線。詳細來源與資料定位見 [參數來源表](vehicle_parameter_sources.md)。

### 3.2 操作流程

```text
載入官方乘用車 MF52
    → 固定單輪工況
    → 掃描側滑角並取得原始 Fy
    → 以四係數公式擬合
    → 在保留點與加密網格上比較誤差
    → 保存係數、曲線、數值設定與來源證據
```

官方模型的載入方式如下。實際取樣與擬合由實驗函數管理。

```matlab
model = tireModel.builtin("Mid-size passenger car 235/45R18", "MF52");
% official_lateral_reference 建立 tireData，再呼叫 compute(model,data)。
```

訓練使用 801 個等距點，另外 800 個交錯點保留作驗證。三組固定最佳化初值，以 base MATLAB 的 `fminsearch` 最小化經力尺度正規化的均方誤差。擬合約束為 B>0、1<C<2、D>0、E<1，以變數轉換實現。選擇已收斂且目標值最小的解，三組初值均收斂。

另以 3201 點官方曲線檢查取樣加密後的誤差變化，該曲線不參與重新擬合。交錯保留點及加密點檢查的是對同一官方模型的數值近似能力，未包含新的輪胎量測。

## 4. 座標、工況與參數

輪胎採右手座標，x 向前、y 向左、z 向上，Fy 為路面作用於輪胎的左向力。Fz 使用非負法向載重幅值。在前進工況下，專案定義輪胎側滑角：

\[
\alpha=-\operatorname{atan2}(v_{y,t},v_{x,t}).
\]

正 alpha 對應簡化模型的正 Fy。官方 ISO 角度轉換使用 alpha_project=-alpha_ISO，Fy 軸保持相同方向。輪胎側滑角描述輪向與接地速度方向的差，整車質心側滑角 beta 則由車體速度定義，兩者在後續車輛模型中需要分別計算。

### 4.1 採用值

| 符號 | 值 | 單位 | 來源或推導 |
| --- | ---: | --- | --- |
| B | 14.398373969811502 | rad^-1 | 官方側向曲線擬合 |
| C | 1.4640070848760274 | 1 | 同上 |
| D | 4679.9874585951775 | N | 同上，單輪力尺度 |
| E | -1.6270929866324009 | 1 | 同上 |
| Fz_ref | 4300 | N | 選定合成工況，位於官方公開載重域 |
| mu_eff | 1.0883691764174832 | 1 | D/Fz_ref |
| C_alpha | 98650.96026738915 | N/rad | B*C*D |
| Vx_ref | 27.78 | m/s | 選定合成工況 |
| gamma_ref | 0 | rad | 選定零外傾工況 |
| IP API input | 262000 | Pa-valued input | 按官方 compute 範例供應數值，單位歧義另記 |
| 純側偏與 combined-slip alpha 域 | [-0.3239,0.3239] | rad | 官方角度域內的對稱子集 |
| Linear alpha 域 | [-0.01,0.01] | rad | 事前設定的小角度比較域 |

4300 N 為單輪載重。mu_eff 定義為擬合側向峰值與法向載重之比，縱向可用力採相同尺度是本研究的等向摩擦圓假設。D 已包含力尺度，計算 Fy0 時不再乘一次 mu*Fz。

### 4.2 官方公開邊界與本次有效域

本機模型公開屬性為 Fz 介於 100 至 6537 N，ISO alpha 介於 -0.3265 至 0.3239 rad，外傾角介於 -0.1052 至 0.1052 rad，VXLOW=1 m/s。這些屬於來源模型的公開邊界；簡化函數目前僅支援 4300 N 正載重及零載重特例。

IP 的官方 compute 範例供應 Pa 量級數值，tireData property 文字另標 kPa。S1 保留這項文件歧義，並比較 262 與 262000 兩種輸入，本次 MF52 工況的 Fy 差為 0 N。此項檢查只支持本次曲線的數值不變性，壓力效應及其物理有效域仍待來源釐清。

## 5. 已實作的數學模型與輸入規則

### 5.1 Linear Tire Model

\[
C_\alpha=BCD,\qquad F_{y,\mathrm{linear}}=C_\alpha\alpha.
\]

此模型與簡化 Pacejka 在原點的斜率一致，使用範圍限定於 abs(alpha)<=0.01 rad。

### 5.2 Simplified Pacejka Magic Formula

\[
z=B\alpha,
\]

\[
F_{y0}=D\sin\left[C\arctan\left(z-E(z-\arctan z)\right)\right].
\]

Fy0 的單位為 N。本版本採無水平與垂直偏移的奇對稱公式，因此 Fy0(0)=0。官方原始模型在零角度的 Fy 約為 -204.541 N，S1 直接對照保留該偏置的曲線，誤差包含此差異。

### 5.3 Simplified Combined-Slip Model

令 q=mu_eff*Fz、u=Fx/q，在 Fz>0 且 abs(Fx)<=q 時：

\[
F_y=F_{y0}\sqrt{\max(0,1-u^2)}.
\]

由 abs(Fy0)<=q 可得宣告的力界線：

\[
F_x^2+F_y^2\leq q^2.
\]

此式為簡化等向摩擦圓近似。Fx 是外部指定的單輪縱向力，模型沒有輪速或縱向滑移率動態。S1 尚未以完整官方 combined-slip 曲線校準其縱橫向耦合誤差。

### 5.4 函數介面及非法輸入

```matlab
p = tire_parameters();
Fy0 = pacejka_lateral(alpha,p,Fz);
FyLinear = linear_tire(alpha,p,Fz);
Fy = combined_slip(alpha,Fx,p,Fz);
```

省略 Fz 時採 p.Fz。alpha 接受非空有限實數 double 陣列，Fx 為 scalar 或與 alpha 完全同尺寸。Fz 為非負 scalar，只接受 4300 N 或 0 N。零載重僅接受 Fx=0 並回傳零力。負載重、非有限值、複數、超域、錯尺寸與超出縱向限制的輸入明確拒絕，不作隱含裁切。

## 6. Experiment 1 結果與判讀

圖表均取自正式獨立重跑 `20261117T160612199Z_58c6a8a6`，角度軸使用 deg 並已標註，內部計算使用 rad。

### 6.1 Experiment 1A：Pure Lateral Characteristics

目的為比較官方曲線、簡化 Pacejka 與小角 linear baseline，確認峰值、原點斜率及模型誤差。

![圖 1：純側偏與官方曲線誤差](../results/exp01_tire/20261117T160612199Z_58c6a8a6/figures/exp01a_pure_lateral.png)

灰線為官方原始曲線，藍線為簡化 Pacejka，橘色虛線為小角 linear 模型，紅點標示簡化模型峰值。下半圖顯示簡化模型與官方原始 Fy 的差。

| 指標 | 實際結果 |
| --- | ---: |
| 簡化純側向力峰值 | 4679.987459 N |
| 正向峰值側滑角 | 0.08730165424 rad，5.00201633 deg |
| 簡化原點斜率 | 98650.960267 N/rad |
| 官方原點斜率 | 98892.655028 N/rad |
| 斜率相對差 | -0.244401% |
| 原始曲線 RMSE | 130.288461 N |
| 原始曲線最大絕對誤差 | 204.915049 N |
| 800 個保留點 RMSE | 130.291864 N |
| 小角 linear 最大差 / (C_alpha*0.01) | 0.342691% |

結果支持本工況下的四係數近似及原點附近線性基準。峰值約 5 deg 是此單輪模型的特性，整車甩尾的 beta、轉向角與速度需由後續車輛平衡分析決定。

### 6.2 Experiment 1B：Combined-Slip Characteristics

目的為確認同一 alpha 下，縱向使用率增加時，模型保留的側向力如何減少。

![圖 2：指定縱向使用率下的側向力](../results/exp01_tire/20261117T160612199Z_58c6a8a6/figures/exp01b_combined_slip.png)

| 縱向使用率 abs(Fx)/q | 側向縮放 sqrt(1-u²) |
| ---: | ---: |
| 0 | 1 |
| 0.25 | 0.968246 |
| 0.5 | 0.866025 |
| 0.75 | 0.661438 |
| 0.9 | 0.435890 |
| 1 | 0 |

Fx=0 時與純側偏一致，正負 Fx 的縮放相同。此圖驗證的是所採摩擦圓公式的行為；其物理耦合精度仍需官方完整 combined-slip 對照或量測資料支持。

### 6.3 Experiment 1C：Friction Circle Validation

目的為檢查正負 alpha 與正負 Fx 的有效輸出是否遵守宣告的力界線。

![圖 3：摩擦圓與有效力樣本](../results/exp01_tire/20261117T160612199Z_58c6a8a6/figures/exp01c_friction_circle.png)

黑色虛線為半徑 q=4679.987459 N 的力圓，彩色點代表各側滑角與縱向使用率的計算輸出。掃描 301 個角度與 121 個使用率，共 36421 組樣本，最大 Fx²+Fy²-q² 為 0 N²，雙精度容差為 6.22500312e-7 N²。

此項結果驗證力界線與程式實作的一致性。實際輪胎是否符合等向圓形界線，屬於模型假設的後續對照問題。

## 7. 自動驗證、判準與重現性

兩個正式 runs 各執行 14 項自動測試，全部通過，0 failed、0 incomplete。涵蓋零點、奇對稱、正負號、三個差分步長的原點斜率、小角 linear、連續性、摩擦邊界、Fx=0、使用率單調、正負 Fx、有限實數、尺寸、非法參數、零與不支援載重，以及峰值與網格收斂。

另有 14 項實驗指標全部通過。部分主要判準與結果如下，其餘定義與單位保存於 metrics.json。

| 檢查 | 事前判準 | 實際結果 |
| --- | ---: | ---: |
| 原始及保留點 RMSE | <=0.04 Fz，即 172 N | 130.288461 / 130.291864 N |
| 最大絕對誤差 | <=0.06 Fz，即 258 N | 204.915049 N |
| 近零斜率相對誤差幅值 | <=1% | 0.244401% |
| 加密官方曲線後 RMSE 變化 | <=0.5 N | 0.001700790 N |
| 加密後最大誤差變化 | <=0.5 N | 0.000836513 N |
| 官方差分斜率加密相對差 | <=1e-6 | 3.190137e-11 |
| 重擬合係數最大縮放差 | <=1e-5 | 0 |

4% Fz RMS 與 6% Fz 最大誤差是 S1 執行者選定的研究近似預算，等待人工接受。設定前已知歷史擬合結果，因此本次驗證具歷史結果資訊，不能解讀為盲測。詳細判準與理由見 [驗證協定](s1_validation_protocol.md)。

| 正式 run | 執行方式 | 結果 |
| --- | --- | --- |
| 20261117T160530638Z_1d6ba464 | 全新 MATLAB 工作階段，由 /tmp 開始 | 14 tests / 14 metrics 通過 |
| 20261117T160612199Z_58c6a8a6 | 另一全新 MATLAB 工作階段，由專案目錄開始 | 同上，重現性比較通過 |

兩次的 14 項指標、7 組數值陣列、官方與加密曲線差均為零，設定及執行原始碼快照一致。Run ID 使用 UTC，對應臺灣時間 2026-11-18。精確比較定義見 [重現性紀錄](../results/exp01_tire/20261117T160612199Z_58c6a8a6/reproducibility.json)。

## 8. 已交付的程式與研究證據

| 類別 | 檔案與用途 |
| --- | --- |
| 物理參數 | config/tire_parameters.m、config/parameter_registry.csv |
| 數值判準 | config/exp01_settings.m、docs/s1_validation_protocol.md |
| 輪胎函數 | models/linear_tire.m、models/pacejka_lateral.m、models/combined_slip.m |
| 官方來源及擬合 | experiments/exp01_tire/official_lateral_reference.m、fit_official_lateral.m |
| 實驗入口 | experiments/exp01_tire/run_exp01.m |
| 繪圖及證據工具 | plot_exp01.m、file_sha256.m、compare_exp01_runs.m，均位於 exp01_tire |
| 自動測試 | tests/test_tire_model.m |
| 研究紀錄 | model_specification、references、vehicle_parameter_sources、s1_intake_review、s1_validation_summary、progress、handoff、decisions 與 logs |

每個 run 保存 config.json、metadata.json、metrics.json、tests.csv、summary.md、source_manifest.json、results.mat、figures 及執行原始碼快照。Metadata 記錄實際 MATLAB / 套件版本、執行命令、開始與結束、終止狀態、Git revision / dirty 狀態，以及 MAT / 圖表 SHA-256。

正式實驗執行時，Git revision 為 S0 commit 且 dirty=true，執行版本由 snapshot 保存。S1 交付 commit 為本報告首頁所列 e0b6969。Git 格式檢查後僅去除 plot_exp01.m 檔尾多餘空行，執行快照維持原樣。MAT、PNG 與可重建快照保留於本機 results，依既定規則忽略；重要文字證據及原始程式已納入提交。

### 8.1 重現指令

```bash
cd /data/autonomous-drifting
timeout --signal=TERM --kill-after=5s 120s /usr/local/MATLAB/R2026a/bin/matlab -batch "addpath('/data/autonomous-drifting/experiments/exp01_tire'); run_exp01"
```

每次執行建立新 run 目錄，入口由自身位置解析專案根目錄，使用明確設定，退出時復原 MATLAB path。本機正式 runs 使用已核准的沙箱外 CLI。純靜態掃描及固定最佳化初值均為確定性，random_seed 以 null 記錄。

原始證據可查閱 [設定](../results/exp01_tire/20261117T160612199Z_58c6a8a6/config.json)、[Metadata](../results/exp01_tire/20261117T160612199Z_58c6a8a6/metadata.json)、[指標](../results/exp01_tire/20261117T160612199Z_58c6a8a6/metrics.json)、[測試表](../results/exp01_tire/20261117T160612199Z_58c6a8a6/tests.csv) 及 [MAT 結果](../results/exp01_tire/20261117T160612199Z_58c6a8a6/results.mat)。

## 9. 對後續車輛模型與 NMPC 的用途

S1 的主要程式交付，是可呼叫的輪胎力函數及參數。後續非線性車輛模型規劃依下列關係計算：

```text
車輛狀態與控制輸入 delta、Fx_r
    → 各輪胎的接地速度與側滑角
    → 單輪 Fx、Fz 與輪胎力函數
    → 各輪胎 Fy
    → 單輪至車軸合成、輪胎至車體座標旋轉
    → 車體力與力矩
    → 下一步車輛狀態
```

非線性 Plant 使用該關係評估車輛運動。Linear MPC / LQR 規劃由設計平衡點附近的車輛與輪胎關係取得局部線性模型。若 NMPC 選用本輪胎模組，其非線性預測函數會在各預測步計算輪胎力，再預測後續狀態。

目前已建立的是輪胎力模組，車體方程整合、平衡點、控制器與 NMPC 預測實作仍待後續階段。4300 N 的固定單輪參數需先與目標車輛的各輪載重對照，再決定能否直接沿用。

## 10. S1 尚待確認的內容與後續分析

S1 的模型、三類實驗、14 項自動測試與 14 項數值指標已完成。剩下的工作，是審閱這些結果是否足以作為下一階段的研究基礎，並決定是否補做分析。下列項目分別說明驗收時要確認什麼，以及後續階段何時需要新的分析。

### 10.1 S1 驗收仍要確認什麼

| 要確認的事項 | 目前已有的證據 | 尚待決定的內容 |
| --- | --- | --- |
| 簡化模型的誤差是否可接受 | RMSE 約 130.29 N、最大誤差約 204.92 N，符合事前設定的 172 / 258 N 門檻 | 是否接受此研究近似預算，以及無偏移公式對官方零角度偏置的差異 |
| 是否接受固定單輪工況 | Fz=4300 N、Vx=27.78 m/s、零外傾、alpha 在±0.3239 rad 內已完成驗證 | 是否將這組固定工況採為 S1 基準，並明確保留其他載重與工況的適用性問題 |
| 是否接受簡化 combined-slip 假設 | 已驗證公式的使用率單調性、正負 Fx、零載重、超限拒絕及摩擦圓界線 | 是否接受 mu_eff=D/Fz 及縱橫向等向性，或要求先與官方完整 combined-slip 作進一步對照 |
| 如何處理 IP 單位說明的歧義 | 本次 MF52 在 262 與 262000 兩種 API 輸入下，Fy 差為 0 N | 是否接受此次曲線的數值證據及明列假設；壓力敏感模型的物理單位仍需另查 |

依現行 S1 計畫，必要數值檢查已執行並通過。這四項是對近似誤差、使用條件與假設的人工審閱。若審閱者認為現有證據不足，再具體指定補做的分析與判準。

### 10.2 建議補強的輪胎分析

以下三項可以讓輪胎模組的使用依據更完整，目前均未執行，也尚未列為新增的 S1 硬性驗收要求。

| 建議分析 | 希望回答的問題 | 可交付的結果 |
| --- | --- | --- |
| 分區比較側向力誤差 | 全域 RMSE 是否掩蓋峰值附近或峰值後的局部誤差？ | 小角度、峰值附近、峰值後各區的 RMSE、最大誤差與斜率比較，保留官方原始偏置 |
| 對照官方完整 combined-slip | 簡化摩擦圓與官方模型的縱橫向力耦合差多少？ | 固定相同工況，掃描官方 alpha / kappa，保留其 Fx / Fy，再對可用的 Fx 比較簡化 Fy，記錄誤差與有效覆蓋範圍 |
| 比較輪胎力導數 | 後續線性化與 NMPC 需要的局部力變化，是否被簡化模型保留？ | dFy/dalpha 及 dFy/dFx 曲線、差分步長比較、峰值與摩擦邊界附近的數值特性 |

官方模型若產生超過本簡化模型力界線的 Fx，應記錄為超域並報告比例。比較時保留這些差異，避免以裁切或刪除樣本改變結論。若需要在特定甩尾平衡點附近評估誤差，則要等 S2 車輛模型與 S3 候選平衡點建立後，才能選定實際工作區域。

### 10.3 後續階段需要完成什麼

| 時機 | 所需工作 | 為什麼需要 |
| --- | --- | --- |
| S2 開始前及模型建立時 | 確認車型、m、Iz、lf、lr、g、前後輪載重、單輪至車軸的合成與力的分配 | 目前只驗證 4300 N 單輪工況，需要知道它是否適合目標車輛 |
| S2 輪胎參數選擇時 | 若前後單輪載重與 4300 N 不同，取得相應官方曲線，再選定或擬合適用參數 | 固定載重的係數不能直接視為其他載重下也有效 |
| S3 平衡點分析時 | 檢查候選甩尾區域的輪胎力、峰值前後分支與斜率誤差 | 判斷簡化模型是否明顯改變平衡位置及局部穩定性 |
| NMPC 預測模型實作前 | 檢查 Jacobian、摩擦邊界附近的數值條件，以及最佳化試算點如何處理超域輸入 | 連續且有限的力值，仍可能有難以處理的邊界導數 |
| 控制器比較前 | 依有來源的參數範圍，或明列的情境假設做敏感度分析 | 評估輪胎近似及參數不確定性對控制結論的影響 |
| 擴大使用工況前 | 取得速度、外傾、摩擦或胎壓變化的資料與有效域 | 將目前固定工況的結論推廣到其他條件時，需要新的證據 |

以上依對應階段授權後執行。S1 通過驗收後，仍需明確授權才開始 S2。

### 10.4 NMPC 為什麼需要另外檢查邊界導數

對固定 q>0、abs(u)<1 的目前 combined-slip 公式，在可微區域有：

\[
\frac{\partial F_y}{\partial F_x}
=-\frac{F_{y0}\,u}{q\sqrt{1-u^2}}.
\]

當 abs(u)趨近 1 且 Fy0 非零時，該偏導數幅值會增大。S1 已測試邊界力值、連續性與力限制；依賴導數的 NMPC 求解器，還需要評估邊界附近的數值條件及中間試算點。是否調整操作範圍或採其他邊界處理，須在該階段分析並記錄數學及物理影響。

這個式子由現行公式解析推導。對應的 NMPC 求解試驗仍待後續執行，現有模型與限制保持原有定義。

## 11. 來源與證據索引

- 現行研究計畫與階段關卡。[Research Plan](research_plan.md)
- 參數來源、公開邊界、IP 文件歧義與既有狀態歷史。[Vehicle Parameter Sources](vehicle_parameter_sources.md)
- 符號、函數介面、候選車體方程與待核定參數。[Model Specification](model_specification.md)
- 實際 run、數值指標與 A–G 驗收對照。[S1 Validation Summary](s1_validation_summary.md)
- 事前門檻及執行者選擇的依據。[S1 Validation Protocol](s1_validation_protocol.md)
- 官方模型建立與隱藏係數限制，定位 Input Arguments / Output Arguments。[MathWorks tireModel.builtin](https://www.mathworks.com/help/vdynblks/ug/tiremodel.builtin.html)
- 官方模型計算流程與範例工況，定位 Examples。[MathWorks tireModel.compute](https://www.mathworks.com/help/vdynblks/ug/tiremodel.compute.html)
- 公開輪胎 channel 定義，定位 CoordinateSystem / alpha / Fy / IP。[MathWorks tireData Properties](https://www.mathworks.com/help/vdynblks/ug/tiredata-properties.html)

官方網頁先前查閱時標示 R2026b，實際數值證據來自上列本機 R2026a 執行紀錄。本次報告整理未重新啟動 MATLAB，所列測試與指標均引用已保存的正式 S1 結果。S1 狀態維持等待人工驗收。
