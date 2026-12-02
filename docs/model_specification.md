# 模型規格 — S1 輪胎驗證與後續車體草案

狀態：2026-11-18 S1 的 linear / pure lateral / combined-slip 已實作並通過數值驗證，等待人工驗收。車體與控制方程仍是未實作草案，車體參數 Pending。輪胎來源及證據見 vehicle_parameter_sources.md 與 s1_validation_summary.md。現行規範以本文件與下列 S1 核定工況為準。

## 狀態、輸入與座標

| 符號 | 定義 | 單位 / 狀態 |
| --- | --- | --- |
| vx, vy, r | 車體質心縱 / 橫速度及 yaw rate，動態狀態 | m/s, m/s, rad/s |
| X, Y, psi | 全域位置與航向，另加運動學狀態，不增加動態自由度 | m, m, rad |
| beta | atan2(vy,vx)，質心速度相對車體方向 | rad，僅前進有效域 |
| V | sqrt(vx²+vy²)，質心速率 | m/s |
| delta | 前輪相對車體左轉角，控制輸入 | rad |
| Fx_r | 後軸總縱向力，控制輸入；正值驅動 | N；煞車是否允許及下界 Pending |
| Fx_t, Fy_t, Fz_t | 單輪輪胎座標縱、橫力及非負法向載重幅值 | N |
| alpha_f, alpha_r | 輪胎指向相對接地速度的角差 | rad |
| m, Iz, lf, lr | 質量、yaw 慣量、質心至前 / 後軸距 | kg, kg m², m, m；Pending |

右手車體座標：x 前、y 左、z 上；psi / r / delta 逆時針正。全域 X,Y 在平面內，psi 自 +X 轉向車體 +x。輪胎座標 x 沿輪向、y 向左、z 上。力皆為路面作用於車輛的力，與來源 ISO / SAE 符號需明確核對。內部 SI / rad；圖用 deg 時標註。

在 vx>0 的已核定有效域，規劃：

```text
vxf_t = vx*cos(delta) + (vy+lf*r)*sin(delta)
vyf_t = -vx*sin(delta) + (vy+lf*r)*cos(delta)
alpha_f = -atan2(vyf_t,vxf_t)
alpha_r = -atan2(vy-lr*r,vx)
[Fx_f_body; Fy_f_body] = [cos(delta),-sin(delta);sin(delta),cos(delta)]*[Fx_f;Fy_f]
```

前軸 Fx_f=0 為第一版候選簡化，不代表無驅動扭矩時真實 Fx 必為零。正 alpha 預期正 Fy。低速界線、輪胎局部前進域、倒車排除及超域處置 Pending；不得用未記錄 epsilon 偷改動態。

## 輪胎公式候選

無偏移 simplified lateral Pacejka：

```text
z = B*alpha
Fy0 = D*sin(C*atan(z-E*(z-atan(z))))
C_alpha = B*C*D
Fy_linear = C_alpha*alpha
```

B [rad^-1]、C / E [1]、D [N]、C_alpha [N/rad]。四係數 law 不等於完整 MF5.2 / MF6.2；確切來源、版本、擬合與偏移取捨 Pending。完整模型的原始零力偏移不得默默抹除後稱精確重現。

簡化等向摩擦圓候選（單輪）：

```text
q = mu*Fz
Fy = Fy0*sqrt(max(0,1-(Fx/q)^2)), |Fx|<=q, Fz>0
```

需先驗證 abs(Fy0)<=q，才能保證圓內。max 僅處理邊界浮點誤差，不用來掩蓋超限需求。Fx 為力輸入，不由 kappa 或輪速計算。mu 是等效 force-envelope 參數，其縱橫向等同性、D / Fz 的可用性與縮放方式皆 Pending；不是把 LMUY 直接當 mu。Fz=0 時僅接受 Fx=0 並回零力為候選處理方式；負載重與超限應明確拒絕或由有紀錄的致動器處理，選型須 S1 核定。

## 單輪至車軸

官方資料通常為單輪。候選固定左右均分載重：每輪 Fz_axle/2、後輪各 Fx_r/2，各自計算後相加。不得把單輪 D 原封套於兩倍載重，也不得默認乘二符合不同載重曲線。前後輪型、均分假設與各軸工作載重 Pending。若只有單一載重資料，先限定單輪驗證，不能直接宣稱完成整車 Plant。

## 3-DOF 方程候選

以已合成的軸力，忽略空阻 / 滾阻時：

```text
m*(dvx/dt-r*vy) = Fx_f_body + Fx_r
m*(dvy/dt+r*vx) = Fy_f_body + Fy_r
Iz*dr/dt = lf*Fy_f_body - lr*Fy_r
dX/dt = vx*cos(psi)-vy*sin(psi)
dY/dt = vx*sin(psi)+vy*cos(psi)
dpsi/dt = r
```

若採水平固定靜態軸載，候選 `Fzf=m*g*lr/(lf+lr)`、`Fzr=m*g*lf/(lf+lr)`，皆為 N；採用前確認參數來源與假設，不加入未驗證轉移。無獨立輪速狀態、kappa、扭矩輸入或 actuator dynamics；Fx_r 可達性尚未驗證。

## 固定半徑平衡

車體平衡為 dvx=dvy=dr=0，beta 不變時質心速度方向角為 psi+beta，方向轉率為 r，因此有號曲率 `r/V`；指定方向的半徑約束 `r=s*V/R`，s=±1。不得在大側滑下以 vx 代 V。全域 X,Y,psi 仍隨時間變化。R、方向、設計速度、甩尾判定 beta 門檻與求解容差 Pending。

## 假設、參數來源與未決清單

確定範圍：後驅乘用車、3-DOF、delta / Fx_r、無完整輪速動態。候選假設：平路、固定軸載、零外傾、理想量測、無阻力、左右均分。待確認參數見 [CSV](../config/parameter_registry.csv)：空值是 Pending，不是零。Bx/Cx/Dx/Ex、Re 為歷史預留，本版不要求；不可因此擴大 S1。

尚需確認車型、m/Iz/lf/lr/g、輪胎 / MF 版本與側向係數、mu、載重 / 胎壓 / 速度 / 外傾域、R、控制限制、低速終止、致動器可達性、數值容差。每筆來源記頁碼 / 表格或 HTML 節名 / 資料列、版本、取得日期、工況、單輪 / 軸、假設及證據類型；推導值附公式與上游參數。未選定的參數不填猜測值。


## S1 採用設定與數值驗證

本次 S1 明確採用上列無偏移 Pacejka、C_alpha=BCD 的 linear baseline 及等向摩擦圓，公式保持原規格。參數置於 config/tire_parameters.m，數值設定置於 config/exp01_settings.m。各模型函數只用 base MATLAB，官方參考取得另需 Vehicle Dynamics Blockset / Extended Tire Features 26.1.3。

輪胎 x 前 / y 左 / z 上，alpha=-atan2(vy_tire,vx_tire) [rad]，正 alpha 對正 Fy [N]。官方 ISO 的 alpha 反號後取樣，Fy 不反號。此轉換只涉及本次單輪資料座標，尚未實作車體旋轉。

B=14.398373969811502 rad^-1、C=1.4640070848760274、D=4679.9874585951775 N、E=-1.6270929866324009，均為官方 MF52 側向原始曲線的四係數擬合。C_alpha=98650.96026738915 N/rad，mu_eff=D/4300=1.0883691764174832。D 已是力，無額外 mu*Fz 縮放。

工況限定單輪 Fz=4300 N、Vx=27.78 m/s、gamma=0、API IP=262000（按官方 compute 的 Pa 量級慣例供應）。MF52 兩種 Pa/kPa 量級輸入的 Fy 差為零，文件歧義與假設明列來源表。純側偏 / combined slip 的 alpha 域為 ±0.3239 rad，linear 僅 ±0.01 rad。原始公開 ISO alpha 範圍 [-0.3265,0.3239] rad，公開載重 [100,6537] N；本次簡化模型不外推到其他正載重。

函數介面如下，省略 Fz 時取 p.Fz。

```matlab
Fy0 = pacejka_lateral(alpha,p,Fz);
FyLinear = linear_tire(alpha,p,Fz);
Fy = combined_slip(alpha,Fx,p,Fz);
```

alpha 為非空有限實數 double 陣列，Fx 為 scalar 或與 alpha 完全同尺寸；Fz 為非負 scalar，僅接受 0 或 4300 N。零載重回零力且僅容許 Fx=0；負載重、超域、NaN、Inf、複數、空輸入、錯尺寸及 abs(Fx)>mu*Fz 明確拒絕。D 超過 mu*Fz 的不一致設定亦拒絕，不隱含裁切。mu>0，B>0、0<C<2、D>=0、E<=1，這些是此函數的參數限制。

mu_eff 是擬合側向峰值 / Fz，摩擦圓的縱橫等向性為本次明列假設。外部指定 Fx 是單輪輪胎座標力；沒有輪速或 kappa 動態。與官方完整 combined-slip 的誤差尚未校準。

官方零角度約 -204.541 N，簡化 law 為零；保留偏移對照，原始 / 保留點 RMSE 約130.29 N，符合事前研究近似預算。無偏移奇對稱性僅是簡化模型性質，不能套用到原始 MF52 曲線。每次正式 run 的 14 tests、14 metrics 與兩次工作階段重現性均通過，詳見 s1_validation_summary.md。

S1 固定域與模型限制已具體化，以上章節中車體、軸力、低速及平衡 Pending 仍留待 S2 / S3。S1 驗收不自動核定車軸使用不同載重的參數。
