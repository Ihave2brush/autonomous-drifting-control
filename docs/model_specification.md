# 車輛模型與控制輸入

[非線性單軌模型](../models/vehicle_dynamics.m)以車體縱向速度、橫向速度與偏航角速度描述平面運動。車體座標以向前為 x 正向、向左為 y 正向。控制輸入為前輪轉角與後軸縱向驅動力，內部角度使用 rad，力使用 N。

## 受力與運動方程

[輪胎模型](../models/vehicle_tire_axle.m)使用前後軸各自靜載荷下的側向力擬合。前軸無縱向驅動力，前輪側向力依轉向角轉換至車體座標。後軸以摩擦圓限制縱橫向合力。下式的 Fx_r 表示限幅後的實際縱向力。

以已合成的軸力，忽略空阻 / 滾阻時：

```text
m*(dvx/dt-r*vy) = Fx_f_body + Fx_r
m*(dvy/dt+r*vx) = Fy_f_body + Fy_r
Iz*dr/dt = lf*Fy_f_body - lr*Fy_r
dX/dt = vx*cos(psi)-vy*sin(psi)
dY/dt = vx*sin(psi)+vy*cos(psi)
dpsi/dt = r
```

軸載荷固定，未模擬動態載重轉移、獨立輪速或縱向滑移率。輪胎曲線在官方角度範圍外採解析延伸，超域結果僅作模擬比較。參數與適用限制見[整車設定](../config/vehicle_params.json)。

## 定圓甩尾

穩態時車體速度與偏航角速度保持固定，質心沿圓形路徑運動。以質心速率 V 和目標半徑 R 計算目標偏航角速度，逆時針為 V/R。控制器使用車體三個狀態及徑向、行進方向兩項誤差。標稱甩尾平衡點的車身動力學線性化同時有正負實部特徵值，具有鞍點不穩定性。詳見[平衡點分析](../config/equilibrium_spec.json)。

## 單輪模型驗證

Exp 1 固定單輪載重，用於驗證側向力、符號與摩擦限制。整車評測另外在前後軸對應的載重下擬合，不將單輪基準係數直接外推。見[輪胎來源](vehicle_parameter_sources.md)與[數值驗證規格](s1_validation_protocol.md)。
