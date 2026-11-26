# 两状态垂直高度互补滤波回放

输入：

```text
data\logs\azhb_20261126_130906.csv
```

原 CSV 保留不变；`AZ.value` 为 mm/s²，`HB.value` 为 mm，回放入口换算为 m/s² 和 m。时间间隔由原始 24 MHz tick 计算，32 位回绕由回放入口处理。

## 实现

```text
flight\estimation\VerticalFilter.c
flight\estimation\VerticalFilter.h
```

- 状态：`h_q16`（Q16 m）、`vz_q16`（Q16 m/s）；
- AZ 预测：`h += vz*dt + 0.5*az*dt²`，`vz += az*dt`；
- HB 修正：`h += Kh*e`，`vz += Kv*e`；
- `Kh = 0.5`，`Kv = 0.5 s^-1`，均用 Q16 表示；
- 每段积分和修正保留余数，避免 5 ms 小增量被取整丢弃；
- 超过 100 ms 的 AZ 间隔暂停惯性积分并置 `gap`；
- HB 序号重复只修正一次。

## 回放

```powershell
python "E:\泡沫纸飞机\code\tools\regression\replay_vertical_filter.py" "E:\泡沫纸飞机\code\data\logs\azhb_20261126_130906.csv"
```

输出：

```text
data\logs\azhb_filter_compare.csv
```

每行包含：

```text
t_s,az_mps2,hb_m,h_A_m,vz_A_mps,h_B_m,vz_B_mps,valid_A,valid_B,kind,seq
```

## 实测回放结果

```text
bias_mps2 = -0.090506
start_rel_s = 24.882
h0_m = -0.858994
```

窗口绝对均值：

```text
ground  46–53 s: hb=-0.759  hA=-0.814  hB=-0.723
desktop 57–68 s: hb=-1.566  hA=-1.681  hB=-1.592
return  75–90 s: hb=-0.821  hA=-0.901  hB=-0.812
```

相对各自地面：

```text
desktop: hb=-0.807  hA=-0.867  hB=-0.868
return : hb=-0.062  hA=-0.087  hB=-0.089
```

原始 hb 与预期参考一致；A/B 的 h 差异很小，去偏主要改变 vz 的静态行为。

vz 统计：

```text
ground: A mean=-0.0492 pp=0.3646; B mean=+0.0440 pp=0.2994
desktop: A mean=-0.0977 pp=0.3379; B mean=-0.0067 pp=0.2522
return : A mean=-0.0719 pp=0.2909; B mean=+0.0193 pp=0.2066
```

静止段 vz 没有稳定回到零；B 在桌面和回地窗口更接近零，但地面窗口仍有偏置。结论是当前增益和 1 Hz 气压修正不足以把静止 vz 收敛到零，不应把 vz 直接用于控制。

## 回归

```powershell
powershell -ExecutionPolicy Bypass -File tools\regression\run_key_regression.ps1
```

覆盖静止、升降正负号、重复 HB、长间隔、tick 回绕。
