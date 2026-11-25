# LPC2623 原始测量归档

本目录保存 2026-11-25 的三份 LPC2623 原始测量记录。记录为 v5 格式，1 Hz，每份 89 个有效气压样本，均已通过 4096 字节、SHA256 和 v5 CRC 校验。

| 文件 | 用途 | 字节 | SHA256 |
|---|---|---:|---|
| `LPC2623_run1.bin` | 与 CUAV 同场：地面 → 桌面 → 地面 | 4096 | `77EC208156B4421B0167CFE17455BB3E1A3D0405C9A84A45F84A10264496A740` |
| `LPC2623_run2.bin` | LPC2623 单独复测，本轮主回放 | 4096 | `F97E78562889BCD4F8B31A0378F7D0F7101038479F0AAF1521BE77EE5D283FCD` |
| `LPC2623_static_check.bin` | 全程平放，静置漂移检查 | 4096 | `C5B247E3B629D40FDAC371E49D4AA36EF1461DEFBB7EA58B2FFB64C02432EDB5` |

桌面比地面高 73.5 cm。

## run2 时间窗

```text
10–22 s   起始地面静置
30–45 s   桌面
75–90 s   回地静置
```

动作时刻只有约 1 s 的记录粒度，响应延迟只按该粒度报告。

## 回放

```powershell
python tools\baro_bdt_export.py `
  --bin data\archive\baro_20261125\LPC2623_run2.bin `
  --out E:\tmp\baro_alt\run2.csv
```

C 模块回放程序见 `tools\regression\replay_baro_altitude.c`。

## 换算

第一版只做近地面线性换算：

```text
1 个 0.1 Pa ≈ 8.5 mm
高度升高 → 气压降低 → hb 为负
整数 85/10 换算，最近毫米四舍五入
```

不使用 73.5 cm 实测值反推系数。

## 本轮回放结果

run2：

```text
10–22 s 起始地面均值： +80.2 mm
30–45 s 桌面均值：   -719.3 mm
桌面相对 -735 mm：   +15.7 mm
75–90 s 回地均值：    +29.5 mm
回地窗口峰峰值：      324 mm
```

run1 回地均值约 `+569 mm`；static_check 末段漂移约 `+799 mm`，全程峰峰值约 `961 mm`。动作时刻按 1 s 记录粒度解释。