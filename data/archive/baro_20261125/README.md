# LPC2623 原始测量归档

本目录保存 2026-11-25 的三份 LPC2623 原始测量记录。记录为 v5 格式，1 Hz，共 90 个槽位；每份有 89 个有效气压样本，缺 1 个槽位，缺样保留为空档。文件均为 4096 字节，已通过 SHA256 和 v5 CRC 校验。

| 文件 | 用途 | 字节 | SHA256 |
|---|---|---:|---|
| `LPC2623_run1.bin` | 与 CUAV 同场：地面 → 桌面 → 地面 | 4096 | `77EC208156B4421B0167CFE17455BB3E1A3D0405C9A84A45F84A10264496A740` |
| `LPC2623_run2.bin` | LPC2623 单独复测，本轮主回放 | 4096 | `F97E78562889BCD4F8B31A0378F7D0F7101038479F0AAF1521BE77EE5D283FCD` |
| `LPC2623_static_check.bin` | 全程平放，静置漂移检查 | 4096 | `C5B247E3B629D40FDAC371E49D4AA36EF1461DEFBB7EA58B2FFB64C02432EDB5` |

桌面比地面高 73.5 cm。

## 时间轴

三份记录头中的 `start_ms` 均为 5249 ms。回放使用：

```text
boot_ms = start_ms + session_ms
```

保留原始 `session_ms` 和缺样空档。

run2 上电时间窗：

```text
10–22 s   起始地面静置
30–45 s   桌面
75–90 s   回地静置
```

## run2 实际结果

只统计 `BaroAltitude.valid=1` 的输出：

| 段 | 有效样本 | 均值 |
|---|---:|---:|
| 10–22 s 起始地面 | 9 | +28.4 mm |
| 30–45 s 桌面 | 15 | -680.8 mm |
| 75–90 s 回地 | 15 | +18.2 mm |

分开计算：

```text
起始地面零点偏差：+28.4 mm
桌面相对起始地面：-680.8 - 28.4 = -709.2 mm
与 -735 mm 实测差：25.8 mm
回地相对起始地面：+18.2 - 28.4 = -10.2 mm
回地窗口峰峰值：349 mm
```

动作时刻只有约 1 s 的记录粒度，以上只是窗口统计，不能作为精确响应延迟。

## run1 与 static_check

按实际曲线选稳定窗口，避开回地过渡：

```text
run1：起始地面 10–20 s，桌面 40–47 s，回地 80–90 s
static_check：早段 10–20 s，中段 40–50 s，晚段 80–90 s
```

结果：

```text
run1：起始地面 +50.0 mm，桌面 -817.4 mm，回地 +615.7 mm
static_check：早段 -1.4 mm，中段 +242.5 mm，晚段 +302.1 mm
static_check 晚段 - 早段漂移：+303.5 mm
```

run1 不是标准换高实验，桌面段按实际平台曲线选取；static_check 全程平放，漂移按晚段均值减早段均值计算。以上不用于反推高度系数。

'## 回放命令

从仓库根目录运行：

```powershell
gcc -std=c99 -O2 -DFLIGHT_HOST_TEST=1 `
  -DCLOCK_SYS_CLOCK_HZ=24000000 `
  -I telink_b85m_platform_src1015\common `
  -I telink_b85m_platform_src1015\demo\vendor\Robin_24G_Car\flight `
  -I telink_b85m_platform_src1015\demo\vendor\Robin_24G_Car\flight\estimation `
  -I telink_b85m_platform_src1015\demo\vendor\Robin_24G_Car\flight\measurement `
  tools\regression\replay_baro_altitude.c `
  telink_b85m_platform_src1015\demo\vendor\Robin_24G_Car\flight\estimation\BaroAltitude.c `
  -o E:\tmp\replay_baro_alt.exe
```

```powershell
E:\tmp\replay_baro_alt.exe data\archive\baro_20261125\LPC2623_run2.bin
```

程序直接从 v5 记录头读取 `start_ms`，输出 `boot_ms,session_ms,hb_mm,valid,zero_ready`。

## 换算

第一版只做近地面线性换算：

```text
1 个 0.1 Pa ≈ 8.5 mm
高度升高 → 气压降低 → hb 为负
整数 85/10 换算，最近毫米四舍五入
```

不使用 73.5 cm 实测值反推系数。
