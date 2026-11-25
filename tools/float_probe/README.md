# TC32 FloatProbe 与 SoftFloat 运行库

本目录提供单精度软浮点运行库和独立 FloatProbe 无桨诊断。

## 上游固定版本

- 项目：Berkeley SoftFloat Release 3e
- 仓库：`https://github.com/ucb-bar/berkeley-softfloat-3`
- 提交：`07ebd29db0cfb55723a79fbbffe99103ef38e305`
- 许可证：见 `softfloat3/COPYING.txt`，保留原版权和许可声明。

只使用 SoftFloat 的 f32 路径；应用层仍然正常写 `float`。

## 运行库组成

`softfloat3/` 包含：

- f32 加减乘除、比较、平方根、int/uint 与 f32 互转；
- SoftFloat 必需的移位、舍入、NaN 传播、前导零辅助；
- `SoftFloatGcc.c`：GCC TC32 需要的 `__addsf3`、`__subsf3`、
  `__mulsf3`、`__divsf3`、`__floatsisf`、`__floatunsisf`、
  `__fixsfsi`、`__ltsf2`、`__lesf2`、`__gtsf2`、`__gesf2`、
  `__eqsf2`、`__nesf2`、`__unordsf2` 和 `sqrtf`；
- `SoftFloat64.c`：TC32 缺失的 `__udivdi3` / `__umoddi3`，
  用 32 位半字实现，供 f32 除法间接使用。

`platform.h` 固定：

```text
LITTLEENDIAN 1
SOFTFLOAT_FAST_INT64 0
SOFTFLOAT_FAST_DIV64TO32 0
```

## 编译运行库

```powershell
$sf = 'tools\float_probe\softfloat3'
$obj = 'E:\tmp\sfobj'
$gcc = 'E:\Tools\TelinkIoTStudio\opt\tc32\bin\tc32-elf-gcc.exe'
$ar = 'E:\Tools\TelinkIoTStudio\opt\tc32\bin\tc32-elf-ar.exe'

# 以下文件全部用 tc32-elf-gcc 编译，再打包 libsoftfloat.a：
# softfloat_state.c f32_add.c f32_sub.c f32_mul.c f32_div.c
# f32_sqrt.c f32_eq.c f32_lt.c f32_le.c i32_to_f32.c ui32_to_f32.c
# f32_to_i32.c s_addMagsF32.c s_subMagsF32.c s_mulAddF32.c
# s_normSubnormalF32Sig.c s_normRoundPackToF32.c s_roundPackToF32.c
# s_shiftRightJam32.c s_roundToI32.c s_countLeadingZeros32.c
# s_countLeadingZeros64.c s_countLeadingZeros8.c s_shiftRightJam64.c
# s_shortShiftRightJam64.c s_approxRecipSqrt32_1.c
# s_approxRecipSqrt_1Ks.c s_commonNaNToF32UI.c s_propagateNaNF32UI.c
# softfloat_raiseFlags.c SoftFloat64.c SoftFloatGcc.c
```

编译参数：

```text
-std=gnu99 -O2 -fpack-struct
-I tools/float_probe/softfloat3
-I tools/float_probe/softfloat3/source
-I tools/float_probe/softfloat3/source/include
```

## 测试向量

主机用同一份 SoftFloat 源编译：

```powershell
python tools\float_probe\host_softfloat_test.py
```

结果：

```text
PASS SoftFloat f32 vectors
```

覆盖：

- 正负数加减乘除；
- 零除得到 Inf；
- `-1.75f -> -1` 截断；
- `sqrt(9)=3`、`sqrt(2)` 位模式；
- int/uint 与 float 互转；
- NaN 相等比较和 unordered 比较。

## FloatProbe 镜像

镜像：

```text
firmware_delivery\diagnostics\Robin_24G_Car_float_probe_softfloat3.bin
```

```text
29668 字节
SHA256 B9614B760C9878D2818D155056D244F9250AF6F505CDE2CB935CB59D43BA124F
烧录地址 0x4000
```

构建参数：

```text
-DC_FLIGHT_CONTROL_EN=1
-DC_FLIGHT_BARO_EN=0
-DC_FLOAT_PROBE=1
```

链接时加入：

```text
libsoftfloat.a -ldriver_tc122x_flash
```

最终 ELF 保留：

```text
FloatProbe_Init
FloatProbe_Run
g_float_probe
__addsf3
__mulsf3
__divsf3
__udivdi3
__umoddi3
sqrtf
```

## RAM 读数

`g_float_probe` 地址：

```text
0x8418E0
```

长度：60 字节。

| 偏移 | 字段 | 类型 |
|---:|---|---|
| `+0x00` | `magic` | `u32`，`0x464C4F54` |
| `+0x04` | `seq` | `u32` |
| `+0x08` | `add` | float |
| `+0x0C` | `sub` | float |
| `+0x10` | `mul` | float |
| `+0x14` | `div` | float |
| `+0x18` | `cmp_lt` | float |
| `+0x1C` | `cmp_eq` | float |
| `+0x20` | `int_to_float` | float |
| `+0x24` | `float_to_int` | `s32` |
| `+0x28` | `sqrt_in` | float |
| `+0x2C` | `sqrt_out` | float |
| `+0x30` | `acc_x_mps2` | float |
| `+0x34` | `gyro_x_rad_s` | float |
| `+0x38` | `dt_s` | float |

实际输入：

- `in[0..3]` 来自运行时 `rc.cmd`；
- `acc_mg`、`gyro_q10` 来自当前 IMU 样本；
- `tick` 来自 IMU 读取成功时刻，`dt_s` 用无符号差值。

## 预期值

主机向量：

```text
1.5 + 2.25       = 3.75       0x40700000
-1.5 - 2.25      = -3.75      0xC0700000
2.0 * -3.5       = -7.0       0xC0E00000
-7.0 / 2.0       = -3.5       0xC0600000
1.0 / 0.0        = +Inf       0x7F800000
sqrt(9)          = 3.0        0x40400000
sqrt(2)          = 1.4142135  0x3FB504F3
-123 int         = -123.0     0xC2F60000
4000000000 uint   = 4.0e9      0x4F6E6B28
-1.75 -> int     = -1
```

板端读取时先核对：

```text
magic == 0x464C4F54
seq 递增
```

然后按同一遥控/IMU 输入与上面公式核对。

## 计时方法

本镜像未内置 GPIO 计时，可在 `FloatProbe_Run` 前后加测试 GPIO 翻转，或用 `clock_time()` 读前后值：

```text
float_probe_ticks = t_after - t_before
us = ticks / 24
```

建议测最大和平均运行时间，并用 BDT 读取 RAM 结果；该探针只用于数值和软浮点耗时，不改变飞控。

## 间接依赖

- `__udivdi3`、`__umoddi3` 已由 `SoftFloat64.c` 提供；
- `nx` 不需要 64 位乘法、移位或比较的库符号；
- 最终 ELF 中 `PressSen_Lpc2623.o` 仍带有未被使用的 double 引用，相关段被 `--gc-sections` 丢弃，不属于 FloatProbe 路径。
