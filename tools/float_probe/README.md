# TC32 FloatProbe 与 SoftFloat 运行库

本目录提供单精度软浮点运行库和无桨 FloatProbe 验收镜像。

## 上游固定版本

- 项目：Berkeley SoftFloat Release 3e
- 仓库：`https://github.com/ucb-bar/berkeley-softfloat-3`
- 提交：`07ebd29db0cfb55723a79fbbffe99103ef38e305`
- 许可证：`softfloat3/COPYING.txt`，保留原版权和许可声明。

只使用 f32 路径；应用层仍然正常写 `float`。

## 运行库

`softfloat3/` 包含：

- f32 加减乘除、比较、平方根、整数互转；
- 移位、舍入、NaN 传播、前导零辅助函数；
- `SoftFloatGcc.c`：GCC TC32 的 `__addsf3` 等符号适配；
- `SoftFloat64.c`：`__udivdi3` / `__umoddi3` 的 32 位半字实现。

`platform.h` 固定：

```text
LITTLEENDIAN 1
SOFTFLOAT_FAST_INT64 0
SOFTFLOAT_FAST_DIV64TO32 0
```

'## 镜像复跑命令

```powershell
powershell -ExecutionPolicy Bypass -File tools\float_probe\build_acceptance.ps1
```

脚本从 `Robin_24G_Car_Flash` 复制临时工程到 `Robin_24G_Car_FloatProbeBuild`，编译 SoftFloat、打包 `libsoftfloat.a`、生成验收镜像到：

```text
E:\tmp\float_probe_build\Robin_24G_Car_float_probe_acceptance.bin
```

临时工程和产物都在临时目录，构建后删除 `Robin_24G_Car_FloatProbeBuild`。

## 主机测试命令'

仓库实际提供：

```text
tools\float_probe\SoftFloatTest.c
tools\float_probe\run_host_test.ps1
```

直接运行：

```powershell
powershell -ExecutionPolicy Bypass -File tools\float_probe\run_host_test.ps1
```

脚本会：

1. 使用主机 GCC 编译同一份 SoftFloat f32 源码；
2. 编译 `SoftFloatTest.c`；
3. 运行测试并检查退出码。

结果：

```text
PASS SoftFloat f32 vectors
```

覆盖：

- 正负数加减乘除；
- 零除得到 Inf；
- `-1.75f -> -1`；
- `sqrt(9)=3`、`sqrt(2)` 位模式；
- int/uint 与 float 互转；
- NaN 比较和 unordered。

## 验收镜像

```text
firmware_delivery\diagnostics\Robin_24G_Car_float_probe_acceptance.bin
```

```text
30164 字节
SHA256 53A3D744DA3CAD9AF2453BA2FB16FBEB6F49F30A02CFD42007986B4AAF2028F2
烧录地址 0x4000
```

构建参数：

```text
-DC_FLIGHT_CONTROL_EN=1
-DC_FLIGHT_BARO_EN=0
-DC_FLOAT_PROBE=1
```

链接：

```text
libsoftfloat.a -ldriver_tc122x_flash
```

ELF 保留：

```text
FloatProbe_Init
FloatProbe_Run
FloatProbe_CtrlBegin
FloatProbe_CtrlEnd
g_float_probe
__addsf3
__mulsf3
__divsf3
__udivdi3
__umoddi3
sqrtf
```

## BDT 读取

RAM 诊断块：

```text
地址：0x841920
长度：168 字节（0xA8）
```

BDT Memory 面板填写：

```text
Address: 0x841920
Length:  0x000000A8
```

若使用的 BDT 命令行版本支持 `mem`，执行：

```text
mem 0x841920 0xA8
```

读取后先确认：

```text
magic == 0x464C4F54
```

## 字段布局

| 偏移 | 字段 | 说明 |
|---:|---|---|
| `+0x00` | `magic` | `0x464C4F54` |
| `+0x04` | `seq` | 探针执行次数 |
| `+0x08` | `add` | 实时 RC 输入加法 |
| `+0x0C` | `sub` | 实时 RC 输入减法 |
| `+0x10` | `mul` | 实时 RC 输入乘法 |
| `+0x14` | `div` | 实时 RC 输入除法 |
| `+0x18` | `cmp_lt` | 实时比较 `<` |
| `+0x1C` | `cmp_eq` | 实时比较 `==` |
| `+0x20` | `int_to_float` | 实时 int → float |
| `+0x24` | `float_to_int` | 实时 float → int |
| `+0x28` | `sqrt_in` | 实时模长平方 |
| `+0x2C` | `sqrt_out` | 实时平方根 |
| `+0x30` | `acc_x_mps2` | 当前 IMU X 轴 m/s² |
| `+0x34` | `gyro_x_rad_s` | 当前 IMU X 轴 rad/s |
| `+0x38` | `dt_s` | 无符号 tick 差 → s |
| `+0x3C` | `probe_count` | 探针累计次数 |
| `+0x40` | `probe_sum_ticks` | 探针累计 tick |
| `+0x44` | `probe_max_ticks` | 探针最大 tick |
| `+0x48` | `ctrl_max_ticks` | 控制拍入口到 PWM 写完最大 tick |
| `+0x4C` | `remain_min_ticks` | 写完 PWM 距下一拍最小余量 |
| `+0x50` | `missed_ticks` | 漏拍数 |
| `+0x54` | `ctrl_start` | 最近控制拍入口 tick |
| `+0x58` | `fixed_mask` | 固定测试通过位图，9 位 |
| `+0x5C` | `fixed_pass` | 全部固定测试通过为 1 |
| `+0x60` | `fixed_expected[0..7]` | 固定预期值，8 个 float |
| `+0x80` | `fixed_actual[0..7]` | 固定实际值，8 个 float |
| `+0xA0` | `fixed_int_expected` | `-1` |
| `+0xA4` | `fixed_int_actual` | 实际 float→int |

`fixed_mask` 位：

```text
bit0 add
bit1 sub
bit2 mul
bit3 div
bit4 cmp_lt
bit5 cmp_eq
bit6 sqrt
bit7 int_to_float
bit8 float_to_int
```

## 固定测试输入与预期

探针内部的固定输入来自 volatile 变量，避免编译期常量折叠：

```text
a = 1.5f
b = 2.25f
c = -1.75f
d = 9.0f
i = -123
```

预期：

```text
add            3.75       0x40700000
sub           -0.75       0xBF400000
mul            3.375      0x40580000
div            0.6666667  0x3F2AAAAB
cmp_lt         1.0
cmp_eq         0.0
sqrt           3.0        0x40400000
int_to_float  -123.0      0xC2F60000
float_to_int  -1
```

板端期望：

```text
fixed_pass = 1
fixed_mask = 0x1FF
```

## 实时输入

`FloatProbe_Run` 仍然消费：

```text
in[0..3] = 运行时 rc.cmd
acc_mg   = 当前 IMU X 轴 mg
gyro_q10 = 当前 IMU X 轴 Q10
tick     = 当前 IMU 采样 tick
```

因此实时字段随遥控和姿态变化；固定字段用于数值验收。

## RAM 计时

- `probe_sum_ticks / probe_count`：探针平均耗时；
- `probe_max_ticks`：探针最大耗时；
- `ctrl_max_ticks`：控制拍入口到 PWM 写完最大耗时；
- `remain_min_ticks`：写完 PWM 距下一拍最小余量；
- `missed_ticks`：漏拍数。

换算：

```text
us = ticks / 24
```

这些是本次上电以来的累计/最大值；测试前断电重启。

## 台架步骤

1. 不装桨，烧录 `Robin_24G_Car_float_probe_acceptance.bin`。
2. BDT 读取 `0x841920`，长度 `0xA8`。
3. 确认 `magic=0x464C4F54`，`fixed_pass=1`、`fixed_mask=0x1FF`。
4. 用遥控器完成解锁、急停和失联。
5. 读取 `probe_*`、`ctrl_max_ticks`、`remain_min_ticks`、`missed_ticks`。
6. 确认 200 Hz 节拍仍有余量后，再迁移 IMU 校准和低通。
