# TC32 float 运行时诊断

本目录记录单精度 float 在现行 TC32 工具链上的独立诊断结果。

## 源码

- `telink_b85m_platform_src1015/demo/vendor/Robin_24G_Car/FloatProbe.c`
- `telink_b85m_platform_src1015/demo/vendor/Robin_24G_Car/FloatProbe.h`

探针由 `FlightLoop_Process` 在 `C_FLOAT_PROBE=1` 时调用，输入取运行时遥控量和 IMU 样本，输出写入：

```text
volatile FloatProbeResult g_float_probe
```

`volatile` 操作数和全局结果避免常量折叠；链接时由正常入口引用，避免被裁掉。

## 探针字段

| 字段 | 运算 |
|---|---|
| `add` / `sub` / `mul` / `div` | float 四则运算 |
| `cmp_lt` / `cmp_eq` | float 比较 |
| `int_to_float` | int → float |
| `float_to_int` | float → int |
| `sqrt_in` / `sqrt_out` | 模长平方和及 `sqrtf` |
| `acc_x_mps2` | mg → m/s² |
| `gyro_x_rad_s` | Q10 → rad/s |
| `dt_s` | 无符号 tick 差 → s |

`g_float_probe.magic = 0x464C4F54`（`FLOT`）。

## 构建

以正常飞控工程为模板，复制一份工程并加入 `FloatProbe.c`：

```powershell
$src = 'telink_b85m_platform_src1015\project\tlsr_tc32\tc122x\Robin_24G_Car_Flash'
$dst = 'telink_b85m_platform_src1015\project\tlsr_tc32\tc122x\Robin_24G_Car_FloatProbe'
Copy-Item $src $dst -Recurse
```

在复制工程的 `vendor/Robin_24G_Car/subdir.mk`：

1. 把 `FloatProbe.c` 加入 `C_SRCS` 和 `OBJS`；
2. 为 `FloatProbe.c` 增加编译规则；
3. 给 `FlightLoop.c` 和 `FloatProbe.c` 编译命令加：

```text
-DC_FLOAT_PROBE=1
```

正常飞控参数保持：

```text
-DC_FLIGHT_CONTROL_EN=1
-DC_FLIGHT_BARO_EN=0
```

实际编译入口：

```powershell
mingw32-make clean
mingw32-make all
```

编译阶段通过：

```text
Building file: FloatProbe.c
Finished building: FloatProbe.c
```

## 链接结果

默认链接：

```text
tc32-elf-ld --gc-sections ... ./vendor/Robin_24G_Car/FloatProbe.o ...
```

失败：

```text
undefined reference to `__floatsisf'
undefined reference to `__addsf3'
undefined reference to `__subsf3'
undefined reference to `__mulsf3'
undefined reference to `__divsf3'
undefined reference to `__ltsf2'
undefined reference to `__eqsf2'
undefined reference to `__fixsfsi'
undefined reference to `__floatunsisf'
undefined reference to `sqrtf'
```

加入同级运行库尝试：

```powershell
mingw32-make LIBS='-LE:/Tools/TelinkIoTStudio/opt/tc32/tc32-elf/lib -ldriver_tc122x_flash -lm -lc' all
```

结果：

- `sqrtf` 可由 `libc.a` 解析；
- 上述 `__*sf*` 软浮点符号仍缺失；
- `tc32-elf-gcc -print-file-name=libgcc.a` 返回 `libgcc.a`，实际文件不存在；
- 工具链目录中没有 TC32 版 `libgcc.a`。

## 不兼容运行库排查

找到的 `__addsf3` 等实现位于：

```text
E:\Tools\TelinkIoTStudio\RDS\V5.1.2\toolchains\nds32le-elf-mculib-v5\lib\gcc\riscv32-elf\10.3.0\libgcc.a
```

架构检查：

```text
file format elf32-little
architecture: UNKNOWN! (RISC-V 库)
```

当前 SDK 运行库：

```text
tc32-elf\lib\libc.a
file format elf32-littletc32
architecture: tc32
```

RISC-V 的 `libgcc.a` 不能与 TC32 目标链接，未采用。

'## 主机期望值

```text
1000 mg          = 9.80665 m/s²
1024 Q10        = 1.0 rad/s
0xFFFFFFF0 -> 0x10 = 32 tick = 1.333333 us
3000 (0.01°)    = 0.5235988 rad
1013250 (0.1Pa) = 101325 Pa
16384 Q15       = 0.5
```

## 主机验证'

```powershell
python tools\regression\test_si_conversion.py
```

结果：

```text
PASS SI conversion: acc, gyro, tick wrap, angle, pressure, q, P, mixer
```

## 结论

本轮不能生成可链接的 TC32 float 诊断镜像：

- 编译器能生成 float 代码；
- `sqrtf` 可由 `libc.a` 解析；
- TC32 缺少对应的 `__floatsisf`、`__addsf3`、`__subsf3`、`__mulsf3`、`__divsf3`、`__ltsf2`、`__eqsf2`、`__fixsfsi`、`__floatunsisf` 运行时；
- 现有 RISC-V `libgcc.a` 架构不兼容。

后续必须提供 TC32 ABI 的 soft-float 运行库，或在仓库内引入经过验证的 soft-float 实现，才能完成下一步模块迁移和板端镜像。
