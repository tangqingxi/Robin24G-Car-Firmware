# 200 Hz 垂速低通对比诊断（高度低通截止 10 Hz，垂速 2/3/5 Hz）

## 镜像

```text
versions/baro64_vz_diag/Robin_24G_Car_baro64_vz_diag.bin
versions/baro64_vz_diag/Robin_24G_Car_baro64_vz_diag.elf
versions/baro64_vz_diag/Robin_24G_Car_baro64_vz_diag.map
```

烧录地址 `0x4000`。独立诊断构建；K3 生产固件的单路垂速保持不变。

## 反馈链

64 Hz 温补压力 → 最近 HB；200 Hz 每拍：
HB → 高度低通（截止 10 Hz） → 相邻控制拍高度差分 → 同一个 raw_vz
→ 2/3/5 Hz 三档垂速低通（同一套 Q16 函数，各自状态）。
首个有效/恢复对齐 HB、三档垂速清零；失效清零；实际 dt 用于差分。

## 参数

`FlightTuning.h` 的“200 Hz 垂速滤波对比诊断”区：

```text
高度低通截止 10 Hz -> Q16 17546
垂速低通 2 Hz      -> Q16 3990
垂速低通 3 Hz      -> Q16 5890
垂速低通 5 Hz      -> Q16 9509
```

## BHL 帧（11 字段）

```text
BHL,seq,pressure_tick,p_01pa,hb_cm,h10_cm,vz2_cm_s,vz3_cm_s,vz5_cm_s,valid,tx_drop
```

每个新压力样本一帧；高度 cm、垂速 cm/s，向上为正；UART 128 字节非阻塞。

## COM14 与绘图

```powershell
python tools/baro_bhl_monitor.py --port COM14 --csv data/logs/baro_vz_diag.csv
```

监视器兼容 10/11/12 字段；CSV 含 `vz2_cm_s/vz3_cm_s/vz5_cm_s`。

```matlab
addpath('tools');
plot_baro_bhl('data/logs/baro_vz_diag.csv');
```

`plot_baro_bhl.m` 检测到板端三档垂速列时直接叠加回传值；没有时保留离线回放。

## 验证与构建

- 主机 `baro_vz_diag`：三档同一差分输入；阶跃响应 2→3→5 依次加快；
  两份压力样本之间 200 Hz 继续推进；11 字段帧；恢复和 tx_drop。
- 完整关键回归通过。
- TC32：BIN 32420 字节 SHA `DE926A7EAC194EC5838EB9B70274D580203932DDC6004774B2DDF5230C0A9ECC`；
  ELF 160516 字节 SHA `D16C5AA7BCC11C3EA2C13AC02673D2FFE1E331B92C8CDBF7CA0239750696743F`；
  map 299558 字节 SHA `451098CC3428137498E801B83D451D7FF92EF74CB85141B04105DB15B3E6D9D6`。
  应用区剩余 12636 字节。

烧录、采集和选档由用户完成。
