# 主机回归

从仓库根目录执行：

```powershell
powershell -ExecutionPolicy Bypass -File tools\regression\run_key_regression.ps1
```

关键回归覆盖 Flash CRC、启动与保护、IMU 测量、偏航对称、气压分步与温补、诊断数据导出和镜像大小。

## 整链 IMU 回放

```powershell
powershell -ExecutionPolicy Bypass -File tools\regression\run_imu_chain_compare.ps1
```

脚本默认从 Git 提取目录调整前的 `9b1d522` 源码并对照当前工作区。也可通过 `-BaseRoot` 和 `-SplitRoot` 指定具有回放观测接口的检出。编译自动识别平铺和分层源码路径。每版输出 600 拍，逐拍比较姿态、保护状态和四路 PWM。CSV 和断言日志都在命令打印的临时目录里。

## 夹具

- `fixtures/flight_log_v1_history.bin` 由历史 CSV 重建，用于复现旧日志格式。
- `fixtures/baro_real_v4_20261124.bin` 保存实测气压记录和出厂校准系数，用于定点温补对照。
- 历史文件来源和路径见 [数据迁移记录](DATA_MIGRATION.md)。
