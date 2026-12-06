# Git worktree 盘点

盘点时间：2026-12-06。原则：只清理干净、可从 Git 恢复且确认无用途的
临时检出；有未提交文件、未跟踪文件或用途不明的目录一律保留。

## 当前主工作区

```text
E:\泡沫纸飞机\code
分支：fix
HEAD：14dd6c8（整理固件交付、版本清单与实验索引）
状态：交付整理已提交；imu_replay2.c 为用户未跟踪文件，保留。
```

本轮收尾（固件来源记录、实验归档、入口修复）见本分支最新提交。

## 已清理的临时检出

以下目录在清理前均为干净状态（`git status --porcelain` 为空），
只用于历史构建/验证，已用 `git worktree remove` 移除。对应提交仍在
Git 中，可随时恢复：

```text
git worktree add E:/tmp/<名字> <提交>
```

| 目录 | 清理前 HEAD | 说明 |
|---|---|---|
| `E:/tmp/adaca80` | `adaca80` | 历史验证检出 |
| `E:/tmp/att_base` | `0c94086` | 姿态台架对照 |
| `E:/tmp/clean171` | `17132da` | 历史干净构建 |
| `E:/tmp/clean_azhb` | `6ad8c6f` | AZ/HB 干净构建 |
| `E:/tmp/clean_azlog` | `e9fa417` | AZ 日志干净构建 |
| `E:/tmp/clean_baro` | `42ffa60` | 气压干净构建 |
| `E:/tmp/clean_ea` | `ea43987` | 历史干净构建 |
| `E:/tmp/clean_restore` | `aa9515a` | 历史恢复构建 |
| `E:/tmp/clean_vf` | `b83360f` | VerticalFilter 干净构建 |
| `E:/tmp/verify_a1d923c` | `a1d923c` | 本轮交付镜像独立重建临时检出 |

## 保留的 worktree

| 目录 | 分支/HEAD | 状态 | 用途 |
|---|---|---|---|
| `E:/tmp/baseline_29215e9` | `throttle-map-29215e9` / `9333ed6` | 干净 | 29215e9 基线/油门映射实验 |
| `E:/tmp/hover_sample_29215e9` | `hover-sample-29215e9` / `e1d823b` | 干净 | 悬停采样实验分支 |
| `E:/tmp/throttle166_29215e9` | `throttle-sym-166` / `d4a37e9` | 干净 | 166 油门对称实验 |
| `E:/tmp/code_verify` | detached `29215e9` | 有未跟踪构建目录 `Robin_24G_Car_OffAccept/`、`Robin_24G_Car_OnAccept/` | 历史验收构建，保留 |
| `E:/tmp/clean_split` | detached `a76d5b6` | `FlightLoop.c` 有修改 | 拆分前对照，保留 |
| `E:/tmp/timing_base` | detached `a76d5b6` | `FlightConfig.h`/`FlightLoop.c` 有修改，`FlightTiming.h` 和日志未跟踪 | 计时基线，保留 |
| `E:/tmp/timing_split` | detached `e6905f0` | `FlightConfig.h`/`FlightLoop.c` 有修改，`FlightTiming.h` 和日志未跟踪 | 计时拆分，保留 |

`code_verify`、`clean_split`、`timing_base`、`timing_split` 和三个分支
worktree 都包含可能的板测/构建数据或未合并改动，本次不清理。若以后确认
无用，先逐目录核对 `git status --porcelain` 和绝对路径，再用
`git worktree remove <路径>`，不要直接删目录。
