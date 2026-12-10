# Quest 2 × OPEN NERO 遥操作与数据采集

本机使用 Quest 浏览器获取头显和双手柄位姿，通过 USB 或 Wi-Fi 传到工作站。左手 X 控左臂 `can1`，右手 A 控右臂 `can0`。采集工作台可同时查看三路 RGB、Quest 输入和双臂反馈，并管理每条示教记录。

| 我想做什么 | 从哪里开始 |
| --- | --- |
| 开机、无线重连、开始采集、回看 | [本机操作手册](docs/OPERATIONS.md) |
| 维护当前代码、查找模块和核对顺滑度改进 | [代码结构、算法和变更清单](docs/TELEOP_CODE_GUIDE.md) |
| 理解厂家原版 ROS 2 与本站方案 | [厂家原版与本站架构](docs/ARCHITECTURE.md) |
| 核对共同基线相对官方原版的改动 | [按功能对照与流程图](docs/UPSTREAM_COMPARISON.md) |
| 复查顺滑度实验、八条轨迹和实测数据 | [实验记录与复现命令](docs/TELEOP_SMOOTHNESS.md) |
| 查看旧参数、调试过程和早期操作记录 | [历史资料索引](docs/archive/README.md) |
| 核对已录制的实机验收 | [双臂验收报告](reports/QUEST_ACCEPTANCE_20261202.md) · [样本 manifest](data/quest_20261202_094815_9ieh9bek/episode_0001/manifest.json) |

```bash
cd /home/generic/projects/Teleoperation
# USB · 双臂遥操并采集
./scripts/quest_session.sh record --profile device --transport usb --arms both --site-clear --rotation

# Wi-Fi · 双臂遥操并采集
./scripts/quest_session.sh record --profile device --transport wifi --arms both --site-clear --rotation
```

按现场净空和设备状态选择对应命令。仅遥操时把 `record` 改为 `teleop`。工作站会自动打开或复用监视工作台，地址为 `http://127.0.0.1:8765/`。录制时松开 X/A/Y/B，长捏左侧握把开下一条，长捏右侧握把重录。侧握把需持续约 0.7 秒。连接顺序、按键和排查见[本机操作手册](docs/OPERATIONS.md)。

## 开发与检查

- `scripts/` 是本机应用代码，`config/` 放现场与版本配置，`checks/` 放工作站回归和诊断工具。
- `QuestArmTeleop/` 保留官方 ROS 2 管线及本机适配，`pyAgxArm/` 是厂家 CAN SDK。上游版本以 [repository-versions.json](config/repository-versions.json) 为准。
- `data/` 和 `reports/` 放实机采集、回看产物与诊断证据。`.state/` 放当前工作站的标定、保持记录和运行状态。配置或清理前先区分现场资产和可再生成的缓存。

```bash
cd /home/generic/projects/Teleoperation
source ./activate_quest.sh
python -m pytest -q checks --tb=short
```

`checks/` 也包含需要接设备的独立烟测和诊断脚本。上面的 `pytest` 命令运行自动回归。
