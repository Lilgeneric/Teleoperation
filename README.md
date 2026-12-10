# Quest 2 × OPEN NERO 遥操作与数据采集

使用 Quest 2 浏览器遥操双臂 OPEN NERO。工作站通过 USB 或 Wi-Fi 接收头显与双手柄的位姿，经两路 CAN 控制机械臂，并可同步录制三路 RGB、控制目标和编码器反馈。

[项目总流程](#项目总流程) · [官方流程对比](#与-agilex-官方流程对比) · [实机演示](#实机演示) · [快速开始](#快速开始)

## 项目功能

- **双臂遥操。** 左手 X 控左臂 `can1`，右手 A 控右臂 `can0`。按住跟随，松开保持。手柄平移按 1:1 生成目标，可开启转腕，同侧食指扳机切换夹爪开合。
- **顺滑跟随与反馈保护。** 用真实采样时间滤波，每拍以最新反馈约束逆解和关节步长。下发前复核路径和提交时限，追踪失效或驱动报警时按对应状态保持或联锁。
- **示教采集与回看。** 工作台同时查看三路 RGB、Quest 和双臂反馈，可切条、重录，并离线回看手势目标、实际指令与实测末端。
- **零运动预演与轨迹复验。** 可先用真实输入和反馈核对候选，使用固定录制比较控制策略，再按已核对的范围做限速往返。

## 项目总流程

```mermaid
flowchart TB
    Q["Quest 2 浏览器<br/>头显、双手柄和按键"] --> W["常驻输入服务<br/>USB / Wi-Fi ADB reverse"]
    U["CLI / 采集工作台"] --> S["会话入口 quest_session"]
    S --> T["每臂独立跟随<br/>按键接手、1:1 映射、滤波"]
    W --> T
    T --> P["有界差分 IK<br/>复核反馈、路径和时限"]
    P -->|实机跟随| N["pyAgxArm / SocketCAN<br/>can1 左臂 · can0 右臂"]
    P -->|零运动预演| V["记录候选目标"]
    N -.->|编码器及驱动反馈| P
    W --> R["record 按条保存"]
    P -->|实发命令和反馈日志| R
    C["三路 RGB 相机"] --> R
    R --> E["episode · 同轴回看与指标"]
```

## 与 AgileX 官方流程对比

```mermaid
flowchart TB
    subgraph N["本项目 device 流程"]
        direction TB
        N1["Quest Browser WebXR"] --> N2["ADB reverse<br/>同帧头显与双手柄"]
        N2 --> N3["按住接手、松开保持<br/>有界差分 IK"]
        N3 --> N4["按实测反馈复核<br/>pyAgxArm / SocketCAN"]
        N4 --> N5["CAN → NERO<br/>可同步采集三路 RGB"]
    end
    subgraph O["AgileX 官方双臂流程"]
        direction TB
        O1["Quest 官方 APK"] --> O2["ADB logcat<br/>ROS 2 位姿与相对目标"]
        O2 --> O3["Pinocchio + CasADi/IPOPT<br/>求整组关节角"]
        O3 --> O4["ROS 2 控制话题<br/>agx_arm_ctrl"]
        O4 --> O5["CAN → NERO"]
    end
```

官方路径通过 ROS 2 控制节点向 NERO 发送关节目标。本项目的日常路径在工作站对每拍小步做反馈与几何检查，经 SDK 直接下发，同时保留按条记录和离线回看。 [AgileX 官方双臂入口](https://github.com/agilexrobotics/QuestArmTeleop/blob/145b80360cf2c5f2e63179086d0aab2cb563826c/src/oculus_reader/launch/teleop_double_nero.launch.py) · [完整架构说明](docs/ARCHITECTURE.md)

## 实机演示

[![Quest 2 双臂 NERO 实机遥操动图](docs/media/teleoperate-preview.gif)](docs/media/teleoperate.mp4)

点击动图打开 [完整 MP4](docs/media/teleoperate.mp4)（21 秒），也可[下载原片](https://raw.githubusercontent.com/Lilgeneric/Teleoperation/main/docs/media/teleoperate.mp4)。

## 快速开始

```bash
cd /home/generic/projects/Teleoperation
# USB · 双臂遥操并采集
./scripts/quest_session.sh record --profile device --transport usb --arms both --site-clear --rotation

# Wi-Fi · 双臂遥操并采集
./scripts/quest_session.sh record --profile device --transport wifi --arms both --site-clear --rotation
```

按现场净空和设备状态选择对应命令。仅遥操时把 `record` 改为 `teleop`。工作站会自动打开或复用监视工作台，地址为 `http://127.0.0.1:8765/`。录制时松开 X/A/Y/B，长捏左侧握把开下一条，长捏右侧握把重录。侧握把需持续约 0.7 秒。连接顺序、按键和排查见[本机操作手册](docs/OPERATIONS.md)。

## 文档导航

| 我想做什么 | 从哪里开始 |
| --- | --- |
| 开机、无线重连、开始采集、回看 | [本机操作手册](docs/OPERATIONS.md) |
| 维护代码、查找模块、理解顺滑度改进 | [代码结构、算法和变更清单](docs/TELEOP_CODE_GUIDE.md) |
| 理解厂家原版 ROS 2 与本站方案 | [厂家原版与本站架构](docs/ARCHITECTURE.md) |
| 核对共同基线相对官方原版的改动 | [按功能对照与流程图](docs/UPSTREAM_COMPARISON.md) |
| 复查八条轨迹和实测数据 | [实验记录与复现命令](docs/TELEOP_SMOOTHNESS.md) |
| 查看旧参数和早期操作记录 | [历史资料索引](docs/archive/README.md) |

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
