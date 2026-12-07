# Quest 2 × OPEN NERO 代码结构与算法

日常启动、采集和排查见[本机操作手册](OPERATIONS.md)。本文以当前工作站的 `device` 配置为主，另列 ROS 2 原版和本站保留的历史入口。

## 只用 QuestArmTeleop 能遥操吗？

**可以。** AgileX 的 `QuestArmTeleop` 已提供 NERO 单臂、双臂遥操。这里的「只用」指采用厂家的整套运行链路，需要在 Quest 安装官方 APK，工作站通过 ADB 获取手柄数据，在 ROS 2 环境中运行坐标转换、逆运动学和 arm controller，再通过 CAN 连接 NERO。Git clone 只取得源码。两条方案里，**发送 CAN 指令的都是工作站**。

如果只需要官方定义的基础遥操，可以选官方链路。本站的常用链路是为 Quest 浏览器输入、颈挂第一人称控制、按住才跟随、受限时平滑恢复和带反馈的三相机示教采集做的工作站实现。纯遥操可以单独运行。标定、运动约束和反馈检查参与送指令，采集、工作台和回看各有独立入口。

### 官方链路

```mermaid
flowchart LR
    APK[Quest 官方 APK] --> ADB[ADB logcat 与 oculus_reader]
    ADB --> POSE[ROS 2 pub_pose]
    POSE --> DELTA[pub_delta_pose 生成相对末端目标]
    DELTA --> IK[arm_ik_pose_node 用 Pinocchio 和 CasADi 求解]
    IK --> CTRL[ROS 2 控制话题与 agx_arm_ctrl]
    CTRL --> CAN[本机 CAN] --> ARM[单臂或双臂 NERO]
    URDF[NERO URDF 与 IK 配置] --> IK
```

官方源码在固定提交 `145b80360cf2c5f2e63179086d0aab2cb563826c` 已有 `teleop_single_nero.launch.py` 和 `teleop_double_nero.launch.py`。双臂 launch 使用 `can_left`、`can_right`，夹爪最大行程参数为 `0.07 m`。原版按 A/X 开始，按 B/Y 停止。IK 用 Pinocchio 建模，CasADi/IPOPT 求解含位置误差、姿态误差、正则和与上一解偏差的目标函数，并约束关节范围。以同一提交的 [官方 README](https://github.com/agilexrobotics/QuestArmTeleop/blob/145b80360cf2c5f2e63179086d0aab2cb563826c/README.md)、[双臂 launch](https://github.com/agilexrobotics/QuestArmTeleop/blob/145b80360cf2c5f2e63179086d0aab2cb563826c/src/oculus_reader/launch/teleop_double_nero.launch.py) 和 [IK 源码](https://github.com/agilexrobotics/QuestArmTeleop/blob/145b80360cf2c5f2e63179086d0aab2cb563826c/src/oculus_reader/scripts/arm_ik_pose_node.py) 为准。该版本 README 的双臂命令重复写成了单臂 launch，双臂应使用上面列出的双臂文件。

### 本站链路

```mermaid
flowchart TD
    UI[命令行或采集工作台] --> SESSION[quest_session 调度会话]
    XR[Quest Browser 同帧头显与双手柄] --> INPUT[quest_world 常驻输入服务]
    SESSION --> INPUT
    SESSION --> LEFT[左臂 worker · X · can1]
    SESSION --> RIGHT[右臂 worker · A · can0]
    INPUT --> LEFT
    INPUT --> RIGHT
    CONFIG[安装标定 · URDF · 按键 · 驱动读回限值] --> LEFT
    CONFIG --> RIGHT
    LEFT <--> NERO[pyAgxArm 和 SocketCAN · 双臂 NERO]
    RIGHT <--> NERO
    SESSION --> RECORD[record 模式按条保存]
    XR -->|侧握把切条或重录| INPUT
    INPUT -->|检测长按| RECORD
    CAM[三路 Orbbec RGB] --> RECORD
    CAM --> UI
    LEFT --> UI
    RIGHT --> UI
    LEFT --> RECORD
    RIGHT --> RECORD
    RECORD --> OUTPUT[独立的观测和命令 · JPEG · manifest]
    OUTPUT --> REPLAY[离线播放器与轨迹指标]
```

Quest Browser 的 `local-floor` 提供同一房间参考系，`gripSpace` 提供真实手柄握持位姿。通过 USB ADB 或 Wi-Fi ADB 的反向转发将输入送给工作站。`quest_world.py` 管理输入连接和追踪连续区间。每臂一个 `nero_safe_teleop.py` 进程，直接走 `pyAgxArm` 和 SocketCAN。当前主路径无需启动官方 ROS 2 控制节点或官方 IK 节点。`activate_quest.sh` 仍加载 ROS 工作区，Pinocchio 模型通过 `ament_index_python` 定位厂家 `agx_arm_description` 包中的 NERO URDF。

| 使用场景 | 需要哪些模块 |
| --- | --- |
| 官方基础遥操 | 官方 APK、ADB、官方 ROS 2 节点、URDF、IK 和 CAN 控制器 |
| 本站 `teleop` | Quest 输入和恢复、会话调度、本站标定、NERO 模型与反馈、CAN 及夹爪控制，默认启动监视工作台 |
| 本站 `record` | 本站遥操链路，再加三路相机、会话切条、索引和覆盖检查 |
| 本站 `replay` | 已保存的 episode 和离线工具。已有 `replay.html` 可直接打开 |

## 控制算法

### 1. 以头显作为胸口参考

用同一帧的头显位姿 `T_WH` 和手柄位姿 `T_WG`，求 `T_HG = inverse(T_WH) @ T_WG`。`W` 是 Quest 房间，`H` 是头显，`G` 是手柄。人体、头显和两手一起平移或转身时，共同的刚体运动会抵消。颈挂头显相对胸口晃动或头戴时单独转头，也会改变相对位姿。安装角度变化后通过 `align` 更新头显到人体方向的标定。

三个轴从操作者视角定义为右、上、后，再通过安装矩阵转到每臂基座。本站立柱坐标中，前推对应 `−X`、右移对应 `+Y`、上抬对应 `+Z`。平移符号由 [quest_translation.json](../config/quest_translation.json) 单独配置，与旋转换基分开。常用绑定为左 X → 左 `can1`，右 A → 右 `can0`。左 Y 或右 B 让本侧保持。

### 2. 按压瞬间建锚

按下 X/A 时保存同侧手柄相对位姿和机器人**实测** TCP 位姿。原始理想位移为 `p_tcp_target = p_tcp_anchor + M @ (p_hand - p_hand_anchor)`，增益为 1，内部位置单位为米。`M` 是头显到本臂基座的平移映射，包含轴符号。默认保持按下时的末端姿态。加 `--rotation` 时按 `R_tcp_target = B @ R_hand @ R_hand_anchor.T @ B.T @ R_tcp_anchor` 叠加相对转腕，其中 `B` 是旋转用的换基矩阵。手柄姿态变化自身不会旋转平移方向。

`GripFilter` 用真实手柄采样间隔处理平移和 SO(3) 旋转，截止频率随速度在 6–22 Hz 之间变化。按键和扳机独立处理。松开键后保持，再按使用新的手柄和实测末端锚点。按住期间，本侧食指扳机操作本侧夹爪。目标夹爪开度为 0–100 mm，反馈校验允许端点的小幅编码器偏差，本站 100 mm 配置的允许反馈为 −0.100～100.500 mm。

### 3. 求下一小步并校验

`DeviceEnvelope` 从上一条关节目标起步，以阻尼差分 IK 求有限的小步。控制循环名义 50 Hz。模型 Jacobian 把末端误差映射到关节更新，近奇异位形增大阻尼。零空间项偏向本场开始时的实测关节姿态。这样连续求解时会优先沿附近姿态运动，降低七轴冗余导致的整体翻转。目标步长同时受模型和设备关节范围、速度、加速度、以及相对实测关节的领先量约束。领先上限按两控制周期计算。下发前检查目标 FK、关节插值路径和已配置的单臂自碰撞对。模型覆盖这些碰撞对，桌面、线缆和双臂相互碰撞需要在现场核对。

软件限位时优先求还能执行的运动分量。已不可达的位移会从局部接手目标中扣除，回到可达方向时可继续跟随。程序只在手向内移动时有限地收回一部分偏差，避免停手后突然补走。实测硬越界、驱动碰撞等故障走会话锁定，由共享状态通知另一臂，观测和录像可继续。

主机短时未收到帧时，控制循环先在实测关节位置保持。恢复判据同时使用主机收帧时间和 Quest 采样时间。若主机空窗在 100–300 ms、帧号和 Quest 采样连续、参考系一致，并且暂停期间未见松键或停止键，就等待积压降到 35 ms 以内并看到连续两帧正常节奏。恢复帧以当前手柄和实测 TCP 重设锚点，不提交新的跟随目标。丢踪、参考系变化、长时间断流或确实松键时，回到需要重新接手的保持状态。

```mermaid
flowchart TD
    READY[新鲜追踪与反馈 · 已见松键] -->|按下 X 或 A| ANCHOR[记录手柄与实测 TCP 锚点]
    ANCHOR --> FOLLOW[跟随 · 逐步 IK · 检查后下发]
    FOLLOW -->|目标到软件限位| PROJECT[下发仍可达分量 · 持续收手柄]
    PROJECT -->|手移回可达方向| FOLLOW
    FOLLOW -->|主机短时收帧中断| RESYNC[实测位置保持 · 等待积压消退]
    PROJECT -->|主机短时收帧中断| RESYNC
    RESYNC -->|追踪和握键连续 · 从实测状态重新设锚| FOLLOW
    RESYNC -->|松键 · 追踪中断 · 超时| HOLD
    RESYNC -->|驱动报警或实测硬越界| FAULT
    FOLLOW -->|松键或按 Y 或 B| HOLD[保持现有位置]
    PROJECT -->|松键或按 Y 或 B| HOLD
    FOLLOW -->|追踪失效或参考系中断| HOLD
    PROJECT -->|追踪失效或参考系中断| HOLD
    HOLD -->|追踪恢复且确认松键| READY
    FOLLOW -->|驱动报警或实测硬越界| FAULT[锁定本场运动 · 保留只读观测]
    PROJECT -->|驱动报警或实测硬越界| FAULT
    HOLD -->|驱动报警或实测硬越界| FAULT
```

| 参数 | 现行 `device` | 历史 `baseline` 对照 |
| --- | --- | --- |
| 理想平移增益 | 1:1 | 1:1 |
| 固定球形范围 | 常规无应用层固定测试球，可达范围由模型、驱动与路径检查决定 | `can1` 300 mm，`can0` 100 mm |
| 关节与末端速度、加速度 | 关节速度、关节加速度和法兰线速度使用设备读回值，与模型边界共同用于规划与校验 | 应用层 TCP 50 mm/s、100 mm/s²，关节 10°/s、30°/s² |
| 控制器速度百分比 | `MOVE_J` 100%，是控制器配置值 | 10% |
| 额外小范围 | 只在显式传入验向或姿态窗口参数时生效 | 配置固定包络 |

读回来源为 [nero_limits.py](../scripts/nero_limits.py)。设备法兰线加速度也写入 manifest，`device` 的应用层步进使用关节加速度约束。SDK 速度百分比、计划速度、编码器实测速度是三组不同的量。1:1 描述理想目标，实际跟随还受驱动动态和可达性影响。

## 数据采集与回看

`record` 等三路相机就绪后开始录像，后台连接 Quest 并等待新鲜追踪。追踪中断或边界窗口让头显暂停时，录像继续。采集流记录缺口，恢复后按正常松键、重按流程接手。任一录制相机中途出错，或超过 1 秒无新帧，会锁定本场运动，其余可用数据继续保存。

| 产物 | 保存内容 |
| --- | --- |
| 会话 `can0/events.jsonl`、`can1/events.jsonl` | 原始输入、反馈、发送事件和诊断 |
| episode `observations.jsonl`、RGB 文件 | Quest 同帧头显、手柄及按键，实测关节角与 FK 得到的末端，夹爪反馈，三路 RGB 索引 |
| episode `commands.jsonl` | 下发的机械臂目标、夹爪目标和保持命令 |
| episode `manifest.json` | 各流的时间区间、缺口和覆盖、实际动作计数、运动锁定原因 |
| episode `replay.html` 等 | 三路图像与手柄理想目标、实际下发目标、实测 TCP 的时间轴和轨迹 |

以工作站的单调时钟纳秒值对齐。相机时间戳是主机收到完整帧的时刻。三台 Orbbec Dabai DC1 当前为 MJPG、320×240、配置 10 Hz，通过 `/dev/v4l/by-id` 绑定。当前配置只有 `camera_a`、`camera_b`、`camera_c` 编号，物理视角尚未逐台标记。`quest_metrics.py` 对按键持续段做 50 Hz 重采样，排除超过 120 ms 的缺口，用 9 点二阶 Savitzky–Golay 计算速度与加速度，通过相关峰估计延迟。报告的输入、指令和反馈实际采样率与分析重采样率分别记录。

历史双臂样本见 [episode manifest](../data/quest_20261202_094815_9ieh9bek/episode_0001/manifest.json) 和[实机验收报告](../reports/QUEST_ACCEPTANCE_20261202.md)。第一人称换位另有[实机复核记录](../reports/quest_first_person_field_20261203_105054.json)。这些结果对应各自的录制版本和现场条件。

## 代码导航

| 想改哪一层 | 维护入口 |
| --- | --- |
| 启停、录制、切条、进程协调 | [quest_session.sh](../scripts/quest_session.sh) → [quest_session.py](../scripts/quest_session.py) |
| Quest 页面、追踪格式、USB/Wi-Fi 恢复 | [quest_world.html](../scripts/quest_world.html)、[quest_world.py](../scripts/quest_world.py)、[connect_quest_wifi.py](../scripts/connect_quest_wifi.py)、[quest_boundary.py](../scripts/quest_boundary.py) |
| 坐标变换、方向标定 | [quest_stance.py](../scripts/quest_stance.py) 共享位姿映射，[quest_heading.py](../scripts/quest_heading.py) 处理头显安装方向，[quest_calibrate.py](../scripts/quest_calibrate.py) 标定双臂基座 |
| 按键接手、滤波、NERO 正逆运动学、下发 | [nero_safe_teleop.py](../scripts/nero_safe_teleop.py) 中的 `ClutchReference`、`GripFilter`、`Model`、`DeviceEnvelope`、`CommandGuard` |
| 设备反馈、夹爪、驱动故障 | [nero_feedback.py](../scripts/nero_feedback.py)、[nero_gripper.py](../scripts/nero_gripper.py)、[nero_limits.py](../scripts/nero_limits.py)、[nero_drive_check.py](../scripts/nero_drive_check.py)、[quest_interlock.py](../scripts/quest_interlock.py) |
| 相机、数据组织、采集工作台 | [quest_camera_feed.py](../scripts/quest_camera_feed.py)、[quest_episode.py](../scripts/quest_episode.py)、[quest_dashboard.py](../scripts/quest_dashboard.py)、[workstation](../scripts/workstation/) |
| 录制侧握把手势 | [quest_record_buttons.py](../scripts/quest_record_buttons.py) 检查双手可见、按键互斥和持续时间，通过会话入口执行切条或重录 |
| 离线回看和量化 | [quest_replay.py](../scripts/quest_replay.py)、[quest_player.html](../scripts/quest_player.html)、[quest_metrics.py](../scripts/quest_metrics.py) |
| 现场配置 | [config/](../config/) 的双臂安装 `dual_nero.xacro`、基座 `quest_axes.json`、平移符号 `quest_translation.json`、相机 `cameras.json`、无线设备 `quest_wifi.json`。`.state/quest_heading.json` 保存头显安装方向 |
| 自动回归、独立诊断、历史资产 | [checks/](../checks/)、[data/](../data/)、[reports/](../reports/)、[docs/archive/](archive/) |

`start_quest_follow.sh`、`start_quest_control.sh`、`start_safe_teleop.sh` 是保留的早期小范围入口。`start_dryrun.sh`、`start_wifi_dryrun.sh`、`start_observation.sh` 用于保留的 ROS 2 预演及观测管线。部分旧入口采用旧配置，需要复现特定历史实验时才用。日常使用统一入口 `quest_session.sh`。

## 与官网 Git clone 的差异

基线按 [repository-versions.json](../config/repository-versions.json) 对齐。项目根目录当前没有可用的 Git 索引，下面的上游差异可在各厂家子仓核对。本站应用脚本单独按实际调用关系维护。

| 子仓 | 本机基线与当前状态 |
| --- | --- |
| `QuestArmTeleop/` | `145b80360cf2c5f2e63179086d0aab2cb563826c`，有本机补丁和预演工具 |
| `pyAgxArm/` | `d90e234ba8e408cfa964b38aa9120b3131fc9f85`，工作树干净 |
| `QuestArmTeleop/src/agx_arm_ros/` | `286633e0d2edb038ee3a1047d9feb7f614a1c076`，URDF 子模块指针由原 `680fa925…` 换为下列版本 |
| `…/agx_arm_description/agx_arm_urdf/` | `f1d16e77dee9184cd26be2a4d07bffeb9666474c`，工作树干净 |

### 厂家 ROS 2 路径上的本机适配

| 修改 | 用途 |
| --- | --- |
| `oculus_reader.py` 与 `buttons_parser.py` | 提高 APK/logcat 解析容错，记录输入序号、单调时间和流恢复诊断，处理按键字段空白 |
| `pub_pose.py` 与 `pub_delta_pose.py` | 发布前检查真实新鲜帧，提供 `/quest_buttons`，相对控制在按压上升沿保存双锚点并判断输入过期 |
| `arm_ik_pose_node.py`、NERO YAML、安装清单 | TCP frame 变更后重建 Pinocchio Data，核对七轴名称，锁定模型中名为 `gripper` 的关节，安装新增工具 |
| `teleop_nero_dryrun.launch.py`、`dryrun_feedback.py`、`dryrun_recorder.py`、`rgb_cameras.py` | 保留 ROS 预演与观测。其中 `rgb_cameras.py` 的采集 `Source` 也用于当前工作台和录制，仍是运行依赖 |

### 厂家目录之外的本站应用

| 新增能力 | 为什么增加 |
| --- | --- |
| WebXR 页面与常驻输入服务 | 同帧获得头显和双手的真实位姿，USB/Wi-Fi 重连与时钟、追踪连续性独立于机器人会话管理 |
| 头显相对位姿、双臂现场标定、同侧绑定与按压接手 | 让操作者能换站位，从当前实测末端接手，并将两侧安装和转腕方向分别校准 |
| NERO 差分 IK、设备读回限值与发送前检查 | 让连续运动优先留在附近关节姿态，限制指令领先量，并在目标超限时尝试保留可达运动分量 |
| 驱动反馈、夹爪及双臂联锁 | 区分普通目标限位、追踪丢失和实际驱动报警，记录保持或锁定原因 |
| 三路 RGB、分条、分流存储与回看 | 为示教采集保存可对齐的图像、输入、下发和实测反馈，定位掉帧及跟随误差 |
| 统一入口和工作台 | 单臂与双臂共用同一启动、采集、切条和停止机制 |

`unitree-umi` 是本机参考项目中的设计来源。参考了 `src/unitree_umi/teleop/relative.py` 的固定锚点、`docs/COORDINATE_CONTRACT.md` 的坐标与追踪连续性、`src/unitree_umi/hardware/relative_runtime.py` 的反馈控制、`src/unitree_umi/dataset/collection.py` 的录制与回看。本站运行所需的 Quest 输入、NERO 模型、夹爪和 CAN 代码均来自本站及 AgileX 依赖，运行时无需安装或启动 `unitree-umi`。

维护时可用下面的命令查看厂商目录相对基线的补丁与嵌套依赖。新增文件也要看 `status`，它们不出现在常规 `diff` 中。

```bash
cd /home/generic/projects/Teleoperation
git -C QuestArmTeleop status --short
git -C QuestArmTeleop diff --stat HEAD
git -C QuestArmTeleop/src/agx_arm_ros diff --submodule=short HEAD
git -C pyAgxArm status --short
```
