# Quest 2 × OPEN NERO 代码结构与算法

本文比较厂家 ROS 2 原版与本站的 `device` 链路，并标出本站保留的历史入口。日常启动、采集和排查见[本机操作手册](OPERATIONS.md)。当前工作树相对本地 `main` 的逐项功能对照、维护入口与实验脚本索引见[顺滑度分支维护指南](TELEOP_CODE_GUIDE.md)。

## 只用 QuestArmTeleop 能遥操吗？

**可以。** AgileX 的 `QuestArmTeleop` 已提供 NERO 单臂、双臂遥操。这里的「只用」指采用厂家的整套运行链路，需要在 Quest 安装官方 APK，工作站通过 ADB 获取手柄数据，在 ROS 2 环境中运行坐标转换、逆运动学和 arm controller，再通过 CAN 连接 NERO。Git clone 只取得源码。两条方案里，**发送 CAN 指令的都是工作站**。

如果只需要官方定义的基础遥操，可以选官方链路。本站的常用链路是为 Quest 浏览器输入、颈挂第一人称控制、按住才跟随、受限时平滑恢复和带反馈的三相机示教采集做的工作站实现。纯遥操可以单独运行。标定、运动约束和反馈检查参与送指令，采集、工作台和回看各有独立入口。

### 官方原版与本机流程对照

两条链路都由工作站向 NERO 发送 CAN 指令。实线表示控制或数据流，虚线表示反馈。官方侧以 AgileX `QuestArmTeleop@145b803` 的 NERO 双臂 launch 为准，本机侧对应 `quest_session.sh` 的日常 `device` 模式。 [官方双臂 launch](https://github.com/agilexrobotics/QuestArmTeleop/blob/145b80360cf2c5f2e63179086d0aab2cb563826c/src/oculus_reader/launch/teleop_double_nero.launch.py) · [本机会话入口](../scripts/quest_session.py)

```mermaid
flowchart TB
    subgraph O["AgileX 官方原版"]
        direction TB
        O1["Quest 官方 APK"] --> O2["ADB logcat → pub_pose"]
        O2 --> O3["pub_delta_pose：A/X 启动，B/Y 停止"]
        O3 --> O4["IPOPT：为目标 TCP 求一组关节角"]
        O3 -->|扳机到夹爪目标| O5["ROS 控制话题 → agx_arm_ctrl"]
        O4 --> O5
        O5 --> O6["CAN → NERO"]
        O6 -.->|反馈 TCP| O3
        O6 -.->|关节反馈更新初值| O4
    end

    subgraph N["本机日常遥操与采集"]
        direction TB
        N1["Quest Browser：同帧头显和双手柄"] --> N2["ADB reverse → 常驻输入服务"]
        N2 --> N3["头显相对映射：按住跟随，松开保持"]
        N3 --> N4["有界差分 IK：每周期求下一小步"]
        N4 --> N5["复核反馈、候选与路径"]
        N5 --> N6["pyAgxArm / SocketCAN → NERO"]
        N3 -->|扳机到本侧夹爪| N5
        N6 -.->|编码器约束下一步| N4
        N2 --> N7["工作台和示教采集"]
        N6 -->|实际指令与反馈| N7
        N8["三路 RGB"] --> N7
        N7 --> N9["分条保存 → 同步回看"]
    end
```

官方双臂入口使用 `can_left`、`can_right`，两侧夹爪最大行程参数为 70 mm。相对目标由 `pub_delta_pose.py` 生成，IPOPT 在模型关节范围内优化位置、姿态及正则项，关节反馈可更新求解初值和平滑参考。该版本 README 的双臂示例重复写了单臂命令，实际双臂入口是 `teleop_double_nero.launch.py`。 [官方 README](https://github.com/agilexrobotics/QuestArmTeleop/blob/145b80360cf2c5f2e63179086d0aab2cb563826c/README.md) · [官方 IK](https://github.com/agilexrobotics/QuestArmTeleop/blob/145b80360cf2c5f2e63179086d0aab2cb563826c/src/oculus_reader/scripts/arm_ik_pose_node.py)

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

`GripFilter` 用真实手柄采样间隔处理平移和 SO(3) 旋转，截止频率随速度在 6–22 Hz 之间变化。松开 X/A 后保持，再按使用新的手柄和实测末端锚点。跟随期间，同侧食指扳机通过带迟滞的按下边沿交替选择打开和闭合。松开扳机保留所选开度，夹爪指令以最高 1,000 mm/s 靠近目标。按 20 ms 的控制周期，单步最多推进 20 mm，并根据实测开度缩短目标步长。跟随被中止时保持当前开度。本站夹爪指令范围为 0–100 mm，允许编码器反馈范围为 −0.100～100.500 mm。

### 3. 求下一小步并校验

官方 IPOPT 和本机差分 IK 的完整公式、关节约束与流程图见 [NERO 逆运动学实现详解](IK_COMPARISON.md)。

`DeviceEnvelope` 从上一条关节目标起步，以阻尼差分 IK 求有限的小步。控制循环名义 50 Hz。模型 Jacobian 把末端误差映射到关节更新，近奇异位形增大阻尼。零空间项偏向本场开始时的实测关节姿态。这样连续求解时会优先沿附近姿态运动，降低七轴冗余导致的整体翻转。目标步长同时受模型和设备关节范围、速度、加速度、以及相对实测关节的领先量约束。领先上限按两控制周期计算。下发前检查目标 FK、关节插值路径和已配置的单臂自碰撞对。模型覆盖这些碰撞对，桌面、线缆和双臂相互碰撞需要在现场核对。

软件限位时优先求还能执行的运动分量。已不可达的位移会从局部接手目标中扣除，回到可达方向时可继续跟随。程序只在手向内移动时有限地收回一部分偏差，避免停手后突然补走。实测硬越界、驱动碰撞等故障走会话锁定，由共享状态通知另一臂，观测和录像可继续。

日常 `--rotation` 在距关节规划边界约 10° 内，对较快平移逐步降低手腕旋转权重，最小为普通权重的 25%。同时将关节余量不足的姿态偏好投影到冗余方向。两项都通过同一套步长、反馈和碰撞检查。日常固定腕姿模式继续沿用原策略。离线可用 `auto_research_teleop.py --candidate current --candidate limit-aware-translation` 复验，`current` 是此处的改动前对照。 [同输入离线对照](../reports/quest_limit_tracking_20261209/results.json)

主机短时未收到帧时，控制循环先在实测关节位置保持。恢复判据同时使用主机收帧时间和 Quest 采样时间。若主机空窗在 100–300 ms、帧号和 Quest 采样连续、参考系一致，并且暂停期间未见松键或停止键，就等待积压降到 35 ms 以内并看到连续两帧正常节奏。恢复帧以当前手柄和实测 TCP 重设锚点，不提交新的跟随目标。丢踪、参考系变化、长时间断流或确实松键时，回到需要重新接手的保持状态。

```mermaid
flowchart TD
    START[启动实动会话] --> DRIVE{驱动预检通过}
    DRIVE -->|报警| EXIT[报告通道和关节 · 结束启动]
    DRIVE -->|通过| READY[新鲜追踪与反馈 · 已见松键]
    READY -->|按下 X 或 A| ANCHOR[记录手柄与实测 TCP 锚点]
    ANCHOR --> FOLLOW[跟随 · 逐步 IK · TCP 和模型连杆检查]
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
| 本场起点范围 | TCP 和模型连杆偏移、单关节偏移均由操作者按需指定。规划距硬关节限位保留约 5° | `can1` 300 mm，`can0` 100 mm |
| 关节与末端速度、加速度 | 日常目标步进使用设备读回的 TCP 线速度上限、关节速度和关节加速度上限 | 应用层 TCP 50 mm/s、100 mm/s²，关节 10°/s、30°/s² |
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

基线按 [repository-versions.json](../config/repository-versions.json) 对齐。父仓以源码快照收录厂商目录，原工作站内的厂家克隆也保留各自的 Git 历史。以下对照以日常 `device` 模式为主，顺滑度研究入口单独说明。 厂家原版与共同基线的逐功能快照见 [上游对照](UPSTREAM_COMPARISON.md)。

| 子仓 | 本机基线与当前状态 |
| --- | --- |
| `QuestArmTeleop/` | `145b80360cf2c5f2e63179086d0aab2cb563826c`，有本机补丁和预演工具 |
| `pyAgxArm/` | `d90e234ba8e408cfa964b38aa9120b3131fc9f85`，工作树干净 |
| `QuestArmTeleop/src/agx_arm_ros/` | `286633e0d2edb038ee3a1047d9feb7f614a1c076`，URDF 子模块指针由原 `680fa925…` 换为下列版本 |
| `…/agx_arm_description/agx_arm_urdf/` | `f1d16e77dee9184cd26be2a4d07bffeb9666474c`，工作树干净 |

### 日常遥操与采集新增功能

| 功能 | 官方原版 | 出发点 | 本机如何实现 |
| --- | --- | --- | --- |
| WebXR 同帧输入与常驻服务 | APK 经 ADB logcat 提供手柄矩阵和按键。 | 同时知道头显与手的位置，让控制和采集使用同一帧输入。 | Quest Browser 在 `local-floor` 读取头显和左右 Touch 的 `gripSpace`，随帧发送按键、扳机、帧号和设备时间。主机核对刚体矩阵、帧龄和追踪状态，多个会话可复用同一个输入服务。 [Quest 页面](../scripts/quest_world.html) · [输入服务](../scripts/quest_world.py) |
| USB、Wi-Fi 和重启恢复 | 提供 USB 与无线 ADB 的连接方式。 | 减少重启后手工查 IP、反复打开追踪页的步骤。 | 用登记序列号确认头显，经 USB 读取无线地址，校验无线端点，恢复 ADB 反向转发并检查浏览器前台状态。仍活跃的 WebXR 会话可复用，新会话由头显确认。 [无线连接](../scripts/connect_quest_wifi.py) · [页面恢复](../scripts/quest_world.py) |
| 颈挂和系统窗口处理 | 安装 APK，通过系统电源设置维持显示。 | 颈挂和换站位时尽量维持输入，追踪暂停时保住已经开始的录制。 | 桌面模式尝试唤醒头显并维持接近状态，输入服务退出时恢复。按会话管理开发者边界设置，可选择沿用头显原设置。系统窗口暂停追踪时，运动等待，录像记录缺口。 [头显输入](../scripts/quest_world.py) · [边界设置](../scripts/quest_boundary.py) · [会话](../scripts/quest_session.py) |
| 第一人称坐标与现场标定 | 固定的 Quest 到机械臂轴向转换。 | 人换位置或转身时，胸前前推仍应对应机器人前方。 | 从同一帧计算 `T_HG = inverse(T_WH) @ T_WG`，消除头显与双手共有的刚体移动。分别标定头显佩戴方向与两臂基座，平移符号和转腕换基独立配置。 [位姿计算](../scripts/quest_stance.py) · [头显标定](../scripts/quest_heading.py) · [基座标定](../scripts/quest_calibrate.py) |
| 按住接手与双臂分工 | A/X 启动，B/Y 停止，原版释放启动键后仍可跟随。 | 松键即可停跟随，换手位后从实际位置接手。 | 左 X 对应左 `can1`，右 A 对应右 `can0`。按下时同时记录手柄位姿和实测 TCP，松开保持。提供 1:1 理想平移与可选转腕，位置和旋转按真实采样时间做自适应低通。 [会话绑定](../scripts/quest_session.py) · [控制器](../scripts/nero_safe_teleop.py) |
| 短断流恢复 | 原版 APK 与 ROS 路线按节点使用输入。 | 区分主机收帧一时拥堵和真实丢踪，避免回来时突然追赶。 | 短时主机空窗先保持，核对源端帧时钟、序号、参考系、按键和积压后，以当前手柄和实测末端重设锚点。长断流、追踪重设或松键回到等待接手。 [输入连续性](../scripts/quest_world.py) · [控制器](../scripts/nero_safe_teleop.py) |
| 有界差分 IK 与姿态连续性 | 用 IPOPT 在 URDF 关节范围内求整组关节角，加入历史平滑项。 | 减少连续遥操中的大幅变姿，实机跟不上时控制指令的领先量。 | 默认从上次关节目标出发，以名义 50 Hz 做有界局部求解。近奇异位形加阻尼，在冗余方向偏向本场实测起始姿态。将模型范围与设备读回范围取交集，约束单步速度、关节加速度和编码器领先量。 [运动规划](../scripts/nero_safe_teleop.py) · [限值读取](../scripts/nero_limits.py) |
| 软件限位、回退与硬故障 | IK 优化受模型关节上下限约束。开启碰撞检查时，IK 节点在关节目标之后另发碰撞结果，NERO 配置默认关闭这项发布。 | 让到边界的轴可以向内退，同时拦截实测硬越界和驱动故障。 | 软件限位保留其他可达分量，局部锚点吸收裁掉的位移。下发前检查候选、配置的单臂自碰撞对、两条关节路径及最新反馈。驱动报警等硬故障锁定本场运动并保留观测。 [候选与路径](../scripts/nero_safe_teleop.py) · [反馈门控](../scripts/nero_feedback.py) · [双臂联锁](../scripts/quest_interlock.py) |
| 夹爪控制与反馈 | 食指扳机生成比例夹爪目标，官方双臂参数为 70 mm。 | 松扳机后可保持抓取或打开状态，适配本站 100 mm 行程。 | 日常跟随用本侧扳机边沿切换开合，限速发目标开度，并检查模式、量程、新鲜度和驱动故障。测量端点容差用于反馈。 [夹爪模块](../scripts/nero_gripper.py) · [执行器](../scripts/nero_safe_teleop.py) |
| 统一入口、预演与设备维护 | 通过 ROS launch 启动，使用 ROS 话题和 RViz 查看状态。 | 把日常操作和现场诊断集中在同一套入口。 | CLI 与工作台共用会话调度。每臂独立 worker，预演使用实测起点生成候选，实机模式经驱动预检与下发检查。提供保持、独立失能、只读驱动检查和条件受限的单关节清错。 [会话入口](../scripts/quest_session.py) · [驱动检查](../scripts/nero_drive_check.py) · [失能](../scripts/nero_disable.py) |
| 三路 RGB 与采集工作台 | 官方双臂 launch 提供机器人话题和 RViz。 | 采集时同时看到相机、追踪、左右臂和夹爪状态。 | 三路相机按设备身份绑定，工作台和录制进程共享 RGB 帧及主机时间戳。工作台可预览、启动采集、查看帧率和反馈，并与 CLI 共用录制状态。 [相机配置](../config/cameras.json) · [相机共享](../scripts/quest_camera_feed.py) · [工作台](../scripts/quest_dashboard.py) |
| 切条、重录与数据质量 | 固定提交的官方双臂 launch 未包含示教分条。 | 操作者可在原地继续录下一条，也能判断一条记录是否完整。 | CLI、工作台或 Quest 侧握把切条。重录保留原条并写替代关系。按主机单调时钟分别保存观测和实发命令，统计相机、手柄、编码器和命令的覆盖、缺口和有效动作。 [侧握把](../scripts/quest_record_buttons.py) · [分条与清单](../scripts/quest_episode.py) |
| 对齐回看与误差指标 | 官方流程通过实时 ROS 话题和 RViz 观察机器人。 | 离线区分手柄请求、实际下发和伺服执行之间的误差。 | 同步回看三路 RGB、映射手柄、下发目标和实测 TCP。按有效按键段重采样，对速度和加速度求导并统计轨迹误差和相关峰延迟。 [离线回看](../scripts/quest_replay.py) · [指标](../scripts/quest_metrics.py) |

### 保留的官方 ROS 2 路线

这条路继续使用官方 APK 和 IPOPT，由本机补丁改善兼容性并提供只读预演。与官方固定提交相比，厂家 `QuestArmTeleop` 目录直接改了 7 个原有文件，新增 4 个文件。新版厂家 URDF 是依赖更新。

| 修改 | 出发点 | 本机如何实现 |
| --- | --- | --- |
| `oculus_reader.py`、`buttons_parser.py` | 让 APK/logcat 连接和解析更稳定，区分新帧与缓存。 | 过滤异常矩阵和按键字段，支持设备选择、序号及单调时间，增加断流重连、退出处理和流诊断。 |
| `pub_pose.py`、`pub_delta_pose.py` | 等到真实输入和反馈再启动，便于记录按键。 | 跳过旧帧和重复帧，发布 `quest_buttons`，在启动键上升沿记录手柄与实测末端锚点。ROS 路线保留 A/X 启动、B/Y 停止语义。 |
| `arm_ik_pose_node.py`、NERO YAML、`CMakeLists.txt` | 适配新版 URDF 和安装环境。 | 新建 TCP frame 后重新构造 Pinocchio Data，校验输出关节数，锁定模型中的 `gripper`，安装预演工具和 APK。优化目标和求解器沿用原版。 |
| `teleop_nero_dryrun.launch.py`、`dryrun_feedback.py`、`dryrun_recorder.py`、`rgb_cameras.py` | 使用真实编码器和相机检查 ROS 输入到 IK 候选的链路。 | 在独立 ROS 话题中连接只读反馈、预演候选及观测记录。RGB `Source` 也被日常采集和工作台复用。 |

顺滑度研究另有原始帧采样、规划与 CAN 时间分解、候选参数预演及轨迹回放研究。右臂 10 ms 提交相位需显式开启。各候选的适用条件和实测范围见 [顺滑度实验](TELEOP_SMOOTHNESS.md)。日常流程图按默认节拍绘制。

`unitree-umi` 是本机参考项目中的设计来源。参考了 `src/unitree_umi/teleop/relative.py` 的固定锚点、`docs/COORDINATE_CONTRACT.md` 的坐标与追踪连续性、`src/unitree_umi/hardware/relative_runtime.py` 的反馈控制、`src/unitree_umi/dataset/collection.py` 的录制与回看。本站运行所需的 Quest 输入、NERO 模型、夹爪和 CAN 代码均来自本站及 AgileX 依赖，运行时无需安装或启动 `unitree-umi`。

维护时可用下面的命令查看厂商目录相对基线的补丁与嵌套依赖。新增文件也要看 `status`，它们不出现在常规 `diff` 中。

```bash
cd /home/generic/projects/Teleoperation
git -C QuestArmTeleop status --short
git -C QuestArmTeleop diff --stat HEAD
git -C QuestArmTeleop/src/agx_arm_ros diff --submodule=short HEAD
git -C pyAgxArm status --short
```
