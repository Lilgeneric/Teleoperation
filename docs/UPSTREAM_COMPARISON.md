# Teleoperation main 与 AgileX 原版逐功能对照

本报告审阅的是 `Teleoperation/main` 的提交 `f70f3313e6a364b5597629baa13c743a6d216a1f`。章节按功能组织，每项给出代码位置和解决的问题。项目的快速导航和日常操作另见[架构说明](ARCHITECTURE.md)和[操作手册](OPERATIONS.md)。

## 1. 对照基线与结论

**官方 `QuestArmTeleop` 已能操控 NERO 单臂和双臂。** 完整链路需要官方 APK、ADB、ROS 2、机器人模型、IK 和工作站 CAN。官方与本机方案都由工作站发 CAN 指令。本站另建了适合本机双臂、颈挂第一人称控制和示教采集的工作流，并维护了官方 ROS 2 路线的兼容预演。官方双臂 launch 实际存在，尽管同一版本 README 的双臂命令重复写了单臂 launch。来源见[官方 README](https://github.com/agilexrobotics/QuestArmTeleop/blob/145b80360cf2c5f2e63179086d0aab2cb563826c/README.md)和[官方双臂 launch](https://github.com/agilexrobotics/QuestArmTeleop/blob/145b80360cf2c5f2e63179086d0aab2cb563826c/src/oculus_reader/launch/teleop_double_nero.launch.py)。

| 层 | 对照结果 |
| --- | --- |
| 官方 `QuestArmTeleop`，`145b80360cf2c5f2e63179086d0aab2cb563826c` | 对官方文件逐个比较 Git 对象和文件模式。7 个文件修改，合计 +202/−59 行。另增 4 个文件，官方文件无删除。嵌套的 `agx_arm_ros` 单独核对。 |
| `agx_arm_ros`，`286633e0d2edb038ee3a1047d9feb7f614a1c076` | 93 个常规文件与该厂家提交一致。单独比较它所引用的 URDF。 |
| `agx_arm_urdf`，`f1d16e77dee9184cd26be2a4d07bffeb9666474c` | `main` 收录的 429 个文件与该厂家提交一致。相对 `agx_arm_ros` 原指针 `680fa925cd00db7e2628563d2edc5540963045de`，属于上游版本更新。 |
| `pyAgxArm`，`d90e234ba8e408cfa964b38aa9120b3131fc9f85` | 287 个文件与该厂家提交一致。CAN 调用、检查和会话策略写在本机应用层。 |
| 本机应用 | `main:scripts/` 44 个文件，另有 26 个检查和测试、11 个受版本控制的配置，以及启动环境和文档。对应功能在下文逐项列出。 |

固定版本见 [repository-versions.json](../config/repository-versions.json)。`f70f331` 是一次工作站源码导入，可核对当时各文件的实现。每项功能的引入日期未记录在该源码快照中。后续研究脚本及节拍选项另见[顺滑度实验记录](TELEOP_SMOOTHNESS.md)，本表按 `f70f331` 的控制代码统计。

```mermaid
flowchart LR
    subgraph O["官方 QuestArmTeleop"]
        O1["Quest 官方 APK"] --> O2["ADB logcat"]
        O2 --> O3["ROS 2 位姿发布与相对目标"]
        O3 --> O4["Pinocchio + CasADi/IPOPT"]
        O4 --> O5["agx_arm_ctrl"]
        O5 --> O6["CAN → NERO"]
    end
    subgraph N["Teleoperation main 日常链路"]
        N1["Quest Browser WebXR"] --> N2["ADB reverse + 常驻输入"]
        N2 --> N3["头显相对位姿 + 按住接手"]
        N3 --> N4["有界差分 IK + 下发复核"]
        N4 --> N5["pyAgxArm / SocketCAN"]
        N5 --> N6["CAN → NERO"]
        N6 --> N4
        N4 --> N7["观测与命令日志"]
        N8["三路 RGB"] --> N7
        N7 --> N9["采集工作台与离线回看"]
    end
```

## 2. Quest 输入、连接与掉线恢复

| 功能 | 官方原版 | `main` 的实现与意义 |
| --- | --- | --- |
| 输入来源 | 官方 APK 输出手柄矩阵和按键，`oculus_reader.py` 从 ADB logcat 读取，`pub_pose.py` 广播 ROS 位姿和 TF。 | **WebXR 同帧采集。** Quest Browser 在 `local-floor` 读取头显和左右 Touch `gripSpace`，带帧号、设备时间、房间标识和修订号。按键、扳机、侧握把与位姿一起发送。检查 Touch 配置、有效追踪和页面可见性，拒绝模拟位置。使头显与双手可以精确做同帧坐标变换。 [头显页面](../scripts/quest_world.html) |
| 设备绑定与传输 | 文档提供 USB 和指定 IP 的 ADB 接法，ROS 侧各自创建 reader。 | **指定物理设备。** USB 使用登记序列号，Wi-Fi 核对 Quest 的 `ro.serialno`，可经 USB 读取 DHCP 新地址。检查目标端口及本机路由，使用已授权的地址，自动模式可回退 USB。浏览器通过 ADB reverse 连接本机回环服务，服务按所有权修复转发，避免占用其他服务的端口。 [无线连接](../scripts/connect_quest_wifi.py) · [会话传输](../scripts/quest_session.py) · [输入服务](../scripts/quest_world.py) |
| 重启、颈挂与会话复用 | APK 及 logcat 随官方读取节点运行。 | **常驻服务与页面恢复。** 启动时检查 Android 开机、输入和活动服务，再唤醒并尝试重新呈现页面。已活跃的 WebXR 会话可跨遥操、采集和预演复用，WebSocket 断开时退避重连。识别边界、Wi-Fi、账号或系统向导在前台的状态并提示。默认桌面模式尝试模拟接近状态，退出输入服务时恢复。新的沉浸式会话仍受浏览器用户授权约束。 [输入服务](../scripts/quest_world.py) |
| 边界与无线抖动 | 固定提交的原版遥操包没有对应的会话管理模块。 | **按会话读取、应用和恢复 Quest 开发者边界状态**，提供保留原边界的选项。无线追踪恢复时检查是否有后台设置面板反复扫描，仅在浏览器在前台且设置面板不可见时处置已确认的后台扫描。识别系统窗口和连接状态，录像可先开始。 [边界管理](../scripts/quest_boundary.py) · [输入服务](../scripts/quest_world.py) · [会话调度](../scripts/quest_session.py) |
| 输入可信度 | APK 路径以 reader 缓存为输入。 | **帧级校验和连续性。** 主机检查有限值和刚体矩阵，校验 ACK 新鲜度、序号、设备时钟和主机收帧时间。房间重设、可见性变化、手柄丢失或头显异常会改变追踪连续性。页面限制 WebSocket 积压，防止旧姿态当成新输入。 [WebXR 数据接收](../scripts/quest_world.py) |
| 短停顿与断流 | 原版动作开关由 A/X、B/Y 控制。 | **区分主机收帧空窗与真实掉踪。** 100–300 ms 主机收帧空窗先在实测位置保持。若源头序号与采样连续、参考系一致、期间未释放或按停止键，积压降至 35 ms 以内且看到连续两帧正常节奏后，以当前手柄与实测 TCP 重新设锚。真实掉踪、长断流或参考系变化回到等待松键状态。缩短短暂停顿的人工恢复，避免追赶缓存位移。 [WorldReader](../scripts/quest_world.py) · [控制器](../scripts/nero_safe_teleop.py) |

```mermaid
flowchart TB
    O1["官方：启动 APK"] --> O2["ADB logcat 读取手柄"]
    O2 --> O3["发布 ROS 位姿与 TF"]
    N1["本机：核验 Quest 身份"] --> N2["恢复 ADB reverse 与浏览器页面"]
    N2 --> N3["WebXR 同帧采样"]
    N3 --> N4{"输入状态"}
    N4 -->|新鲜且连续| N5["提供给双臂与录像"]
    N4 -->|短时主机空窗| N6["实测位置保持，等待积压消退"]
    N6 -->|确认连续| N7["当前姿态重新设锚"] --> N5
    N4 -->|掉踪、重设或长断流| N8["保持，恢复后松键重按"]
    N6 -->|连续性失败| N8
```

## 3. 坐标、标定、按键与夹爪

TCP 是夹爪工具中心点，IK 是把目标 TCP 位姿转换成关节目标的计算。

| 功能 | 官方原版 | `main` 的实现与意义 |
| --- | --- | --- |
| 控制参考系 | `pub_pose.py` 做固定坐标换基。相对目标用启动手柄姿态、当前手柄姿态和 TCP 基准组成。 | **第一人称相对位姿。** 同帧计算 `T_HG = inverse(T_WH) @ T_WG`，再映射到本臂基座。头显与双手一起走动或转身时，共同的刚体变换抵消。颈挂设备相对胸口晃动仍会进入测量。 [共享位姿函数](../scripts/quest_stance.py) |
| 安装与现场标定 | 固定 launch 参数设轴向和手臂接口。 | **分离机器人安装与头显安装。** `calibrate` 在两臂失能、CAN 只读时采集外展、下移、前推三段双手动作，结合安装 xacro、重力、姿态快照和 FK 拟合基座映射，验角残差并保存原始记录。运行时核对安装文件哈希和旋转矩阵。 [基座标定](../scripts/quest_calibrate.py) · [安装 xacro](../config/dual_nero.xacro) · [基座结果](../config/quest_axes.json) |
| 操作者方向与符号 | 依赖原版固定换基和控制器坐标。 | **头显安装标定及平移符号。** `align` 使用右 B 标记前推，结合胸前手柄横轴和重力估计前方，保存头显安装方向。右、上、后三轴经本臂安装矩阵换基，三个平移符号独立于旋转。本站立柱轴为前推 −X、右移 +Y、上抬 +Z。 [头显标定](../scripts/quest_heading.py) · [平移符号](../config/quest_translation.json) |
| 按键和双臂分工 | 左 X / Y、右 A / B 分别启动和停止同侧臂，接口名 `can_left`、`can_right`。A/X 释放后原版仍保持已启动状态。 | **按住跟随。** 左 X → 左 `can1`、右 A → 右 `can0`。每次按下同时记录当前手柄和新鲜实测 TCP，松开立即保持，Y/B 停止。首次接手或真实输入中断后先看到松键。双臂可同时跟随。 [会话绑定](../scripts/quest_session.py) · [接手状态](../scripts/nero_feedback.py) · [控制器](../scripts/nero_safe_teleop.py) |
| 位置、转腕和抖动 | 固定换基后发布相对六维末端目标。 | **位置与转腕分别映射。** 理想平移 1:1，默认保持按下时的 TCP 姿态，`--rotation` 叠加相对转腕。旋转用独立换基，转腕不会旋转平移方向。按真实采样间隔做位置和 SO(3) 自适应低通，截止频率 6–22 Hz，按键和扳机独立处理。 [位姿映射](../scripts/quest_stance.py) · [滤波与锚点](../scripts/nero_safe_teleop.py) |
| 夹爪 | 双臂 launch 以 70 mm 为最大范围。扳机单独生成只含夹爪关节的 `JointState` 消息，与 IK 的关节目标使用同一侧控制话题。 | **夹爪跟随和保持独立检查。** 按住本侧跟随键时，食指扳机收爪，松扳机张爪。目标 0–100 mm。常规 `device` 在通过反馈和扳机复核后直接映射宽度，旧 `baseline` 的应用层夹爪规划还含速度、加速度与制动。两者都检查宽度模式、反馈新鲜度和故障，`device` 另核对设备读回量程。本站 100 mm 配置接受 −0.100～100.500 mm 的编码器端点读值，指令范围仍为 0–100 mm。 [夹爪模块](../scripts/nero_gripper.py) · [设备量程读取](../scripts/nero_limits.py) |

```mermaid
flowchart LR
    O1["官方手柄位姿"] --> O2["固定换基"]
    O2 --> O3["A/X 启动，相对启动手柄生成目标"]
    O3 --> O4["B/Y 停止"]
    N1["本机同帧头显与手柄"] --> N2["手柄转到头显坐标"]
    N2 --> N3["A/X 按下，锚定手柄与实测 TCP"]
    N3 --> N4["1:1 平移，可选转腕"]
    N3 --> N5["同侧扳机夹爪"]
    N4 --> N6["松键保持，下次从当前位置接手"]
    N5 --> N6
```

## 4. IK、伺服下发、反馈保护与驱动恢复

**详细算法见 [NERO 逆运动学实现详解](IK_COMPARISON.md)。** 包含官方 IPOPT 的实际 NERO 权重、本机有界差分 IK 的关节箱与残差、发前复检及软件限位恢复流程图。

| 功能 | 官方原版 | `main` 的实现与意义 |
| --- | --- | --- |
| IK 数学 | Pinocchio 建模，CasADi/IPOPT 优化整个位姿，代价含位置、姿态、零姿态正则及上一解平滑项。使用关节边界和历史解热启动，可在发布关节目标后另行发布自碰撞结果。 [官方 IK](https://github.com/agilexrobotics/QuestArmTeleop/blob/145b80360cf2c5f2e63179086d0aab2cb563826c/src/oculus_reader/scripts/arm_ik_pose_node.py) | **有界差分 IK。** 从上次下发关节起步，名义周期 20 ms、每周期最多三次局部迭代。对 Pinocchio Jacobian 做阻尼最小二乘，超过单步箱约束时用 BVLS；以工具长度统一旋转与平移的量级。奇异方向增强阻尼，零空间偏向本场实测起始姿态，随关节偏离增加权重，减少无必要的大幅翻肘。 [DeviceEnvelope](../scripts/nero_safe_teleop.py) |
| 速度及实际可达性 | 应用 IK 使用模型关节范围，运动由 ROS 驱动执行。 | **使用现场读回边界。** 将设备关节范围与 URDF 求交。关节速度、关节加速度和法兰线速度读回后参与步进，关节目标最多领先实测约两控制周期。限制实际候选的 FK 位移，并检查实测关节和上条目标到候选的插值路径。默认普通 `MOVE_J` 设为 100%，代表控制器百分比。法兰加速度和角速度等读回另作记录。默认 `device` 使用可达范围，旧 300/100 mm 半径与慢速参数留在 `baseline`。 [设备参数读取](../scripts/nero_limits.py) · [范围和路径](../scripts/nero_safe_teleop.py) |
| 接近限位和不可达目标 | 求解器约束整体目标的关节解。 | **保留可达运动分量。** 分辨哪些关节正向上下限继续推，受限轴不再向外，其余关节可贡献仍可达的运动。局部锚点吸收被裁掉的残量，只在手向内移动时按上限补偿，停手时避免追赶。可选姿态窗口限制相对本场起始姿态的偏离，小范围验向具有独立的垂直或水平边界。 [ClutchReference 与 DeviceEnvelope](../scripts/nero_safe_teleop.py) |
| 反馈新鲜度 | ROS 节点订阅 TCP、关节反馈，驱动节点自身有设备控制逻辑。 | **以 CAN 内核接收时戳审视缓存。** 组合控制器状态、四组关节帧、七轴驱动和夹爪，限制反馈年龄与组间时间差。反馈门控对状态、关节、驱动帧分别使用 200、150、500 ms 的软门槛，四组关节帧的跨度上限 50 ms，硬门槛 500 ms。包含主机挂起经过的时钟也参与超时判断。短时 CAN 反馈暂停出点，稳定恢复后必须重新接手，硬超时锁存。 [反馈门控](../scripts/nero_feedback.py) |
| 提交前复核与通信 | ROS 控制话题进入 `agx_arm_ctrl`。 | **明确授权每次发送。** 规划后重新核对新输入、按键、反馈、故障和目标期限。反馈改变时可按新领先范围缩短同一路段，过期方案作废。Python 直接经 `pyAgxArm` 和 SocketCAN 送普通 `MOVE_J`，发帧守卫核对作用域、模式和实发载荷，并保留审计。看门狗、停止文件、互斥锁和控制会话前后检查避免多进程抢控制或挂起后发送旧命令。 [执行器与 CommandGuard](../scripts/nero_safe_teleop.py) · [只读 CAN 入口](../scripts/nero_readonly.py) |
| 启动 / 停止 / 恢复 | 使用官方 launch 和 ROS 驱动流。 | **明确的使能、保持和失能。** 运行前被动检查两侧选定驱动和夹爪，启动前再确认，按实测位姿建立保持。已使能臂需要前一保持记录和实测姿态验证才可接手。停止后保留位置控制，另提供确认承托后的失能与反馈复核。预演生成候选目标但不发运动或使能。 [会话](../scripts/quest_session.py) · [驱动预检](../scripts/nero_drive_check.py) · [失能](../scripts/nero_disable.py) |
| 碰撞和故障 | NERO YAML 默认关闭自碰撞发布。开启时，原版 IK 在关节目标发布后检查配置的自碰撞对，将结果发到独立话题。 | **软件目标拒绝与硬故障分开。** 几何模型拦截配置的单臂自碰撞对，未覆盖桌面、线缆和双臂互撞。驱动碰撞、实测硬越界或异常 worker 触发共享首故障记录，约束两臂的运动输出并保留观测。启动预检可以提示已失能但仍锁存的碰撞。对满足条件的单关节提供显式清错，回读并确认全臂及夹爪仍失能。 [首故障监控](../scripts/nero_faults.py) · [双臂联锁](../scripts/quest_interlock.py) · [单关节恢复](../scripts/nero_drive_check.py) |

```mermaid
flowchart TB
    O1["官方：相对 TCP 目标"] --> O2["整姿态 IPOPT，约束关节"]
    O2 --> O3["ROS joint_states → agx_arm_ctrl"]
    O3 -.-> O4["另发布自碰撞结果"]
    N1["本机：理想 TCP 目标"] --> N2["设备读回 + 当前反馈 + 上次关节指令"]
    N2 --> N3["有界差分 IK，求下一小步"]
    N3 --> N4{"目标和提交前检查"}
    N4 -->|有可达部分| N5["普通 MOVE_J，审计后下发"]
    N5 -->|编码器回读| N2
    N4 -->|本周期受限或过期| N6["缩短或丢弃候选，继续收输入"]
    N6 --> N2
    N4 -->|硬故障| N7["本场双臂运动锁定，保留观测"]
```

## 5. 采集、工作台与回看

固定提交的官方双臂 launch 提供 ROS 话题和 RViz，应用层可另接工具。三相机 episode、网页工作台及以下质量检查来自本机项目。

| 功能 | `main` 改进及意义 |
| --- | --- |
| 统一入口与会话所有权 | **CLI、工作台和控制进程共用会话。** `quest_session.sh` 统一环境，`quest_session.py` 调度遥操、采集、预演、使能保持、停止、切条、重录、标定、连接、只读检查和回看。每臂独立 worker，进程锁限制并发控制，本机 Unix socket 协调会话动作。录制单臂也可保留另一臂观测。 [会话入口](../scripts/quest_session.py) |
| 三相机固定映射与共享 | **按设备身份绑定三路 Orbbec Dabai DC1。** 用稳定的 `/dev/v4l/by-id`，按 MJPG 320×240、10 Hz 采集，关闭动态曝光帧率。主机读到完整 JPEG 时记单调时间。相机编号对应序列号，物理视角尚未标注。工作台和 recorder 共享相机所有权、帧号和时间戳。相机错误或超过 1 秒无新帧会锁住该录制会话运动，其余流继续保存。 [相机配置](../config/cameras.json) · [采集共享](../scripts/quest_camera_feed.py) |
| 开拍条件和缺口 | 三路相机就绪即可开拍，头显连接和追踪在后台准备。系统窗口、掉踪、重同步或驱动故障期间，运动按控制状态保持或锁定，录制继续写可用流并保留缺口。 [会话](../scripts/quest_session.py) · [清单](../scripts/quest_episode.py) |
| 站在场地内切条 | **CLI、工作台和 Quest 侧握把管理同一条记录。** `next` 保存当前条并打开新条，`redo` 标记旧条已重录并保存原数据。左右侧握把分别保存和重录，需要双手可见、X/A/Y/B 松开、侧握把互斥，在主机接收和 Quest 时间上都长按约 0.7 秒。工作台核对会话和条目编号，避免过时页面操作新条目。 [手柄手势](../scripts/quest_record_buttons.py) · [工作台](../scripts/quest_dashboard.py) |
| 时间轴与数据分流 | **按主机单调时钟切分和排序。** 记录 Quest 收帧、编码器测量和提交时间，保留边界、每臂原始日志及索引。观测包含三路 RGB、头与双手、按键、关节角、FK 末端与夹爪反馈。命令包含实际下发臂目标、夹爪目标和保持，预演候选保存在原始审计流。 [分条与格式](../scripts/quest_episode.py) |
| 质量检查 | 校验 JPEG 解码和尺寸，统计各流起止、计数、采样率、最大缺口、Quest 覆盖、公共时间段及其中实际下发数量，保存联锁与重录标记。能区分有图像但没有有效示教、控制有效但相机缺帧等情况。 [清单统计](../scripts/quest_episode.py) |
| 监视与录制前端 | **三路实时画面与状态同屏。** 遥操和采集默认启动或复用工作台，可关闭自动启动；显示相机帧率、Quest 追踪及帧龄、接手与重同步、实测和目标、夹爪、规划及 CAN 耗时，支持预演／实机录制、切条、重录、停止与浏览记录。 [后端](../scripts/quest_dashboard.py) · [页面](../scripts/workstation/index.html) |
| 离线回放与量化 | **用保存的 episode 重现时序。** 三路 JPEG 与映射手柄、实发目标 FK、实测 TCP 同轴播放，兼容旧格式。按持键片段 50 Hz 重采样，排除超过 120 ms 的缺口；9 点二阶 Savitzky–Golay 求速度和加速度，输出 RMSE 和相关峰估计延迟，记录各流实际采样率。 [回看](../scripts/quest_replay.py) · [播放器](../scripts/quest_player.html) · [指标](../scripts/quest_metrics.py) · [绘图](../scripts/quest_plot.py) |

```mermaid
flowchart LR
    O1["官方 ROS 位姿、目标和反馈"] --> O2["ROS 话题与 RViz"]
    N1["本机三路 RGB"] --> N4["按主机时间写 episode"]
    N2["WebXR 位姿、按键与双臂反馈"] --> N4
    N3["实际下发命令"] --> N4
    N0["CLI、工作台或侧握把切条"] --> N4
    N4 --> N5["observations + JPEG"]
    N4 --> N6["commands + manifest"]
    N5 --> N7["离线同步回看与误差统计"]
    N6 --> N7
```

## 6. 部署、维护和测试

| 功能 | `main` 改进及意义 |
| --- | --- |
| 工作站环境 | `activate_quest.sh` 加载本机隔离环境和 ROS overlay，限制数值库线程。另保留 `activate.sh` 给 SDK 诊断。锁定 Conda、pip、SDK 和厂家提交。常用控制链使用 Pinocchio、SciPy、SDK 和厂家 URDF，ROS overlay 仍供模型定位及官方兼容路线使用。 [现行环境](../activate_quest.sh) · [SDK 环境](../activate.sh) · [版本锁](../config/) |
| 权限和传输运维 | 项目 ADB 包装及本机密钥、Quest USB udev 规则、CAN 只读预检和 1 Mbit/s 接口配置。可按登记身份确认并恢复单个 USB-CAN 转接器；接口恢复不发送运动命令。 [USB 设置](../scripts/setup_quest_usb.sh) · [ADB](../scripts/adb.sh) · [CAN 配置](../scripts/configure_can.sh) · [USB-CAN 恢复](../scripts/recover_can_usb.py) |
| 现场诊断与兼容启动 | CAN 探针区分被动监听与允许的固件查询。提供驱动故障取证、Quest 按键诊断和独立夹爪识别。保留历史小范围启动、ROS 预演和只读观测入口，用于复现历史实验。 [CAN 探针](../scripts/nero_readonly.py) · [驱动诊断](../scripts/diagnose_drive_fault.py) · [按键诊断](../scripts/diagnose_quest_buttons.py) · [夹爪识别](../scripts/identify_gripper.py) |
| 回归与烟测 | `checks/` 覆盖 CAN 启动及故障、反馈和夹爪、位姿跟随与限位、方向和松键、输入恢复、会话切条、前端和零输出检查。独立工具可做相机、ROS IK 和全链路烟测，检验记录回放、历史采集整理、反馈负载和旧工作包络。 [检查目录](../checks/) |
| 工程资料和迁移 | 版本锁、相机配置和双臂基座标定纳入源码；本机设备登记、运行态、历史 HOLD 引用、环境、构建产物及录制资产留在工作站。历史参数和验收命令归档，新检出需另备工作站环境和现场记录。 [忽略规则](../.gitignore) · [操作手册](OPERATIONS.md) · [历史索引](archive/) |

## 7. 保留的官方 ROS 2 路线逐文件改动

下表列齐相对官方 `145b803` 的 **7 个修改文件和 4 个新增文件**。厂家真实控制 launch 和新增 ROS 零运动预演是不同入口。

| 文件 | 相对官方的改动及作用 |
| --- | --- |
| [oculus_reader.py](../QuestArmTeleop/src/oculus_reader/scripts/oculus_reader.py) | 支持 `QUEST_IP`、指定 USB 序列号和可诊断的无线错误；查找源码或 ROS share 安装路径的 APK；以锁协调多个节点启动，解析 Activity 状态并复用 APK；按 tag 读取 logcat，检测 EOF 或异常后重连，有限等待退出；容忍不同 tag 格式，过滤解析失败、非 16 元素或非有限矩阵；提供有效帧序号、单调时刻、包回调、无效包和重连计数。用于旧 APK 路线的连接、有效性与诊断。 |
| [buttons_parser.py](../QuestArmTeleop/src/oculus_reader/scripts/buttons_parser.py) | 清理按键字段两侧空白，避免合法键名因格式差异失配。 |
| [pub_pose.py](../QuestArmTeleop/src/oculus_reader/scripts/pub_pose.py) | 跳过超过 0.3 秒或重复序号的输入；额外发布带输入序号的 `quest_buttons` JSON；调整 SIGINT 和节点清理。用于关联按键、姿态及预演记录。 |
| [pub_delta_pose.py](../QuestArmTeleop/src/oculus_reader/scripts/pub_delta_pose.py) | 等待手柄和 TCP 首帧；丢弃过期 APK 数据并要求新的启动按压上升沿；按下时同时采手柄与实测 TCP 基准；调整 SIGINT 和 ROS 退出清理。此处仍用启停语义。 |
| [arm_ik_pose_node.py](../QuestArmTeleop/src/oculus_reader/scripts/arm_ik_pose_node.py) | 添加 TCP frame 后重建 Pinocchio Data；在启动时核对输出关节名的数量与 IK 维数；用有限等待处理 SIGINT 和退出。优化代价与 IPOPT 求解沿用原版。 |
| [arm_ik_pose_node.nero.yaml](../QuestArmTeleop/src/oculus_reader/config/arm_ik_pose_node.nero.yaml) | 将新版 URDF 中名为 `gripper` 的关节加入锁定列表，防止夹爪参与七轴 IK。 |
| [CMakeLists.txt](../QuestArmTeleop/src/oculus_reader/CMakeLists.txt) | 安装反馈、记录和 RGB 程序，并将 APK 放入包 share，支持从安装环境查找 APK。 |
| [teleop_nero_dryrun.launch.py](../QuestArmTeleop/src/oculus_reader/launch/teleop_nero_dryrun.launch.py) | 新增双臂只读反馈、IK 候选、记录及 RGB 节点，放在独立诊断话题，无真实硬件控制节点。 |
| [dryrun_feedback.py](../QuestArmTeleop/src/oculus_reader/scripts/dryrun_feedback.py) | 新增带 CAN 查询白名单的 NERO 反馈发布，识别固件，读取关节、夹爪和健康状态，以工具偏置计算 TCP。 |
| [dryrun_recorder.py](../QuestArmTeleop/src/oculus_reader/scripts/dryrun_recorder.py) | 新增 ROS 预演日志、JPEG 和采集清单，记录手柄、候选目标和反馈。观测模式把外部实发控制与 ROS 候选区别标记，可用独立整理脚本关联。 |
| [rgb_cameras.py](../QuestArmTeleop/src/oculus_reader/scripts/rgb_cameras.py) | 新增 V4L2 MJPG 读取、完整帧时间戳和 ROS 压缩图像发布。其 `Source` 也用于日常工作台和采集。 |

```mermaid
flowchart LR
    O1["官方 APK"] --> O2["官方 ROS 位姿与 IK"]
    O2 --> O3["agx_arm_ctrl → 真机 CAN"]
    N1["保留 APK，增加流诊断"] --> N2["ROS 位姿、按键、双锚点"]
    N2 --> N3["兼容 IK，修正模型数据"]
    N4["NERO CAN 只读反馈"] --> N2
    N3 --> N5["零运动记录器"]
    N4 --> N5
    N6["RGB Source"] --> N5
    N6 --> N7["本机主线工作台与采集"]
```

### 厂家依赖更新

`agx_arm_ros` 自身文件与 `pyAgxArm` 均对应各自固定提交。实际变化是 `agx_arm_ros` 收录了新版厂家 URDF 源码。两个厂家 URDF 提交之间 **新增 265 个文件、修改 3 个文件**，包括纯 URDF 展开、单自由度夹爪与从动手指、NERO 法兰、夹爪和 Revo2，以及 Piper、Piper H/L/X 的末端配置、J6 限位和连杆惯性。本站主要用 NERO 及工具模型，其余型号随厂家依赖带入。 [厂家 URDF 变更](https://github.com/agilexrobotics/agx_arm_urdf/compare/680fa925cd00db7e2628563d2edc5540963045de...f1d16e77dee9184cd26be2a4d07bffeb9666474c) · [厂家 SDK](https://github.com/agilexrobotics/pyAgxArm/tree/d90e234ba8e408cfa964b38aa9120b3131fc9f85) · [厂家 ROS 驱动](https://github.com/agilexrobotics/agx_arm_ros/tree/286633e0d2edb038ee3a1047d9feb7f614a1c076)

## 8. 可复核的源码覆盖

下表逐一对应 `main` 的 44 个应用文件，包含诊断和兼容入口。

| 功能章节 | 应用文件 |
| --- | --- |
| 2 输入与恢复 | `quest_world.html`、`quest_world.py`、`connect_quest_wifi.py`、`quest_boundary.py` |
| 3 坐标与操作 | `quest_stance.py`、`quest_heading.py`、`quest_calibrate.py`、`nero_gripper.py` |
| 4 控制与设备保护 | `nero_safe_teleop.py`、`nero_feedback.py`、`nero_faults.py`、`nero_limits.py`、`nero_drive_check.py`、`nero_readonly.py`、`nero_disable.py`、`quest_interlock.py` |
| 5 入口和采集 | `quest_session.sh`、`quest_session.py`、`quest_camera_feed.py`、`quest_episode.py`、`quest_record_buttons.py` |
| 5 工作台与回看 | `quest_dashboard.py`、`workstation/index.html`、`workstation/app.css`、`workstation/app.js`、`quest_player.html`、`quest_replay.py`、`quest_metrics.py`、`quest_plot.py` |
| 6 传输与诊断 | `adb.sh`、`setup_quest_usb.sh`、`check_can_transport.py`、`configure_can.sh`、`recover_can_usb.py`、`check_connection.sh`、`diagnose_drive_fault.py`、`diagnose_quest_buttons.py`、`identify_gripper.py` |
| 6 兼容入口 | `start_dryrun.sh`、`start_observation.sh`、`start_quest_control.sh`、`start_quest_follow.sh`、`start_safe_teleop.sh`、`start_wifi_dryrun.sh` |

### 已提交的 11 个配置文件

| 配置 | 用途 |
| --- | --- |
| `70-quest-teleoperation.rules` | 给已识别的 Meta USB 设备配置工作站访问权限。 |
| `cameras.json` | 三个相机的稳定设备路径、序列号、图像格式和帧率。 |
| `dual_nero.xacro`、`quest_axes.json`、`quest_translation.json` | 双臂在立柱上的安装关系、基座坐标配准和三个平移方向的符号。 |
| `live_site.json` | 本机旧式小包络的现场参数和运动禁止条件。 |
| `quest-conda-explicit.txt`、`quest-conda-local-explicit.txt`、`quest-pip-requirements.lock.txt`、`sdk-requirements.lock.txt` | 记录 Quest、ROS 和 SDK 的工作站依赖。 |
| `repository-versions.json` | 固定四个厂家源码版本。 |

工作区带有后续实验时，可用下列命令读取报告对应的两侧源码。父仓以普通文件快照收录厂商目录，在原工作站内另保留两个厂家仓库的 Git 元数据。

```bash
git show f70f331:QuestArmTeleop/src/oculus_reader/scripts/arm_ik_pose_node.py
git -C /home/generic/projects/Teleoperation/QuestArmTeleop show 145b803:src/oculus_reader/scripts/arm_ik_pose_node.py
```
