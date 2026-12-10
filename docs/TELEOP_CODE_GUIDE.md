# Quest 2 × OPEN NERO 顺滑度分支维护指南

本文以 `main` 和 `teleop-smoothness` 分支的共同起点 `f70f331` 为比较基准。该版本已包含本站的 Quest 浏览器输入、1:1 映射、有界逆运动学和三路录像。`--profile baseline` 是程序内的历史对照模式。厂家 APK、ROS 2、IPOPT 的原版流程见[系统架构](ARCHITECTURE.md#官方原版与本机流程对照)。日常操作和完整实验日志分别见[操作手册](OPERATIONS.md)和[顺滑度实验记录](TELEOP_SMOOTHNESS.md)。

- [日常默认参数](#当前选用的遥操策略)
- [顺滑功能、目的和实现](#顺滑功能总览)
- [模块入口与职责](#代码结构与维护入口)
- [实时流程与逐项改进](#实时控制怎样运行)
- [离线实验、实机回放与回位](#实验回放与异常恢复)
- [实测证据及复验范围](#本轮证据怎么读)
- [变更清单、回归与归档](#维护与归档)

## 当前选用的遥操策略

日常遥操使用 `device`，50 Hz 名义控制周期，取最新可用的 Quest 帧，保留 6–22 Hz 随速度变化的手柄滤波、每拍最多三次有界差分 IK、设备读回的关节运动约束、完整模型碰撞检查和两臂 0 ms 提交相位。需要转腕时传入 `--rotation`。左 X 驱动 `can1`，右 A 驱动 `can0`，平移理想增益为 1:1。松键、追踪失效、停止键、反馈异常和急停走既有保持与联锁路径。首帧截期和反馈前导修复走同一个日常入口。

开启 `--rotation` 时，关节距规划边界约 10° 内会逐步优先跟随较快的平移，并利用冗余关节方向增加边界余量。平移需求从 40 到 160 mm/s 渐进调节转角权重。起点和腕姿决定实际可达的位移，触及可达边界时继续使用目标投影。实验回放支持 `limit-aware-translation` 配置。 [两段偏差复现及双臂留出验证](../reports/quest_limit_tracking_20261209/results.json)

日常跟随在驱动和模型的关节硬限内保留约 5° 余量，TCP 和关节目标步进使用启动时的设备速度回读值。操作者可按需相对本场实测起点设置 TCP、模型连杆点或单关节的偏移范围。指定 TCP 和模型连杆范围时，`LinkTravelLimit` 用网格包围盒的八个角点检查位移，并给关节插值中的弧线留出余量。规划和提交前的编码器复核共用这项检查。软件边界沿用投影后的手柄锚点，回拉可继续跟随。研究批次沿用各自的审核范围。 [软件工作区和操作参数](OPERATIONS.md#先预演再上电跟随或采集)

日常夹爪跟随用本侧食指扳机切换开合，首按打开、次按闭合，松扳机保持选中的开度。夹爪宽度指令的速度上限为 1,000 mm/s。松开 X/A 或退出跟随时，夹爪保持当时的实测开度。 [夹爪操作](OPERATIONS.md#先预演再上电跟随或采集)

### 顺滑功能总览

| 核心功能 | 目的 | 作用 | 实现和使用范围 |
| --- | --- | --- | --- |
| 1:1 接手和自适应滤波 | 慢移稳、快移跟手 | 减少手抖，松键换手位后从实测末端接续 | 按 X/A 保存同帧手柄和编码器 TCP 锚点，以 1:1 映射平移。按 Quest 采样时间做 6–22 Hz 位姿滤波。经对照保留为日常策略。 |
| 有界连续 IK | 保持关节姿态连续，兼顾平移和转腕 | 减少大幅翻姿与复杂动作的姿态误差 | 在原有关节姿态附近做带阻尼、有界的差分求解。日常保留每拍最多三次。一次 IK 在混合和转腕留出段增加误差。 [原始留出](TELEOP_SMOOTHNESS.md#2026-12-07-0739-正式零运动基准) |
| 起步、停手与反向 | 降低速度突变 | 减少起步冲击、停手拖尾和反向跳变 | 用设备读回的关节加速度约束每拍速度变化，再把步长约束在当前目标方向。日常沿用。 |
| 软限位投影与回拉 | 在边界上保留可执行运动 | 手拉回可达区域时可以继续跟随 | 投影到仍可达的目标并更新局部锚点，向内移动时有限回补。新增可选 TCP 和整臂扫掠范围。 |
| 关节边界附近优先平移 | 快移同时转腕时尽量跟住位移 | 降低转腕和平移在腕轴边界的冲突，个别姿态会增加转角误差 | 普通 `--rotation` 日常启用。在距规划边界约 10° 内渐进降低腕姿权重，最低 25%，并用冗余方向留出关节余量。 |
| 编码器前导和提交前复查 | 在机械臂落后时防止目标持续累积 | 临界姿态可缩短步长继续跟随，减少边界数值误停 | 规划和提交使用同一前导边界及容差。提交前重读编码器，按已检查线段裁短目标。日常生效。 |
| 短断流保持与重锚 | 避免收帧恢复后突然追赶 | 暂停后从当前手柄和实测末端接续 | 核对帧序、双时钟、按键和积压。首帧截止后的恢复复用已有重锚流程，真实丢踪继续按新接手条件处理。 |
| `MOVE_J` 首帧截期 | 拦截主机停顿后失效的目标 | 零帧超期目标走受控保持或重锚 | `CommandGuard` 在首条 CAN 目标帧发送前再查 40 ms 截期，阶段审计区分已开始发送的情况。日常生效。 |
| 几何检查复用 | 减少候选与提交门的计算时间 | 降低几何计算占满周期的机会 | 相同姿态复用、相邻连杆证明和回放网格位移证书分别验证。日常默认完整网格，相邻证明可显式启用。 [路径校验对照](TELEOP_SMOOTHNESS.md#后台审计固定时的路径校验开销) |
| 固定提交相位和双臂调度 | 降低发点抖动和两臂争用 | 部分右臂片段更均匀，同时增加受控等待 | 日常两臂默认 0 ms，右臂可启用 10 ms。双臂研究回放用共钟、分臂放行，提前 8 ms 做可提前的准备。 [双臂实验](TELEOP_SMOOTHNESS.md#l2r2-共钟逐臂范围) |
| 整段平滑和局部重定时 | 减少长程回放的急加减速与姿态绕行 | 在困难段放慢、容易段提速，按同一录制相位比较 | 以整段连续 IK、关节平滑和局部时钟构造独立的限速回放。定频插值和 Ruckig 的延迟、误差、拖尾在候选对照中留证。 [回放实验](TELEOP_SMOOTHNESS.md#长程关节路径和回放时钟) |
| 同轴审计及 A/B | 区分输入、规划、下发和反馈瓶颈 | 能量化响应、跟踪、拖尾和跃度，并确认改动影响的阶段 | 记录 Quest、主机、IK、CAN 和反馈时钟。复用同一录制与起点做离线、零运动和匹配实机对照。线程分发、后台审计和缓存按覆盖条件比较。 [时间轴](TELEOP_SMOOTHNESS.md#实机时间轴) |

```bash
# USB 零运动预演，先核对追踪、反馈和安全状态
./scripts/quest_session.sh teleop --profile device --transport usb --arms both --preview --rotation

# 日常双臂遥操，现场净空已核对
./scripts/quest_session.sh teleop --profile device --transport usb --arms both --site-clear --rotation

# 记录同一版实时控制的原始输入和主机阶段时间
./scripts/quest_session.sh record --profile device --transport usb --arms both --site-clear --rotation --capture-baseline
```

## 代码结构与维护入口

| 路径或符号 | 职责 | 修改时从哪里检查 |
| --- | --- | --- |
| [quest_session.sh](../scripts/quest_session.sh) → [quest_session.py](../scripts/quest_session.py) | 统一命令行、会话锁、驱动预检、工位和相机准备、启动或收尾双臂进程 | 改启动参数、预演、录像或停止时，检查 CLI 向 worker 传参和 `session.json`。 |
| [quest_world.html](../scripts/quest_world.html) → [quest_world.py](../scripts/quest_world.py) | Quest WebXR、常驻接收、位置质量、原始帧及 `WorldReader` | 改追踪或时钟时，先看 `input-status`，用原始帧和 `checks/test_quest_stream.py` 检查真实松键、丢踪和恢复。 |
| [quest_stance.py](../scripts/quest_stance.py)、[quest_heading.py](../scripts/quest_heading.py)、[quest_calibrate.py](../scripts/quest_calibrate.py) | 头显相对坐标、佩戴朝向、两臂基座标定 | 改映射时，核对 `quest_axes.json`、`quest_translation.json`、本机标定及左 X／右 A。 |
| [nero_safe_teleop.py](../scripts/nero_safe_teleop.py) 的 `GripFilter`、`ClutchReference`、`DeviceEnvelope`、`Model`、`CommandGuard` | 滤波、接手、限步逆解、模型几何和 SDK 发送门禁 | 改控制算法时，先用 `--print-config` 读有效参数，再跑离线和零运动，最后核对实发目标和编码器。 |
| [nero_limits.py](../scripts/nero_limits.py)、[nero_feedback.py](../scripts/nero_feedback.py)、[nero_drive_check.py](../scripts/nero_drive_check.py)、[nero_gripper.py](../scripts/nero_gripper.py)、[quest_interlock.py](../scripts/quest_interlock.py) | 设备约束、反馈年龄、驱动状态、夹爪和跨臂故障锁存 | 改反馈或保护，核对被动回读、软保持、硬故障、部分 CAN 提交和 STOP。 |
| [quest_episode.py](../scripts/quest_episode.py)、[quest_dashboard.py](../scripts/quest_dashboard.py)、[quest_replay.py](../scripts/quest_replay.py) | SDK 控制外的观测、录像归档、工作台和离线回看 | 改采集时查 `observations.jsonl`、`commands.jsonl`、相机索引和 `manifest.json`。 |
| [auto_research_teleop.py](../scripts/auto_research_teleop.py)、[quest_research_batch.py](../scripts/quest_research_batch.py)、[quest_bimanual_live.py](../scripts/quest_bimanual_live.py) | 离线候选、单臂研究批次、双臂共钟实机入口 | 路径生成、指标、调度、资格和回位各有模块，见下文实验索引。 |

## 实时控制怎样运行

```mermaid
flowchart TB
    subgraph Base["共同基线 f70f331 · 日常链路"]
        direction TB
        B1["Quest WebXR 房间位姿、按键、帧时间"] --> B2["常驻接收服务和反馈"]
        B2 --> B3["按键建锚、手柄滤波"]
        B3 --> B4["有界差分 IK、网格路径检查"]
        B4 --> B5["提交前复核 → SDK MOVE_J"]
        B5 -.-> B2
    end
    subgraph Current["teleop-smoothness · 日常链路"]
        direction TB
        C1["同一 WebXR 输入，加回调、发送、ACK 时间"] --> C2["主机接收与双臂 Reader 时间同轴"]
        C2 --> C3["同一 1:1 锚点、滤波和三次 IK"]
        C3 --> CW["靠近边界的混合动作优先平移，按需检查整臂位移"]
        CW --> C4["统一反馈前导边界，最新编码器、输入和几何复核"]
        C4 --> C5{"首条 CAN 目标帧仍在截期内"}
        C5 -->|是| C6["MOVE_J，记提交和反馈时间"]
        C5 -->|否| C7["本拍作废，实测 HOLD，按状态恢复"]
        C6 -.-> C2
        C2 --> C8["可选原始帧与阶段审计"]
        C6 --> C8
    end
```

`quest_session.py` 启动每臂一个 `nero_safe_teleop.py` 进程。主机 USB 或 Wi-Fi ADB 将 Quest 浏览器的 WebSocket 转到本机。`quest_world.py` 用 ACK 及参考系状态验证包，`WorldReader` 分发同一帧的头显和双手。手柄在头显坐标下为 `inverse(T_WH) @ T_WG`。按 X/A 时保存手柄位姿、当前编码器的 TCP 位姿和用于连续求解的关节状态。平移目标为 `p_anchor + M @ (p_hand - p_hand_anchor)`，方向矩阵由本站标定给出。启用转腕时，`B @ R_hand @ R_hand_anchor.T @ B.T @ R_tcp_anchor` 将相对旋转叠加到 TCP 上。滤波在位姿上进行，按键边沿和追踪状态独立读取。

`DeviceEnvelope` 从上个接受的关节目标求下一小步，以 TCP 误差和雅可比构造阻尼最小二乘。接近奇异位形加大阻尼，七轴零空间偏向接手姿态。可行箱取设备及模型关节限位、速度步长、实测角度加减两拍允许前导和可选姿态窗口的交集。普通最小二乘超箱时使用 BVLS。随后限制关节加速度、TCP 步幅并验证插值路径。目标超出软件可达范围时投影到可达方向，接手逻辑限制回补，正常加速度斜坡保留当前目标。滤波、求解和限位解释了为什么理想 1:1 的目标与编码器实测会有差值。

每个 IK 小步把当前与期望的 TCP 位置差、旋转对数和阻尼拼成一个最小二乘系统。旋转残差和雅可比旋转行都乘腕部力臂，使线位移和角位移在同一个代价内比较。第一步加入零空间姿态偏好，后续两步主要修正 TCP 残差。开启 `--rotation` 后，越靠近规划边界、平移需求越高，旋转项的权重越低，最低为普通权重的 25%。贴近边界的关节还会在零空间中获得远离边界的偏好。软件边界裁掉的分量交回 `ClutchReference.commit`，由锚点消化，操作者反向时从可达位置继续跟随。

握键期间的短主机空窗沿用共同基线的保持及按条件重锚。候选作废时丢掉旧位移并记录同一按键段的重新锚定，新增的首帧提前拦截也使用这条恢复路径。恢复依赖连续输入、最近实测反馈和既定状态机。急停、真实丢踪、松键和驱动故障走即时保持或故障联锁。

### 头显追踪与接手恢复

```mermaid
flowchart TB
    subgraph OldXR["共同基线 · 头显位置不可用"]
        direction TB
        O1["页面提供的位置为空或为估算值"] --> O2["停止提供手柄位姿，主机等待"]
        O2 --> O3["位置恢复或手动退出并重新进入"]
    end
    subgraph NewXR["当前 · 区分报错并退出失效会话"]
        direction TB
        N1["位置和按键随帧送到主机"] --> N2{"真实位置且 ACK 新鲜"}
        N2 -->|通过| N3["分发同帧头显和手柄，按键接手"]
        N2 -->|无效| N4["保持并保存录像缺口，区分 3DoF、无位姿、后台、ACK 过期"]
        N4 -->|短时恢复| N3
        N4 -->|前台持续 12 秒无真实位置| N5["浏览器退出失效 WebXR，新会话由操作者点击"]
        N4 -->|旧页逾时仍送无效位置| N6["主机尝试重新打开追踪页"]
        N6 --> N5
        N5 --> N3
    end
```

3DoF、真实丢踪和参考系中断都要求再次确认松键。旧版已有短时主机收帧空窗的重同步策略，这类空窗按源端帧号、时间、按键、会话标识和积压判断。

### 实时功能差异

| 功能 | 共同基线 `f70f331` | 这轮的出发点和作用 | 实现与启用方式 |
| --- | --- | --- | --- |
| Quest 时钟与原始输入 | 有设备帧时间、ACK 和主机到达 | 对齐浏览器回调、等待分发、控制与反馈，并保留原动作 | `quest_world.html` 加 `callback_ms/frame`、`send_ms`、`ack_client_ms`。`quest_world.py` 加 WebSocket 到达、ACK 验证结果、Reader 收包时刻与原始流回调。`quest_session.py --capture-baseline` 按选定一臂保存一份双手原始流和两臂控制审计。 |
| 输入分发和等待中止 | 每订阅使用线程等待历史，接收与读取共用原协议 | 复现双路分发延迟，在实验等待期能立即识别松键和状态变化 | 抽出 `_serve_world_http`，保留原默认线程实现，加同事件循环的对照分支、订阅握手和 `wait_for_hand_change`。流读取器可在 HTTP 读取期间退出，并在 `finally` 唤醒等待者。失效 ACK 的原始姿态附在审计字段，交给控制的数据标为不可见。 |
| 头显位置与 Touch 诊断 | 不可用位姿汇总为追踪暂停，等待现场恢复 | 缩短 3DoF、系统遮挡、连接确认过期和手势模式的定位时间，避免从第一帧就陷入无位置会话 | `quest_world.html` 按 WebXR `emulatedPosition` 和会话可见性发原因，识别手势输入与 Touch。前台连续 12 秒无真实位置时退出失效会话。`PageRecovery` 在桌面模式一次唤醒，旧页持续无效约 15 秒时尝试重新打开。`input-status` 与 worker 显示原因。 |
| 规划和提交时钟 | 名义 50 Hz，既有周期和候选校验 | 拆分晚唤醒、IK、路径、锁、SDK 与发帧成本，阻止过期目标写到 CAN | `nero_safe_teleop.py` 记录 `control_tick`、`plan_completed`、`waypoint_expired`、候选/提交阶段与 CPU 时间。`CommandGuard` 在首条目标帧再次判断截止，区分零帧取消与已尝试部分发送。过期候选以实测姿态保持、清零速度并受控重锚。 |
| 反馈前导和临界裁剪 | 已有两拍前导箱及最新反馈检查 | 让规划、最新反馈裁剪和过期判断在同一数值边界上工作 | `DeviceEnvelope.feedback_lead_bounds/excess` 共用加法边界与容差，沿现有线段缩短候选，保留 TCP、几何和实测硬限制。0.01° 内侧余量和只压外向步幅的 taper 属实验选项。 |
| 反馈来源和故障证据 | 驱动、夹爪、控制器和关节聚合状态 | 找到哪一帧、哪一路先缺失或超龄，支持只读事故核对 | `nero_feedback.py` 保留非法 kernel 时间戳和主机时钟上下文，有效新帧清理对应异常。`nero_drive_check.py` 记录 J1–J7、夹爪和控制器各自年龄，研究中可用匹配 CAN 帧的单调时间。`quest_interlock.py` 保存首个故障及可选细节，并用设备、inode、时间和大小签名核对 STOP 归属。 |
| 日常连杆工作区 | `device` 主要校验关节范围和配置的模型碰撞对，已有可选关节姿态窗口 | 给本场起点留关节余量，并在狭窄场地限制肘部或腕部扫掠 | 普通跟随默认保留约 5° 至硬关节限位的距离，速度继续用设备读回。`--follow-radius-mm 5..75` 启用 TCP 及网格包围盒角点位移范围，`--posture-window-deg` 单独指定姿态窗口。规划及最新编码器复核检查整个插值段，边界允许保持或向内退。 |
| 启动预检与运动暂停 | 有驱动回读及会话联锁，部分入口在启动后报告报警 | 避免驱动已报警或工位暂停时先启动运动会话 | `quest_session.py` 在启动工作台及 worker 前检查现场暂停和所选驱动。已故障时可独立选择零输出预演。`drives` 同时报硬件和现场暂停。运行中硬故障锁存会话并停止进一步的位置帧，已开始的观测可保存。 |
| 收尾与占锁 | 会话锁和停止控制已经存在，异常占锁容易显示底层错误 | 给出当前是否有会话或正在保存的明确信息，避免 Ctrl+Z 留下独立 worker | `active_session` 与 `request_action` 区分无会话、正在保存和控制无应答。Ctrl+Z 走 Ctrl+C 的 HOLD/保存路径，主动停止发生在 worker 就绪前时写入 `stopped_before_ready`。 |
| 扳机夹爪 | 扳机值比例改变开度，使用 `GripperPlanner` | 单手可重复切换开合，松扳机后目标稳定 | [nero_gripper.py](../scripts/nero_gripper.py) 的 `ToggleGripperPlanner` 在扳机 ≤0.20 时准备下一次按压，≥0.65 时切换一次。目标按宽度步进和相对编码器的领先量推进，日常上限 1,000 mm/s。退出跟随后用实测开度保持。历史配置仍可使用比例规划。 |
| 几何成本 | 每次按模型检查完整启用的碰撞对 | 降低几何复检开销，同时保留未证实的路径检查 | `Model.certify_adjacent_clearance` 用全关节区间离散距离减半格位移上界及余量。`CollisionClearanceReuse` 用关节位移界扣除已知网格间隙，界不够就精确查询。同一七轴向量的成功网格结果可短时缓存，每次仍审查当前限值。三种复用各有适用范围。启动证书之后重取新鲜编码器。 |
| 审计方式 | 控制线程逐行写日志 | 隔离序列化、审计锁和磁盘等待 | 保留日常逐行写。研究 `ResearchAuditLog` 和零运动对照支持有序队列，保留写入前时间戳和序号，写入失败可让研究停批。留出长窗也对照了缓冲和线程 CPU。 |
| 提交节拍 | 按原循环直接提交 | 对照节拍抖动、额外延迟及等待期间状态变化 | 日常右臂可显式加 10 ms 相位。零运动还可按上一候选限制最小间隔或比较单调绝对网格。绝对网格遇到较大超期重定下一拍时刻，避免密集追发。等待后读取最新输入、反馈、几何及联锁。相位时间使用毫秒，过期阈值保持 40 ms。 |
| 实时关节边界跟踪 | 三次阻尼差分 IK、原腕姿权重，冗余方向偏向本场起点 | 可达边界附近兼顾平移与转腕，手柄位移尽量保留 | 普通 `--rotation` 用约 10° 的边界缓冲，按 40–160 mm/s 的平移需求渐进降权，并在冗余方向加 `posture_centering_gain=12`。`manifest.json` 的 `joint_limit_tracking` 保存生效设置。 |
| 投影、连续 IK 与任务空间候选 | 已有连续差分 IK、速度斜坡和投影回补 | 量化平移转腕临界混合、靠近关节边界与反向接续 | 同文件实现 1–3 次求解对照、混合时旋转权重、同步平移和旋转的小步、零空间软边界、分模态投影回补/方向软化、`TaskRampEnvelope` 任务空间分配加速度和 CPU 分段。日常及研究选用策略见上。 |
| 独立有限路线上机挂接 | 日常入口、历史小范围动作与回看 | 让长轨迹复用生产校验和 SDK，同时限制到本轮合格路径 | `--research-plan` 经 `ResearchClutch`、`nero_research_round` 接入模型、反馈和 `CommandGuard`。临时范围或单程恢复绑定拥有的 HOLD、匹配确认和批次锁。双臂共钟执行走下文独立入口。 |

### 参数入口与运行范围

| 层级 | 参数与实际作用 |
| --- | --- |
| 普通 `quest_session.sh record/teleop` | `--rotation` 开转腕及边界附近的平移优先。`--follow-radius-mm`、`--posture-window-deg` 设置本场范围。`--capture-baseline` 保存原始帧和控制审计，要求普通 `device --rotation`。 |
| 显式启用的实时选项 | 两个入口可用 `--certified-adjacent-clearance`。`teleop --right-submit-phase` 为右臂启用 10 ms 相位。默认两臂相位 0 ms。 |
| 零运动时序对照 | `teleop --preview` 支持右臂 `--right-preview-submit-ms` 或 `--right-preview-min-submit-ms`，均小于 20 ms。worker 层 `--preview-*` 可独立比较 IK 次数、滤波下限、完全相同关节向量的碰撞缓存、相邻网格证书、网格间隙复用、0.01° 反馈余量、绝对周期、审计模式和任务空间斜坡。 |
| 离线与有限路径 | `auto_research_teleop.py` 对候选做固定输入回放。`quest_research_batch.py`、`quest_bimanual_live.py` 和各自恢复入口核对计划、范围、预演和 HOLD。命令与实测证据按批次保存。 |

## 实验、回放与异常恢复

### 从原始输入到单臂实机复验

```mermaid
flowchart TD
    subgraph Base["共同基线 · 采集与回看"]
        direction TB
        M1["正常遥操和三路 RGB"] --> M2["episode 原始观测和已提交命令"]
        M2 --> M3["离线回看和基础遥操指标"]
    end
    subgraph Added["顺滑度分支 · 独立实验流程"]
        direction TB
        A1["Quest 原始帧、按键和双臂反馈"] --> A2["标记 tune、validation 和重复动作"]
        A2 --> A3["原时间隔离线 A/B → 误差、滞后、跃度和尾移筛选"]
        A3 --> A4["原速零运动或有限计划预演"]
        A4 --> A5["几何、范围、真实反馈和虚拟 SDK 故障检查"]
        A5 --> A6{"精确计划、现场范围与当前 HOLD 通过"}
        A6 -->|通过| A7["有限实机，保存 SDK、编码器和原始 CAN"]
        A6 -->|阻止| A9["保留诊断证据"]
        A7 -->|完整| A8["自动原路返回，复核终点和更新 HOLD"]
        A7 -->|联锁| A9
        A8 --> A10["同源样本 A/B、复现报告与下一轮筛选"]
        A9 --> A10
    end
```

### 双臂共钟与分臂提交

```mermaid
flowchart TB
    subgraph B["共同基线 · 两臂日常跟随"]
        direction TB
        BX["Quest 同帧输入"] --> BL["左 worker 各自求解和发点"]
        BX --> BR["右 worker 各自求解和发点"]
        BL --> BC["两路 CAN"]
        BR --> BC
    end
    subgraph P["顺滑度分支 · 新增双臂研究回放"]
        direction TB
        PX["两条原始 Quest 相位与已验证单臂路径"] --> PA["1:1 共钟重定时，接续当前 HOLD、路径、回程"]
        PA --> PG["建立整臂扫掠、两臂分隔与逐轴证据"]
        PG --> PP["无输出 CAN 预演 → 虚拟 SDK → 现场资格"]
        PP --> PC["50 Hz 工位时钟，提前 8 ms 读初始反馈并准备"]
        PC --> PL["左放行时重读两臂反馈 → can1"]
        PL --> PR["右放行时重读两臂反馈 → can0"]
        PR --> PE["共用 40 ms 截期 → 逐拍审计"]
        PE -.-> PC
        PE --> PS["两臂终点验稳后回程，核对原起点"]
    end
```

双臂限速回放把每臂计划位置投影回同一原 Quest 相位。待压缩的重复目标保持与反向之前的验稳分开处理，任意相对相位的网格分隔由模型重新核验。候选的彼此分隔靠扫掠盒及逐拍基于实际编码器的网格位移证书。逐臂最早发送时刻还受上一份 SDK 结果、目标速度和共享截止约束。资格绑定计划、HOLD 归档、固件限值、证书与程序摘要。异常时停止该批，能核验的臂用实测关节 HOLD。不确定的部分下发保留给固件保护。已完成的回位和原事故单独取证后才可按匹配入口恢复。模型只证明指定的模型与路径，工作台、外物和线缆以现场核对为准。

### 停批、核对与低速回位

```mermaid
flowchart TB
    subgraph Old["共同基线 · 已有实时保护"]
        direction TB
        O1["松键、丢踪、反馈或驱动故障"] --> O2["保持或锁定本场"]
        O2 --> O3["现场核对，正常重新接手"]
    end
    subgraph New["顺滑度分支 · 研究回放停批和恢复"]
        direction TB
        N1["超期、部分提交、反馈故障或 STOP"] --> N2["锁存事故，停止该批，保存实际帧与 HOLD"]
        N2 --> N3{"事故和实测姿态符合单次回位条件"}
        N3 -->|符合| N4["构建低速单程，保留 STOP 做匹配预演"]
        N3 -->|需排查| N5["保持停批，继续只读诊断"]
        N4 --> N6["在同一设备锁内再次验证，执行一次后核对终点"]
        N6 --> N7["新批次验证回位证据、现场条件和 STOP 签名"]
    end
```

| 新模块组 | 出发点和作用 | 实现文件 |
| --- | --- | --- |
| 离线运行、候选排序与留出 | 用同一输入和原时间间隔比较控制器，控制误差/延迟退化与误选 | [auto_research_teleop.py](../scripts/auto_research_teleop.py) 切片、锚点/实时规划复用、因果采样、滤波、IK/斜坡和 Ruckig 候选、模拟反馈及尾移。 [quest_research_rank.py](../scripts/quest_research_rank.py) 按调参段排序，以独立留出检查多臂位置/角度、尾移、相关滞后及候选间隔。 |
| 固件模型与计算热点 | 把模型误差、实际反馈、调度与求解开销区分开 | [quest_research_plant.py](../scripts/quest_research_plant.py) 拟合带滞后和速率限制的关节响应与节拍对照。[quest_research_compute.py](../scripts/quest_research_compute.py) 用已记录编码器复算阶段并检查相同目标。[quest_replay_feedback_screen.py](../scripts/quest_replay_feedback_screen.py) 用测得响应估计回放的反馈余量。 |
| 两路输入与主机卡顿 | 在无运动情况下复现 WebSocket 到两臂候选的满链路 | [quest_world_stream_ab.py](../scripts/quest_world_stream_ab.py) 回送固定输入并比较两路 Reader。[quest_raw_preview.py](../scripts/quest_raw_preview.py) 生产 Reader、真实编码器、原时间间隔、无输出 A/B。[quest_cadence_report.py](../scripts/quest_cadence_report.py) 按原 Quest 序号比较节拍和目标。[quest_host_pause_report.py](../scripts/quest_host_pause_report.py) 关联线程唤醒、审计、规划和暂停。 |
| SDK 和指令时钟 A/B | 区分相同轨迹的提交抖动、帧写入尾部与实际反馈 | [quest_move_j_timing.py](../scripts/quest_move_j_timing.py) 逐 CAN 帧重建 SDK 并用虚拟总线验证首帧截期。[quest_command_clock_ab.py](../scripts/quest_command_clock_ab.py) 交换目标形状与实测提交时钟，复算相位余量和跃度。 |
| 原比例可达性与扩窗 | 找出可先验收的原幅值子段，估算长窗速度和范围代价 | [quest_geometry_screen.py](../scripts/quest_geometry_screen.py) 筛选不缩幅目标、IK、速度/加速度下界。[quest_expanded_windows.py](../scripts/quest_expanded_windows.py) 扩展可复现子段。[quest_input_retime.py](../scripts/quest_input_retime.py) 比较先改 Quest 时间、后解 IK 与关节输出重定时。 |
| 离线连续 IK 与关节时钟 | 处理整段姿态分支、反向、加速度峰和关节边界 | [quest_trajectory_ik.py](../scripts/quest_trajectory_ik.py) 优化整条原始位姿的连续七轴路径及姿态分支。[quest_joint_retime.py](../scripts/quest_joint_retime.py) 比较固定/局部重定时，保护终点速度过渡。[quest_joint_smoothing_ab.py](../scripts/quest_joint_smoothing_ab.py) 在固定原相位、保端点条件下对比关节平滑。[quest_qualified_retime.py](../scripts/quest_qualified_retime.py) 在完整已验收路径上按多带宽比较局部提速、滤波和有余量的误差修正。 |
| 接手起点与整臂净空 | 在原录制 1:1 位移下减少碰撞、硬限或腕部不可达 | [quest_clearance_rebase.py](../scripts/quest_clearance_rebase.py) 搜索基座方向净空内的接手姿态。[quest_joint_start_rebase.py](../scripts/quest_joint_start_rebase.py) 联合求接手七轴与整段路径。[quest_clearance_preview.py](../scripts/quest_clearance_preview.py) 检查入口、扫掠、跟踪与匹配时钟。[quest_clearance_entry_pilot.py](../scripts/quest_clearance_entry_pilot.py) 生成已经验收的入口子段预演。[quest_swept_motion.py](../scripts/quest_swept_motion.py) 核算连杆网格边界、编码器回灌与提交时序。[quest_research_reserve.py](../scripts/quest_research_reserve.py) 从零运动边界问题提取共同安全前缀。 |
| 单臂批次与场地许可 | 从同一 HOLD 对照有限路径，重复轮可复现且可回位 | [quest_research_batch.py](../scripts/quest_research_batch.py) 编译、匹配零运动、交错 A/B、实机和单轮范围确认。[nero_research_round.py](../scripts/nero_research_round.py) 约束、时钟、首帧截期、目标/最新反馈几何复查、低速原路回位、回位验证、后台审计。[quest_research_recovery.py](../scripts/quest_research_recovery.py) 已核验事故后的单程回位，支持具体静止对侧反馈事件的证据检查。 |
| 双臂共钟路径构造 | 从原同帧输入到完整的限速往返，检查两臂任意相位的分隔 | [quest_bimanual_pilot.py](../scripts/quest_bimanual_pilot.py) 小范围从同时持键输入生成共钟路线。[quest_bimanual_full_screen.py](../scripts/quest_bimanual_full_screen.py) 组合八条已验证路线。[quest_bimanual_full_roundtrip.py](../scripts/quest_bimanual_full_roundtrip.py) 当前 HOLD 桥接、来回路径和净空编译。[quest_bimanual_scope.py](../scripts/quest_bimanual_scope.py) 归档单臂许可、TCP 半径/逐轴范围和起点。[quest_bimanual_return_retime.py](../scripts/quest_bimanual_return_retime.py) 分臂削减多余静止目标，保留有意义的驻留。[quest_bimanual_pacing.py](../scripts/quest_bimanual_pacing.py) 约束步进间隔、平滑过渡并在共享相位重新校验。 |
| 双臂安全调度与准入 | 限制两路部分提交及超期风险，保存准确停批和回位状态 | [quest_bimanual_envelope.py](../scripts/quest_bimanual_envelope.py) 逐拍网格证书、缺证时精确复核。[quest_bimanual_preview.py](../scripts/quest_bimanual_preview.py) 纯接收核对完整路径、起终点与时钟。[quest_bimanual_response.py](../scripts/quest_bimanual_response.py) 共享时钟的反馈回灌。[quest_bimanual_sdk_trial.py](../scripts/quest_bimanual_sdk_trial.py) 虚拟 SDK 两臂运动、近截期和运动中故障。[quest_bimanual_live.py](../scripts/quest_bimanual_live.py) 锁、现场资格与摘要、监督器、原 STOP 归档和双 HOLD。[nero_pair_dispatch.py](../scripts/nero_pair_dispatch.py) 双端口有界准备、两次最新反馈守卫和逐臂放行。[quest_bimanual_recovery.py](../scripts/quest_bimanual_recovery.py) 匹配事故、已提交的路径历史与单程低速原路。[quest_bimanual_deadline.py](../scripts/quest_bimanual_deadline.py) 用实测门禁成本和编码器反馈年龄回测截期及放行相位。 |
| 多流指标与图 | 能归因于原始输入、规划、实际提交或编码器，并给出可复验结果 | [quest_joint_can_capture.py](../scripts/quest_joint_can_capture.py) 被动采集分组原始 CAN，保存双时钟和载荷。[quest_research_metrics.py](../scripts/quest_research_metrics.py) 单臂及同源相位跟踪、速度/加速度/跃度/停手、发送延迟和可用分组。[quest_bimanual_metrics.py](../scripts/quest_bimanual_metrics.py) 真机和虚拟的成对提交、TCP 与关节、回位、延迟。[quest_timing_report.py](../scripts/quest_timing_report.py) Quest/主机/SDK/CAN 同轴图。[quest_clearance_timeline_plot.py](../scripts/quest_clearance_timeline_plot.py) 原始位姿、实际计划及编码器的长程精度对照。 |

### 采集与分析的时间单位

```mermaid
flowchart TB
    Q["Quest 采样和回调 · 设备 ms"] --> H["主机 socket 和 Reader · 单调 ns"]
    H --> K["控制 tick、IK 和几何 · 单调 ns 与线程 CPU ns"]
    K --> S["SDK 起止和 CAN 帧 · 单调 ns"]
    S -.-> F["编码器组到达 · kernel 时间映射回主机"]
    H --> A["按 Quest 序号、接手锚和原始相位对齐"]
    S --> A
    F --> A
    A --> P["报告同时保留原采样率与分析网格"]
```

物理长程回放用主机单调时间统计真实提交间隔，超过 40 ms 单独计数。编码器原始关节组约每 5 ms 到达。本轮比较在 50 Hz 相同网格上处理，按报告口径使用七点三次 Savitzky–Golay 及可选的 2、4、8 Hz 零相位低通。位置用 mm，旋转误差用度，跃度按表中注明的 mm/s³、rad/s³ 或 deg/s³ 解读。记录原 Quest 时间、主机接收与控制回放时钟各自的含义。回放的 SDK 到编码器相关峰用于量化机器人响应。在线端到端延迟还包含头显采样、传输和输入等待。做原始相位 A/B 时应确认位姿摘要和匹配样本，分别统计普通动作和显著平移加转腕，避免跨轨迹和滤波混用百分比。

| 时序参数 | 维护时如何解读 |
| --- | --- |
| 20 ms 控制周期和 40 ms 截期 | 定义每拍目标的计算节奏和失效时刻。运动保护以实际反馈和本拍截期决定是否放行。 |
| 双臂回放提前 8 ms 准备 | 提前收初次反馈和算可提前的路径。最终两次反馈检查和 SDK 仍受各臂放行时刻约束。 |
| 回放步进上限 10 ms 或 12 ms | 比较相邻目标在硬速度内所需的最短间隔。超过该上限的局部路径重定时以留出调度余量。运动实际仍以 20 ms 周期排程。 |
| 日常右臂可选 10 ms 提交相位 | 这是从当前周期时刻起的有界等待。会重新检查按键、反馈和截止，本轮日常默认仍为 0 ms。 |

## 本轮证据怎么读

| 问题 | 可以采用的结论 | 证据 |
| --- | --- | --- |
| 双臂长程的长停顿 | 有一次零运动拒绝已定位为主机唤醒晚 31.11 ms，之后准备约 0.96 ms。带保护回放准备提前 8 ms，最终门禁及 SDK 原时刻放行。实机 L2/R2 的 14,214 对均下发及回位，最长成对间隔 35.69 ms，零截期。 | [异常阶段](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_final_zero_admission_wake_outlier.json) · [前段时序对照](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_pace10_physical_prefix_timing_comparison.png) · [实机全程指标](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_after_verified_retrace_pace10_wide_physical_metrics/metrics.json) |
| R2 精度与顺滑度 | 相同原始相位样本下，R2 双臂版位置 RMS 2.65 mm，单臂参照 2.77 mm。8 Hz 原始 CAN 线／角／关节跃度 p95 下降约 12%／25%／22%，两轮 SDK 到反馈约 30 ms。动作段从 57.70 s 拉长至 92.44 s。 | [跟踪和跃度对照图](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_pace10_R2_source_phase_comparison.png) · [配对原始 CAN](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_after_verified_retrace_pace10_wide_R2_vs_individual_native.json) |
| 平移加转腕的瓶颈 | R2 的 62 个混合样本中，8 Hz 原始 CAN 线跃度 p95 仍上升约 13%，角与关节跃度下降。离线的 12／14 ms 步进上限分别缩短 R2 动作 9.22／13.96 s，混合段的计划线跃度 p95 增加约 29%／56%，因此保留实测过的 10 ms 回放。 | [混合段实测](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_pace10_R2_mixed_motion_phase_comparison.json) · [提速离线对照](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_post_physical_pacing_mixed_motion_offline.json) · [六种时序回灌](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_post_physical_pacing_reserved_time_comparison.json) |
| 快移接近 1:1 | 两段右臂原始手势分别为 391.7 和 369.6 mm。按同一模型复播，沿手势方向的 TCP 指令位移从 226.6／145.5 mm 到 252.0／254.1 mm。另有 22 段留出，模拟停手尾移最多增加 0.86 mm，转角 RMS 误差最大增加 9.49°。这组收益来自离线对照，实际下发和编码器误差仍需同输入实机复测。 | [复现、留出和原始帧实验](../reports/quest_limit_tracking_20261209/results.json) |
| 始终显示 3DoF | 触发录制中 5,580 帧均标为估算位置。更换主机输入服务后，工作站连续 40 秒抽查收到真实位置。浏览器的启动即 3DoF、短时恢复、系统遮挡和主机兜底由回归覆盖。 | [原录制](../data/quest_20261209_114106_ucg8ny6r/session.json) · [恢复测试](../checks/test_quest_session_lifecycle.py) |
| 滤波、限跃度与研究组件 | 以 Ruckig、ROS 2 Servo、定频重采样和轨迹接续为对照，实验覆盖限跃度起停、运动终端、任务空间斜坡与固定相位。较低跃度有时伴随滞后、较大跟踪误差或另一轴退化，日常配置使用上表的已核验策略。 | [开源源码和应用代价](TELEOP_SMOOTHNESS.md#源码比较和候选顺序) · [限跃度对照](TELEOP_SMOOTHNESS.md#ruckig-限跃度与反向实验) |

八条分别完成限速单臂往返。下表索引四组完整双臂实机，按各轮各自的计划时钟统计，共 51,624 对目标。四组均核对回位且无提交截期，L1/R1 回程有一次 43.24 ms 的跨拍间隔。L1 与所选单臂实机相比，8 Hz 线跃度 p95 高 9.3%。将双臂限速回放用于验收和维护复现时，需要结合各组跟踪、停手和频带结果。 [单臂选版](../reports/teleop_long_diagnosis_20261207_211846/eight_selected_paced_replays.json) · [L1/R1 停顿诊断](../reports/teleop_long_diagnosis_20261207_211846/L1_R1_wide_after_L2_R2_pace10_physical_pause_diagnostic.json)

| 双臂实机 | 目标对数 | 首末提交时长 | 最长成对间隔 | 回位 TCP 误差，左／右 |
| --- | ---: | ---: | ---: | ---: |
| [L1/R1 宽过渡](TELEOP_SMOOTHNESS.md#l1r1-最新提交耗时回灌) | 17,908 | 358.13 s | 43.24 ms | 0.025／0.011 mm |
| [L2/R2 宽过渡](TELEOP_SMOOTHNESS.md#l2r2-共钟逐臂范围) | 14,214 | 284.26 s | 35.69 ms | 0.033／0.025 mm |
| [L3/R3 位移证书](TELEOP_SMOOTHNESS.md#l3r3-位移证书实机对照) | 10,220 | 204.38 s | 32.78 ms | 0.026／0.017 mm |
| [L4/R4 紧凑回程](TELEOP_SMOOTHNESS.md#l4r4-局部步进速度余量) | 9,282 | 185.62 s | 36.52 ms | 0.029／0.033 mm |

## 维护与归档

```text
Teleoperation/
├── scripts/           日常入口、Quest 输入、NERO 控制、研究和回放
├── checks/            日常和研究的自动回归，另含独立硬件诊断
├── config/            双臂安装、坐标映射、相机和工作站配置
├── docs/              操作手册、系统架构、维护指南和历轮实测
├── data/              原始会话、示教条目和回看
├── reports/           实验计划、资格、逐轮审计、实测与图
├── .state/            正在使用的运行状态、STOP、锁和 HOLD 归属
├── QuestArmTeleop/    厂家 ROS 2 路线、描述包和历史适配
└── pyAgxArm/          厂家 SDK 与 CAN 编码
```

| 区域 | 用途 |
| --- | --- |
| `scripts/quest_session.sh` → `quest_session.py` | 日常入口与进程生命周期。修改启动、参数传递或记录策略从这里查起。 |
| `scripts/quest_world.html`、`quest_world.py` | Quest 协议、时间戳、连接/追踪状态、常驻服务与两臂输入。 |
| `scripts/nero_safe_teleop.py` | 按键状态机、滤波、ClutchReference、IK、DeviceEnvelope、CAN 提交。设备反馈由 `nero_feedback.py`、`nero_drive_check.py` 和原有夹爪、限值模块提供。 |
| `scripts/quest_*research*`、`scripts/quest_*bimanual*` | 从输入、对照、纯接收、虚拟到真机研究的独立入口。上表按功能列出全部新增脚本。 |
| `config/`、`.state/` | 配置记录模型、安装、手柄轴和现场设备。状态记录标定、会话锁、STOP 与当前 HOLD 归属。复用设备或更新模型后用现有操作入口重新核对资格。 |
| `data/`、`reports/` | 原始数据和可生成报告分别保存。八轨迹原始会话为 [quest_20261207_211846_5phza_7_](../data/quest_20261207_211846_5phza_7_/session.json)，分段为 [eight_inferred_trajectories.json](../reports/teleop_long_diagnosis_20261207_211846/eight_inferred_trajectories.json)。旧批次、演进过程和实测文件由 [TELEOP_SMOOTHNESS.md](TELEOP_SMOOTHNESS.md) 索引。保留已签摘要文件的当前路径。有归档需求时将资格、计划、原始输入、当轮 HOLD 和对应报告一起导出，在新目录重新生成引用与资格。 |

### 相对共同起点的文件清单

本表统计 `teleop-smoothness` 相对 `f70f331` 的变化。基线的厂家文档另有独立维护记录。

| 区域 | 修改已有文件 | 新增文件 | 审阅位置 |
| --- | ---: | ---: | --- |
| `scripts/` | 8 | 46 | 已有文件为 `nero_drive_check.py`、`nero_feedback.py`、`nero_gripper.py`、`nero_safe_teleop.py`、`quest_interlock.py`、`quest_session.py`、`quest_world.html`、`quest_world.py`，功能见[实时对照](#实时功能差异)。所有新增脚本见[实验模块](#实验回放与异常恢复)。 |
| `checks/` | 7 | 9 | 对应测试见下表。 |
| 文档 | 3 | 2 | 已有 `README.md`、`ARCHITECTURE.md`、`OPERATIONS.md`。新增 `TELEOP_CODE_GUIDE.md`、`TELEOP_SMOOTHNESS.md`。 |

`QuestArmTeleop/`、`pyAgxArm/` 和工位配置沿用共同基线的快照。`data/`、`reports/`、`.state/` 由 Git 忽略。指南里的实测链接和部分回归样本需要本机资产，移到新工作站时一起复制相应日志、设备模型检查样本和设备限值报告。`.state/` 保存运行中的锁、标定和 HOLD 归属，换设备或重装后由操作手册重新核对现场状态。

全量回归用到本机 `reports/` 中的 `session_device_limits.json`、`live_model_preflight.json`、`post_enable_passive_can1_20261109_074337.json`、`real_quest_motion_verified.json`、`after_real_quest_boundary.json` 和 `workspace_100mm_offline.json`。浏览器行为测试还需要 `node`。这些实测样本和设备信息应随工作站的开发备份提供。

| 验证面 | 已有测试的修改 | 新增测试 |
| --- | --- | --- |
| 日常 CLI、控制、反馈和联锁 | `test_control_cli.py`、`test_device_follow.py`、`test_drive_faults.py`、`test_feedback_gate.py`、`test_live_safety.py`、`test_quest_session_lifecycle.py` | `test_quest_raw_preview.py` 核对原始载荷/时钟、两读端同步与 CPU 隔离。 |
| 日常夹爪 | `test_quest_gripper_follow.py` 核对扳机上升沿、松开保持、速度和编码器领先量 | — |
| 单臂有限路径、返回和指标 | — | `test_nero_research_round.py`、`test_quest_qualified_retime.py`、`test_quest_research_phases.py`、`test_quest_research_rank.py` 核对临界截期、速度和反馈、返回、重定时、指标与留出。 |
| 双臂纯接收、模拟、实机入口和恢复 | — | `test_quest_bimanual_preview.py`、`test_quest_bimanual_response.py`、`test_quest_bimanual_live.py`、`test_quest_bimanual_recovery.py` 核对两组提交、半组故障、新旧 STOP 和 HOLD、实测晚唤醒注入。 |

控制 CLI 检查哪些实验参数可进入日常或零运动。设备跟随覆盖 IK 数值残差、反馈前导、反向、回补、关节边界平移优先、碰撞证书和等待中止。驱动故障检查单路反馈年龄、系统时钟跳变和启动碰撞。反馈门检查非法时间戳留证与清除。实机保护覆盖首帧截期、CAN 载荷、节拍与临时范围。会话生命周期覆盖参数传递、双 Reader 边沿一致、未完成连接的及时退出、占锁和 3DoF 恢复。

```bash
source ./activate_quest.sh
python -m pytest -q checks --tb=short
git diff --check
git diff f70f331 --name-status
git ls-files --others --exclude-standard
```

新实验用新目录，保存候选参数、原始时间段、计划和起点摘要以及逐轮输出。零运动和虚拟 SDK 可以复验算法行为，现场执行使用当前 HOLD 和场地范围重新完成资格。按日期保存本地原始 CAN 与实验产物，并用报告中的命令、相对路径和 SHA-256 往回定位。

```bash
source ./activate_quest.sh
python scripts/auto_research_teleop.py data/quest_20261207_211846_5phza_7_ --list-clips
python scripts/auto_research_teleop.py data/quest_20261209_100633_42zf6pit \
  --clips reports/quest_limit_tracking_20261209/standard_clips.json \
  --output reports/limit_tracking_review_01 --candidate current --candidate limit-aware-translation
python scripts/quest_session.py replay data/某次会话/episode_0001
```

有实机输出的回放使用[单臂匹配预演和回放命令](TELEOP_SMOOTHNESS.md#自动真机批次与回起点)或[双臂资格和回放命令](TELEOP_SMOOTHNESS.md#双臂实机入口与本批范围核验)。停批后可从原始 Quest、阶段审计、原始 CAN 和结果报告逐层核对原因。
