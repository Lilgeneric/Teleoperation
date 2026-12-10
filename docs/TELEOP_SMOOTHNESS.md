# Quest 2 × OPEN NERO 顺滑度实验

当前日常参数、代码位置、相对本地 `main` 的功能差异和验证边界见[顺滑度分支维护指南](TELEOP_CODE_GUIDE.md)。此处保留实验过程、批次命令和证据。复验新候选后，先记录对应输入、初始姿态、参数和结果，再更新维护指南中的默认策略表。 文中的 `data/` 和 `reports/` 引用指向原工作站保存的录制和报告。

## 实机时间轴

2026-12-07 04:07 的 [双臂会话](../data/quest_20261207_040738_prnssvdd/session.json) 包含 2,903 条 MOVE_J 指令。两臂共享同一 Quest 源。下表列 p50 / p95 / p99，单位为 ms。提交时刻取 SDK 的 MOVE_J 调用返回。反馈时刻取工作站收到关节组最后一条 CAN 帧的时间。

| 时段 | 左臂 can1 | 右臂 can0 |
| --- | --- | --- |
| Quest XR 帧间隔 | 11.14 / 11.48 / 11.61 | 11.14 / 11.48 / 11.61 |
| 主机收帧间隔 | 11.14 / 12.09 / 12.73 | 11.14 / 12.09 / 12.73 |
| IK、路径与候选目标校验 | 3.11 / 7.23 / 10.32 | 4.09 / 8.45 / 12.69 |
| MOVE_J SDK 提交 | 0.61 / 2.82 / 4.61 | 0.53 / 2.11 / 3.98 |
| 主机收帧至 MOVE_J 提交 | 15.68 / 26.83 / 31.78 | 16.35 / 27.33 / 35.14 |
| 同一锚点内的提交间隔 | 20.06 / 29.37 / 34.07 | 20.06 / 29.87 / 36.83 |
| 记录到的关节反馈间隔 | 20.00 / 24.40 / 25.74 | 20.00 / 24.60 / 25.98 |

同一锚点内，左臂有 2 个提交间隔超过 40 ms，最长 48.49 ms。右臂有 9 个，最长 56.20 ms。两臂合计 0 次 Quest 输入重同步，主机收帧最长间隔 21.72 ms。右臂另有 1 次 42.18 ms 的控制周期触发现有 40 ms 过期门槛并重设锚点，当时反馈领先量未超限。04:04 的碰撞锁存观测会话实发目标为 0，03:44 的左臂 J1 曾报 0x70。左臂在 04:07 全场另有一个 589.63 ms 的反馈日志间隔，常规反馈行仅在控制循环通过当前检查后写入。

在这次作废点附近，输入序号 125108–125110 的接收间隔分别是 11.87、10.65、12.66 ms。相同帧从接收服务到右臂审计的耗时分别是 23.98、21.15、9.26 ms，左臂是 1.32、5.35、3.80 ms。右臂在保持前约 33 ms 已记下规划结束后的状态变化。应优先区分控制进程调度、审计和提交前复检的耗时。下一场采集会把输入线程读取、反馈复核、输入复核、路径复核和最终故障检查分开打点。

[对齐图](../reports/teleop_smoothness_20261207_040738_detailed/timing.png) 以右臂丢弃目标为零点，把两臂的输入、提交间隔、反馈间隔及 TCP 放在同一主机时钟上。[完整统计](../reports/teleop_smoothness_20261207_040738_detailed/timing.json) 记录样本数、长间隔及保护事件。同一会话 episode 0003 的现有实测显示，主机收帧后映射的手柄平移到 TCP 编码器反馈的相关峰滞后为左 80 ms、右 120 ms，有效分析长度分别为 1.70 s、5.42 s。 [左臂跟踪统计](../data/quest_20261207_040738_prnssvdd/episode_0003/replay_can1.json) · [右臂跟踪统计](../data/quest_20261207_040738_prnssvdd/episode_0003/replay_can0.json)

头显采样到主机的绝对延迟需要新版采集的时钟记录。新版以 ACK 发送、浏览器 ACK 到达和此后回传之间的因果顺序，在每个一秒窗口内估计回调到主机的延迟范围。浏览器回调时间和 WebXR 的帧时间分别记录。

## 源码比较和候选顺序

| 方法 | 适用条件与预计代价 |
| --- | --- |
| 减少差分 IK 迭代 | NERO 当前已从上一条关节目标热启动，应用姿态偏好和近奇异位形的阻尼。先对照一次与三次迭代。减少迭代无需输入缓冲，复杂位姿处可能增加跟踪误差。 |
| 50 Hz 因果重采样 | 平移线性插值，转腕沿 SO(3) 短弧插值。采用已到达的帧，按 Quest 时间取样。首个候选使用 20 ms 播放延迟，实际附加延迟随采样相位而变。松键、停止和丢踪读最新状态。ROS 2 Cartesian 控制器的样条、SLERP 与定频差分 IK用于已知轨迹。本地 unitree-umi 的 `teleop/relative.py` 用固定锚点和姿态插值，`dataset/lerobot_v2.py` 的整条离线重采样可作时间轴参考。 |
| 方向相关的奇异点处理 | MoveIt Servo 用雅可比条件数和弱方向上的运动方向做缩放，区分向奇异点靠近和离开。NERO 当前已有最小奇异值相关的阻尼。新增方向判断要测一次额外的条件数估计开销，并核对触限后恢复。 |
| 限跃度与反向接续 | Ruckig 社区版每周期从位置、速度、加速度状态出发，应用速度、加速度和跃度上限。连续变化的信号直接设零终端速度会产生跟踪滞后，官方预测跟踪接口属于 Pro。MOVE_J 每次接收关节位置，设备内部还会平滑。以 5 rad/s²、50–100 rad/s³ 的候选量级估算，爬到满加速度需 50–100 ms。实际附加延迟及尾移需实测。ROS 2 轨迹接续依赖完整状态与分段时间戳。 |

源码链接见 [Ruckig 在线步进](https://github.com/pantor/ruckig/blob/main/include/ruckig/ruckig.hpp)、[Ruckig 预测跟踪](https://github.com/pantor/ruckig#tracking-interface)、[MoveIt Servo 奇异点与轨迹窗口](https://github.com/moveit/moveit2/blob/main/moveit_ros/moveit_servo/src/utils/common.cpp)、[MoveIt Servo 主循环](https://moveit.picknik.ai/main/api/html/servo_8cpp_source.html)、[ROS 2 Cartesian 定频采样](https://control.ros.org/rolling/doc/ros2_controllers/cartesian_trajectory_controller/doc/userdoc.html)、[ROS 2 轨迹接续](https://github.com/ros-controls/ros2_controllers/blob/master/joint_trajectory_controller/doc/trajectory.rst)和 [NERO MOVE_J SDK 说明](../pyAgxArm/docs/nero/nero_api.md#joint-motion--move_j)。

## 采集、标记与离线对照

零运动采集走原有预演，CAN 仅做设备查询与反馈读取。两臂均已就绪并松键后开始。每段结束时持键静止两秒，松键，全部完成后从另一个终端结束预演。

```bash
./scripts/quest_session.sh teleop --transport usb --arms both --preview --rotation \
  --capture-baseline --keep-quest-boundary --no-dashboard
./scripts/quest_session.sh stop
```

`--capture-baseline` 另外记录控制 tick、规划起止、超期循环的输入编号，以及一份共享的 Quest 原始流。会话顶层的 `smoothness_capture.json` 标出原始文件位置。`can*/events.jsonl` 保存每臂对应的输入、目标与反馈，实机模式还保存 MOVE_J 提交。已运行的旧服务或旧页面仍会提供 Quest 帧时间和主机到达时钟。要采集新增的浏览器回调时钟，先结束会话及输入服务，再从新版入口重新打开 Quest 页面。

2026-12-07 07:25 的 USB 试录保留了 61,887 条 Quest 输入和双臂反馈。两臂预演均正常结束，臂执行器记录实发运动目标为 0。该会话用于连接和采集预检。 [试录原始帧](../data/quest_20261207_072533_3vie1wad/can1/quest_frames.jsonl) · [试录时间轴](../reports/teleop_smoothness_setup_20261207_072533/timing.json)

正式零运动基准先左 X、后右 A，每手各完整做两遍。保持头显角度稳定、双手可见。未操作的一侧自然静止，食指扳机、侧握把和停止键松开。每行按住对应键一次，松开后等待 2 秒，并在松键期间把手移回起点。下方 10 cm、其余方向 20 cm 是本场报告的净空。动作采用前推、回拉与上抬。

| 片段 | 持键时的动作 |
| --- | --- |
| 起停、快移与连续反向 | 静止 2 秒。用 2 秒前推 6 cm，停 1 秒。用约 0.6 秒回拉 6 cm 到起点，随即用约 0.6 秒再次前推 4 cm。静止 3 秒后松键。 |
| 松键再接手与纯转腕 | 重新按住，静止 1 秒。用 1 秒向外转腕 15°，保持手柄中心位置，静止 1 秒。用 1 秒转回，再静止 3 秒后松键。 |
| 平移加旋转 | 重新按住，静止 1 秒。用约 1.2 秒同时上抬 5 cm、向外转腕 15°，停 1 秒。用约 1.2 秒同时回到原位，再静止 3 秒后松键。 |

原始文件单独保留。将重复动作的第一次标记为 `tune`，第二次标为 `validation`。`--list-clips` 按单侧按键边沿列出完整片段，排除输入中断、追踪丢失或触发停止键的片段。对照手柄位移和角度核对动作标签。历史片段标为 `historical`。每项需包含 `arm`、`press`、`release`、`label` 和 `split`。

```bash
source ./activate_quest.sh
python scripts/auto_research_teleop.py data/本场SESSION --list-clips
python scripts/auto_research_teleop.py data/本场SESSION --clips reports/本场片段.json \
  --output reports/新实验目录
MPLBACKEND=Agg MPLCONFIGDIR=/tmp/nero-teleop-mpl /home/generic/miniconda3/bin/python \
  scripts/quest_timing_report.py data/本场SESSION --output reports/新时间轴目录 --plot
```

离线入口复用现版 IK、安全包络和锚点映射。以原始 Quest 采样及到达间隔在 50 Hz 网格上驱动各候选，每个片段从同一条实测关节反馈起步，之后用上一周期目标模拟反馈。统计给出算法用时、同一时刻的位姿误差、目标间隔、关节和 TCP 线运动的速度、加速度、跃度。微分使用中心 7 点三阶 Savitzky–Golay，窗口 120 ms。速度相关滞后以 20 ms 为步长。后续现场测量覆盖停手残余位移、实际反馈、MOVE_J 固件响应和批次回放。

## 历史片段离线对照

四个历史片段用现版、一次 IK、20 ms 因果重采样三套配置重复运行。一次 IK 将四段规划 p95 降低约 0.05–0.66 ms，在左臂较大转腕段把 TCP 平移 RMSE 从 9.77 mm 增至 16.16 mm，在右臂混合段从 14.36 mm 增至 19.67 mm。20 ms 因果重采样使左臂较大转腕段的 TCP 线跃度 p95 从约 80,500 降至 60,900 mm/s³，同时让平移 RMSE 从 9.77 增至 14.85 mm，速度相关滞后由 0 变为 20 ms。右臂另一个混合段得到 40 ms 附加滞后。这些数值来自模拟反馈，现版三次迭代和输入策略仍作为实机对照。 [片段与配置](../reports/teleop_smoothness_offline_20261207_040738_v2/experiment.json) · [结果](../reports/teleop_smoothness_offline_20261207_040738_v2/results.json) · [对照图](../reports/teleop_smoothness_offline_20261207_040738_plots/002_can1.png)

## 2026-12-07 07:39 正式零运动基准

USB 采集已正常结束，保存 14,872 条原始 Quest 帧、4,042 条候选目标和双臂反馈。从完整按键边沿挑出 12 个片段，调参与验收各 6 个，覆盖两臂的前推、反向、纯转腕和混合动作。原始动作的最大手柄位移约 13.3 cm、转腕约 60°。混合动作中的强平移和强转动以分先后为主，同时超过 35 mm/s 与 20°/s 的最长重叠为 0.06–0.53 s。该组幅度用于离线比较，实机动作需按现场确认的范围重新审查。Quest 原始流保留 WebXR 帧时间和主机 WebSocket 到达时钟。头显复用的旧页面缺少浏览器回调字段，这一场无法通过 ACK 给出严格的单向时延区间。 [原始帧](../data/quest_20261207_073941_1i3odlb4/can1/quest_frames.jsonl) · [会话](../data/quest_20261207_073941_1i3odlb4/session.json) · [片段标记](../reports/teleop_smoothness_inputs/baseline_20261207_073941_clips.json)

主机收帧最长间隔 24.85 ms，两臂输入重同步为零。左臂两次因周期超过 40 ms 作废目标，分别为 54.2、40.2 ms。最慢一轮的规划段为 20.3 ms，之后的几何复检区间为 23.9 ms。另一次 40.2 ms 周期的规划段为 34.0 ms。右臂有一次在 10.8 ms 的周期内因超过反馈领先量而作废，预演机械臂处于静止。记录中最长的候选提交间隔为左 78.8 ms、右 49.9 ms。 [同轴时间图](../reports/teleop_smoothness_baseline_20261207_073941_timing_v2/timing.png) · [阶段明细](../reports/teleop_smoothness_baseline_20261207_073941_timing_v2/timing.json)

| 候选 | 六个留出片段与现版相较 |
| --- | --- |
| 一次 IK | 规划 p95 节省约 0.04–0.43 ms。左臂转腕和混合段的末端平移 RMSE 分别增加 3.76、5.07 mm。 |
| 20 ms 因果重采样 | 5 段的 TCP 线跃度 p95 降低 9–37%，左臂纯转腕段增加约 58%。5 段的 TCP 线速度相关峰额外滞后 20–60 ms。左臂混合段平移 RMSE 增加 5.59 mm。 |
| 80 rad/s³ 加速度斜坡 | 6 段的关节跃度 p95 降低约 4–19%，TCP 线跃度 p95 增加约 12–61%。这是实验斜坡，受反馈、路径和禁止越过当前目标的裁剪约束。 |

各片段的停手尾移以手工标记的静止窗口估算，收敛使用位置 0.5 mm、角度 1° 且持续 200 ms 的判据。当前模型在六个留出窗口中的末端最大尾移约 1.2–5.6 mm，多数窗口在结束前没有得到满足判据的持续区间。上述数据用于筛选候选。若后续做实机验收，应在同一轴上测真实反馈的尾移和收敛时间，并采用更长的停手窗口和更长的平移与旋转重叠段。 [四配置结果](../reports/teleop_smoothness_baseline_20261207_073941_ab_v2/results.json) · [同轴对照图](../reports/teleop_smoothness_baseline_20261207_073941_ab_plots/006_can1.png)

## 自动真机批次与回起点

`quest_research_batch.py` 从离线输出提取同一段的候选关节路径。批次起点需匹配实际关节角。`prepare` 沿各候选共同走得通的输入前缀保留样本，逐点检查 TCP 半径、转角、单关节偏移、速度和自碰撞。命令中的 `--time-scale 3` 将执行时间统一放慢三倍，原始采样和离线比较数据照原样保留。下例是一轮后可以再重复的首批预检。

```bash
source ./activate_quest.sh
python scripts/quest_research_batch.py prepare reports/teleop_smoothness_baseline_20261207_073941_ab_v2 \
  --clip can1:17490 --clip can0:22122 --candidate current --candidate one-iteration \
  --tcp-mm 25 --rotation-deg 8 --joint-deg 6 --tcp-speed-mm-s 50 --joint-speed-deg-s 15 \
  --controller-speed-percent 10 --time-scale 3 --output reports/研究批次
python scripts/quest_research_batch.py run reports/研究批次 --output reports/研究批次零运动预演
```

通过同一批次的零运动预演并确认现场路径和看护后，执行端按本批确认的轮数运行。每次仅一臂使用 MOVE_J，两臂驱动均持续监控。单轮从已使能的本机 HOLD 接手，结束后沿本轮已检查的关节路径反向以半速返回，关节误差在 0.25°、TCP 误差在 2 mm 内稳定至少 300 ms 方可进入下一轮。驱动故障、反馈过期、起点不符、提交超期或手动停止会结束当前批次。`stop` 是现有的软件停止入口，与现场物理急停配合。

```bash
python scripts/quest_research_batch.py run reports/研究批次 --output reports/研究批次真机 \
  --repeats 2 --execute --site-clear --supervised \
  --preview-result reports/研究批次零运动预演/result.json
./scripts/quest_session.sh stop
python scripts/quest_research_metrics.py reports/研究批次真机 --output reports/研究批次对照.json
```

用 `quest_research_metrics.py 批次目录 --command-audit --output 目标核对.json` 核对同一重复轮两种配置的前向关节目标，并对往返阶段有序的 CAN 目标帧 ID 和载荷做摘要。报告同时给出规划、发帧及控制节拍；即使末组发帧在故障前没有完整的轨迹行，也保留相应帧的时刻。零运动预演只产生候选目标。轨迹候选须有可核对的目标差异；节拍候选使用相同的目标载荷，并要求实际逐对复测中缩短提交间隔波动。

首批回放比较固件对两个候选关节路径的实际响应。该路径来自原始输入驱动的离线控制器，复验时保留位置下发时刻、实际关节、TCP、停手与回起点反馈。候选实时基于真机反馈更新目标的闭环表现，需要后续另做实时控制对照。每轮目录保存 CAN 审计、控制器清单和批准批次的路径引用，`result.json` 标记回起点与停批状态。

离线下一轮可开启 `--search-grid`，比较两次 IK、5/10 ms 重采样、4/8/10 Hz 手柄滤波和不同加速度斜坡。用 `quest_research_rank.py 实验目录 --output 新排名.json` 在调参片段上按 TCP 平移、旋转和关节跃度的比值排序，并用剩余片段检查选中的配置。当前筛选门槛为位姿 RMSE 相对现版最多增加 10% 或 0.5 mm/0.5°，额外滞后最多一控制周期，停手尾移增加最多 0.5 mm。新增超过 40 ms 的目标间隔或丢失相关峰会触发回退。门槛是本轮工程筛选参数，保存在排名结果中。

首批真机共完成 8 轮，两臂每臂两个配置、每个配置复测两次。每轮回到约定起点后至少稳定 300 ms。八轮最终编码器点相对起点最大误差为 0.19 mm、0.018°（关节峰值）。右臂一次 IK 路径的实际 TCP 线跃度 p95 从 11,089 降至 9,471 mm/s³，关节跃度 p95 从 37.6 降至 29.4 rad/s³，目标到反馈的相关峰延迟均为 60 ms，TCP 跟踪 RMSE 为 0.840 和 0.851 mm。左臂的线跃度略降，关节和 TCP 角跃度略增。试验使用约 60 ms 的测试提交周期，返程约 120 ms。反馈插值与微分统计考虑这一真实采样间隔。 [真机状态和回程日志](../reports/teleop_research_pilot_20261207_live/result.json) · [实测指标](../reports/teleop_research_pilot_20261207_live/metrics.json) · [右臂往返对照图](../reports/teleop_research_pilot_20261207_plots/can0.png) · [左臂往返对照图](../reports/teleop_research_pilot_20261207_plots/can1.png)

随后扩展到 12 配置、144 个离线片段对照。10 ms 重采样在调参段的跃度比值中位数为 0.80，留出片段出现位姿和延迟超出门槛。两次 IK 的位姿差异小，留出段满足跟踪门槛，进入了实际 Quest 原始时间间隔的零运动对照。 [离线排名、门槛与逐段结果](../reports/teleop_research_grid_20261207/ranking.json)

`quest_raw_preview.py` 在本机回放原始 Quest 帧的到达间隔，通过现行 `WorldReader` 和实时预演循环读取，分别跟踪两次和三次 IK 的规划及出点时间。重复时交替运行次序。三次交替复测中，两次 IK 未稳定降低双臂的规划 p95 或目标超期次数。相同关节位置的碰撞检查复用也只在个别轮次缩短几何复检，仍作为试验选项。 [原始帧重复对照](../reports/teleop_research_raw_repeats_20261207/result.json) · [碰撞复检 A/B](../reports/teleop_research_raw_cache_20261207/result.json)

在 `prepare` 加 `--closed-loop` 可由保存的 Quest 控制位姿与每步的新鲜编码器反馈重新求解 IK。静态路径用于预检边界，共同保留的原始片段用于比较。实际接受的各关节目标逐步记录，自动回程沿这些实际目标反向走。新版本的监督进程同时检查停住一侧的反馈和姿态，执行要求同一计划与控制器代码已经完成零运动预演。

闭环真机批次另完成 8 轮，全部通过回起点复核。本批最终点的最大误差为 TCP 0.17 mm、关节 0.017°。右臂三次与两次 IK 各两轮，反馈 TCP 线跃度 p95 分别为 11,712 和 9,260 mm/s³，关节跃度 p95 分别为 41.1 和 36.1 rad/s³，反馈相关峰中位数分别为 90 和 80 ms。复核显示每臂所有重复轮的目标关节序列和 CAN 目标载荷均逐帧一致。对照值记录了重复试验的反馈波动，无法据此选择 IK 次数。 [闭环批次](../reports/teleop_research_closed_20261207_live/result.json) · [含载荷核对的闭环指标](../reports/teleop_research_closed_20261207_live/metrics_audited.json) · [右臂往返](../reports/teleop_research_closed_20261207_plots/can0.png) · [左臂往返](../reports/teleop_research_closed_20261207_plots/can1.png)

`quest_research_plant.py` 从实测位置指令和反馈拟合带延迟的一阶关节响应。用第一轮拟合、第二轮验证时，左右验证 RMSE 分别约 0.023°、0.021°。`auto_research_teleop.py --response-fit` 将这份模型用于离线反馈敏感性分析。加入拟合响应后的 144 个离线对照片段仍以 10 ms 重采样在调参段得分最高，留出指标仍有超限。该模型对应本批低速、短行程条件。 [实测响应拟合](../reports/teleop_research_closed_20261207_live/response_fit.json) · [模拟响应的候选排序](../reports/teleop_research_response_ab_20261207/ranking.json)

在 `prepare` 加 `--dense-50hz` 可用相同慢放运动时长在 50 Hz 网格上重新采样路径和控制位姿。路径几何全量预检在新鲜反馈就绪前完成。第一次该模式预演在静态预检后发现关节时间戳已过期，保护使批次在发送任何动作前结束。 [首次 50 Hz 预演停止记录](../reports/teleop_research_50hz_20261207_preview/motion_inhibited.json)

移换预检顺序后，右臂两组 50 Hz 原始闭环预演均走完，左臂转腕片段在末端触到 6° 关节偏移限额，由保护结束。右臂随后以 22 mm TCP 半径单独生成两次/三次 IK 对照并完成零运动复核。 [左臂预演边界](../reports/teleop_research_50hz_20261207_preview_v2/motion_inhibited.json) · [右臂 50 Hz 批次](../reports/teleop_research_50hz_right_20261207/batch.json) · [匹配预演](../reports/teleop_research_50hz_right_20261207_preview/result.json)

随后右臂 50 Hz 真机共完成四轮，每轮实际下发 232 个前向点和 232 个回程点。四轮全部通过回起点复核，最终误差最大为 TCP 0.074 mm、单关节 0.010°。前向 MOVE_J 间隔 p50 为 20.13–20.29 ms，最长 35.98 ms，超过 40 ms 为零次。编码器组间隔 p50 约 20.00 ms。三次和两次 IK 组的反馈 TCP 线跃度 p95 分别为 14,272 和 11,827 mm/s³，指令到反馈的平移和角度相关峰中位数均为 50 ms、40 ms。四轮各自 1,856 条 CAN 目标帧的 ID 和载荷顺序完全一致，规划耗时 p95 随重复轮方向有变化。观测到的约 17% 线跃度差无法归因于两次 IK 的输出轨迹。 [真机结果](../reports/teleop_research_50hz_right_20261207_live/result.json) · [完整指标](../reports/teleop_research_50hz_right_20261207_live/metrics_v4.json) · [目标、反馈和往返同轴图](../reports/teleop_research_50hz_right_20261207_plots_v2/can0.png)

这个 22 mm 批次最末点因走廊边界截在 Quest 22260，原始停手窗口从 22532 开始。到批次末点后保持时，三次 IK 两轮的反馈最大残余位移分别为 0.72、0.89 mm，两次 IK 分别为 1.93、0.67 mm。出现 1.93 mm 尾移的那轮开始保持时距目标更远（1.42 mm），最后误差约 0.18 mm。该批支持右臂在受限路径内 50 Hz 下发并自动回位。录制中的持键停手及反向仍需在走廊内复测。 [逐轮停止和收敛量](../reports/teleop_research_50hz_right_20261207_live/metrics_v4.json)

专门的右臂停手计划用 `replay_from` 在原始按键段内部选 Quest 22494 作为回放接手点，保留此后的原始位姿和时间间隔，包含 22532 起的持键停手窗口。原始按键段及标记仍独立保存。运动慢放五倍，按 50 Hz 下发，零运动预演的两个配置各走完 416 个前向点和 416 个回程点。实测报告按下发的 Quest 帧序号识别这一停手窗口，额外给出窗口内的反馈尾移、距最后目标的误差和收敛时间。 [停手片段标记](../reports/teleop_smoothness_inputs/right_stop_20261207_073941_clip.json) · [右臂停手计划](../reports/teleop_research_right_stop_20261207/batch.json) · [匹配预演](../reports/teleop_research_right_stop_20261207_preview/result.json)

用新的右臂 50 Hz 指令和反馈拟合一阶响应，在独立重复轮的关节 RMSE 为 0.016°。以该模型重跑停手片段用于离线灵敏度检查。 [50 Hz 响应拟合](../reports/teleop_research_50hz_right_20261207_live/response_fit.json) · [停手模型回放](../reports/teleop_research_right_stop_20261207_model50hz/results.json)

随后右臂持键停手的前两轮完成往返，回位误差最大为 TCP 0.121 mm、单关节 0.011°。两轮的 CAN 目标载荷完全一致。标记的停手窗口内，映射手柄仍有 2.15 mm 平移和 2.79° 转动，MOVE_J 目标最大移动 2.04 mm，编码器最大移动为 2.58 和 2.54 mm。两轮都未在窗口内满足距最终反馈 0.5 mm、1° 持续 200 ms 的收敛判据。另排除松键前原始输入的最后 100 ms 复核，手柄最大移动为 1.55 mm、0.71°，编码器最大移动约 1.95–1.96 mm、0.78–0.79°。窗口内的反馈移动包括对手柄残余输入的跟随。 [完整窗口指标](../reports/teleop_research_right_stop_20261207_live/metrics_with_input.json) · [松键前敏感性检查](../reports/teleop_research_right_stop_20261207_live/held_stop_without_final_100ms.json) · [手柄、目标和反馈同轴图](../reports/teleop_research_right_stop_20261207_plots/can0_held_stop.png)

右臂第三轮进入 HOLD，随后左臂未启动。该点 IK 为 6.32 ms，从规划记录到第一条目标帧为 14.32 ms，四条 CAN 目标帧的日志跨度为 2.64 ms，最后一帧晚于推算截止时刻 0.09 ms。该轮没有完成回位复核。保留停批记录和最后 HOLD 的目标，需现场核对后单独处理恢复。 [超期时间轴](../reports/teleop_research_right_stop_20261207_live/deadline_trace.json) · [停批记录](../reports/teleop_research_right_stop_20261207_live/motion_inhibited.json)

故障日志保存的 HOLD 目标距试验起点约 15.04 mm，最大单关节差 2.43°。回放对起点的门槛为 2 mm 和 0.25°。这里核对的是停批时的目标记录，恢复前需获取新鲜编码器状态。 [停批姿态与起点](../reports/teleop_research_right_stop_20261207_live/start_after_abort.json)

随后只读核对确认，右臂实测仍距录制起点 15.05 mm、2.428°，与停批 HOLD 记录最多相差 0.004°。用离线检查过的反向路径做单程零运动预演，共核对 606 点，期间编码器变化最大 0.006°。在获得一次实际回位授权后，用同一条路径完成回位。实际提交的步间 TCP 峰值速度为 9.54 mm/s、单关节峰值为 3.08°/s。末端距录制起点 0.044 mm，最大单关节偏差 0.006°，新鲜反馈连续 314 ms 满足起点门槛。 [预检记录](../reports/teleop_research_right_stop_paced_balanced_20261207/encoder_precheck_after_operator_confirmation.json) · [回位路径](../reports/teleop_research_right_hold_recovery_route_20261207.json) · [零运动确认](../reports/teleop_research_right_hold_recovery_zero_motion_20261207/preview_verification.json) · [实机回位核验](../reports/teleop_research_right_hold_recovery_actual_20261207/recovery_verified.json) · [回位同轴图](../reports/teleop_research_right_hold_recovery_actual_20261207/recovery_timing.png)

`quest_research_batch.py run` 的 `--recover` 用于这个已经核对的暂停事件。它绑定原事件的 HOLD 清单，执行前核验单程计划及同一代码版本的零运动结果。回位全程使用 HOLD 起点和原试验起点两个走廊；到达原起点且反馈稳定后才更新 HOLD 记录。后续试验从新的 HOLD 记录重新核对起点。 [受守卫的单程计划](../reports/teleop_research_right_hold_recovery_guarded_plan_20261207/batch.json) · [匹配预演](../reports/teleop_research_right_hold_recovery_guarded_preview_20261207/result.json)

回放执行器现在复用同一周期中已验证的目标 FK。提交前仍重新读取新鲜反馈并检查编码器前导。关节向量逐项相同时复用上一条几何检查，有任何变化则重查实测位置和整段路径。仍按原 40 ms 截止，已发出但迟到的目标以单独标记写入日志，随后停批。用第一轮记录的姿态做离线几何对照，编码器向量相同时 p95 从 2.62 降至 1.33 ms，向量变化时从 2.64 降至 2.00 ms，检验出的目标位姿完全一致。该优化的 50 Hz 真机节拍待复测。 [离线几何耗时](../reports/teleop_research_right_stop_20261207_live/offline_geometry_timing.json)

全局几何缓存的单独离线对照在 12 段产生了完全相同的关节序列与投影状态，规划 p95 的逐段变化中位数约为 +0.007 ms。这支持优先验证同一控制周期内的直接几何复用。 [缓存对照结果](../reports/teleop_research_exact_geometry_20261207/results.json)

## 固定提交相位对照

已完成的两轮右臂停手中，从规划结束记录到首条 CAN 帧耗时 p95 为 8.36–9.83 ms，帧组本身的耗时 p95 为 0.49–0.63 ms。停批轮的超期帧组也有单独记录。 [提交阶段复核](../reports/teleop_research_right_stop_20261207_live/submission_audit.json)

使用上一批右臂 50 Hz 拟合的关节响应模型，把每轮的关节目标、首末提交时刻及整段时长固定，只改变中间点的提交时刻。将过早的提交补齐到每周期第 14 ms，预计两轮停手的提交间隔 p5–p95 宽度由 16.11 和 13.37 ms 降至 6.12 和 3.23 ms，平均增加 4.05 和 4.95 ms 延迟。模型里的 TCP 线跃度 p95 分别降低 10.6% 和 14.2%。响应模型低估了实测绝对跃度。这组数据用于挑选候选和估算延迟代价。 [时序模型](../reports/teleop_research_right_stop_20261207_live/cadence_floor_14ms.json) · [同轴图](../reports/teleop_research_right_stop_20261207_live/cadence_floor_14ms.png)

`--paired-submit-offset-ms 14` 生成目标完全相同的一对计划。试验配置在前向中间点等到周期内的 14 ms 再查最新编码器状态并提交。最后一点不使用 14 ms 相位，仍按前后目标的关节和 TCP 速度上限留出实际最短间隔。返程继续使用已检查的原路和现有节拍，40 ms 超期门槛继续生效。因为现场提交前仍需校验反馈，实机延迟可能高于时序模型的估值。更新版本已经仿真核对，实机前需重新做匹配的 CAN 零运动预演。

两次重复采用 **A/B/B/A** 的顺序。双臂批次只反转各臂内的候选次序，臂序仍由批次计划固定。复现报告保留每组顺序、相同 CAN 载荷的重复波动，以及控制周期到反馈和提交到反馈两条延迟估计。历史右臂 50 Hz 批次四轮载荷完全相同，实测 TCP 线跃度 p95 仍在 10,000–15,900 mm/s³ 之间。节拍候选要求使用相同载荷、逐对缩小提交间隔波动，并通过包含主机处理的控制到反馈延迟门槛。 [历史重复性和延迟](../reports/teleop_research_50hz_right_20261207_live/repeatability_and_control_lag.json)

另用旧日志把等待之后的工作量取两个边界。若等待之后只剩已记录的发帧阶段，10 ms 和 14 ms 都缩小两轮的提交间隔分布。若规划结束到 SDK 返回的整段都在等待之后，14 ms 在第二轮对应两次模型超期，10 ms 对应一次。后者固定使用记录中的控制 tick，会高估部分等待开销，用于评估最坏情况风险。 [提交相位压力模型](../reports/teleop_research_right_stop_20261207_live/pacing_post_wait_sensitivity.json)

```bash
source ./activate_quest.sh
python scripts/quest_research_plant.py reports/teleop_research_right_stop_20261207_live \
  --cadence-model reports/teleop_research_50hz_right_20261207_live/response_fit.json \
  --completion-floor-ms 14 --output reports/提交相位模型.json
python scripts/quest_research_batch.py simulate reports/teleop_research_right_stop_paced_balanced_20261207 \
  --repeats 2 --output reports/提交相位仿真
```

[同路径对照计划](../reports/teleop_research_right_stop_paced_balanced_20261207/batch.json) · [仿真往返记录](../reports/teleop_research_right_stop_paced_balanced_20261207_verified_offline/result.json)

右臂回位后，A/B/B/A 的四轮 CAN 零运动预演全部完成。每轮核对 416 个前向点和 416 个回程点，四轮候选关节目标逐点相同。两轮节拍候选中，前向从控制 tick 到几何及相位准备就绪的最大用时为 32.30 和 27.18 ms。实际提交前仍会做反馈复核，之后才下发 CAN 目标。 [四轮预演核对](../reports/teleop_research_right_stop_paced_balanced_20261207_zero_motion/preview_verification.json)

按每点原定截期核算，第一轮节拍候选的最小剩余时间是 5.80 ms。前一点的规划与几何复核在 tick 后 31.85 ms 就绪，本点比计划晚启动 13.36 ms，随后用 20.84 ms 达到提交准备阶段。这两点的几何复核均超过 14 ms 相位，缩短相位等待无法缓解这次连续拥塞。两点引用的 Quest 序号均为 22589。原始输入在 22585–22594 连续收到，头显采样间隔 10.75–11.47 ms、主机到达间隔 10.52–11.68 ms，A 键持续按下。 [原始输入日志](../data/quest_20261207_073941_1i3odlb4/can0/events.jsonl)

作为敏感性检查，同一右臂的实际回位共有 606 次提交，准备就绪到 SDK 返回的耗时 p95 为 4.41 ms、p99 为 6.84 ms，有 10 次超过上述余量。回位路径和负载与节拍对照不同，实际超期情况需用该对照测量。 [逐轮截期余量](../reports/teleop_research_right_stop_paced_balanced_20261207_zero_motion/preview_deadline_budget.json)

```bash
python scripts/quest_research_metrics.py reports/teleop_research_right_stop_paced_balanced_20261207_zero_motion \
  --preview-budget --reference-run reports/teleop_research_right_hold_recovery_actual_20261207 \
  --output reports/提交余量复核.json
```

右臂四轮 A/B/B/A 真机对照全部完成，共四次验证回位。最差回位误差为 TCP 0.112 mm、单关节 0.012°。有序 CAN 目标帧的 ID 和载荷四轮完全一致。换成 14 ms 相位后，两次配对的前向最长提交间隔从 37.90 和 36.66 ms 降至 27.45 和 26.03 ms。四轮的前向提交间隔均小于 40 ms，往返均无超期点。TCP 线跃度 p95 两次分别降低 12.9% 和 13.4%，关节跃度降低 11.5% 和 6.7%，TCP 角跃度降低 12.4% 和 12.8%。TCP 跟踪 RMSE 为基线 0.345–0.349 mm、候选 0.330–0.340 mm。 [完整实测](../reports/teleop_research_right_stop_paced_balanced_20261207_live/metrics.json) · [往返同轴图](../reports/teleop_research_right_stop_paced_balanced_20261207_plots/can0.png)

实际 tick 到 MOVE_J 返回的中位时间增加 8.00–8.49 ms。在 50 Hz 对齐后的相关峰估计中，计划 tick 到平移反馈两对分别增加 20 和 0 ms，角向两对均增加 20 ms。录制持键停手窗口内四轮最大残余位移为 2.57–2.62 mm，均未达到距窗口末次反馈 0.5 mm、1° 持续 200 ms 的收敛条件。14 ms 相位改善了这个片段的提交节拍和运动跃度，持键停手拖尾及角向响应仍需独立片段验证。 [逐轮延迟和停手指标](../reports/teleop_research_right_stop_paced_balanced_20261207_live/metrics.json)

### 主机计算和唤醒耗时

`quest_research_compute.py` 用真实停手试验的逐点编码器记录离线运行同一闭环控制器。虚拟时钟用于测连续计算耗时，`--realtime` 按计划周期等待，另外测原定 tick 到实际启动的间隔。每点分别记单调时间和调用线程 CPU 时间。

```bash
source ./activate_quest.sh
python scripts/quest_research_compute.py \
  reports/teleop_research_right_stop_paced_balanced_20261207/001_can0_current.json \
  reports/teleop_research_right_stop_20261207_live/01_01_can0/events.jsonl \
  --realtime --output reports/主机计算和唤醒.json
```

不等待的两次单线程回放中，从读取模拟编码器到轨迹审计的用时 p95 是 2.62–2.96 ms。两次按实际周期等待的默认调度回放，p95 为 12.53–12.57 ms。固定到本机性能核心 CPU 4 的两次复测把计算阶段 p95 降到 10.42–10.53 ms，同时 tick 启动延迟 p95 从约 0.10 ms 增至 0.72–0.87 ms，两次复测的最坏总耗时改善方向相反。用独立编码器记录复核时，固定核心把计算 p95 从 12.63 降到 9.58 ms，启动延迟 p95 从 0.105 增至 0.177 ms。六轮均复现录制的全部 416 个关节目标。固定核心对带实时 CAN 接收的进程还有待验证，下一批实机对照使用默认调度。 [主机耗时复测数据](../reports/teleop_research_compute_20261207/host_timing_summary.json) · [同轴图](../reports/teleop_research_compute_20261207/host_timing.png)

### 同一周期内的几何复用

用 `quest_research_compute.py --geometry-reuse` 可以单独比较正运动学和自碰撞判定的复用。每次读入录制编码器样本时清空缓存。自碰撞复用沿用 `Model.validate` 的精确键，先执行本次的关节限位检查，再查同一关节向量的成功检查记录。每轮核对往返的计划关节目标、目标 TCP 和反馈 TCP。

右臂停手和左臂转腕分别完成八轮连续计算对照。只复用自碰撞判定时，右臂调用线程 CPU 耗时 p95 从 2.42–2.52 ms 降到 1.70–1.73 ms，左臂从 3.63–3.71 ms 降到 2.97–3.01 ms。只复用正运动学时约 70% 的调用命中，耗时没有稳定改善。所有轮次的往返几何结果均逐点一致。 [逐轮数据](../reports/teleop_research_geometry_reuse_20261207)

再用实际 50 Hz 周期逐臂做四轮离线对照。右臂使用独立一轮的实测编码器记录，处理耗时 p95 从 12.02–12.05 ms 降至 9.72–9.94 ms，最长耗时从 15.99–16.13 ms 降至 12.53–12.82 ms。左臂使用零运动记录，p95 从 13.12 降至 10.71–11.70 ms，其中一轮的单点达 34.25 ms，调用线程 CPU 计时为 24.46 ms。所有轮次仍逐点复现往返关节和 TCP 数据。该收益还需在实时 CAN 反馈下复验。 [右臂基线](../reports/teleop_research_geometry_reuse_20261207/real_right_1_none.json) · [右臂复用](../reports/teleop_research_geometry_reuse_20261207/real_right_2_collision.json) · [左臂最长周期](../reports/teleop_research_geometry_reuse_20261207/real_left_3_collision.json)

`pair-collision-reuse` 从已有的闭环计划生成一对单变量对照，保留起点、输入、限额和提交相位。每个控制周期开始时清空自碰撞复用记录，MOVE_J 前仍读最新编码器并验证关节前导。重复轮次按 A/B/B/A 执行。

```bash
python scripts/quest_research_batch.py pair-collision-reuse \
  reports/teleop_research_right_stop_paced_balanced_20261207 --candidate current-paced \
  --output reports/右臂碰撞复用计划
python scripts/quest_research_batch.py simulate reports/右臂碰撞复用计划 \
  --repeats 2 --output reports/右臂碰撞复用仿真
python scripts/quest_research_batch.py run reports/右臂碰撞复用计划 \
  --repeats 2 --output reports/右臂碰撞复用零运动预演
```

右臂在同一 14 ms 相位完成四轮复用对照和回位，CAN 目标载荷完全一致。开启复用后，tick 到几何就绪的 p95 两对分别减少 1.68 和 2.42 ms，前向最长提交间隔从 34.02 和 33.78 ms 降到 31.21 和 30.23 ms。计划 tick 到平移和角向反馈的估计均为 60 ms。两次配对的 TCP 线跃度 p95 分别下降 9.9% 和上升 4.3%，继续把复用作为几何计算优化评价。四轮最大回位误差为 0.110 mm、0.010°。 [匹配预演](../reports/teleop_research_right_collision_reuse_20261207_zero_motion/preview_deadline_budget.json) · [真机指标](../reports/teleop_research_right_collision_reuse_20261207_live/metrics.json) · [往返同轴图](../reports/teleop_research_right_collision_reuse_20261207_plots/can0.png)

## 左臂转腕验证

左臂可从这次零运动停批中自动提取带余量的共同片段。`quest_research_reserve.py` 核对原批次摘要和停批原因，从已观察到的候选序列选取满足规划余量的前缀，并保留原有控制限额。该工具只接受零运动预演的关节偏移停批记录。生成的新计划需再次通过零运动预演。

```bash
source ./activate_quest.sh
python scripts/quest_research_reserve.py reports/teleop_research_50hz_20261207 \
  reports/teleop_research_50hz_20261207_preview_v2 --arm can1 \
  --joint-reserve-deg 1.85 --output reports/左臂余量计划
python scripts/quest_research_batch.py run reports/左臂余量计划 --output reports/左臂余量预演
```

左臂两种配置各保留 128 个测试点和 128 个回程点，零运动预演的峰值单关节偏移为 4.04°，前向周期中位数为 20.11–20.12 ms。原来的 6° 硬上限继续生效。 [闭环计划](../reports/teleop_research_50hz_left_reserve_20261207/batch.json) · [匹配预演](../reports/teleop_research_50hz_left_reserve_20261207_preview/result.json) · [关节偏移和周期对照图](../reports/teleop_research_50hz_left_reserve_20261207_plots/can1.png)

在这个 128 点片段上，左臂用原 50 Hz 节拍完成自碰撞复用的四轮真机对照，右臂保持。四轮 CAN 目标载荷一致，均通过回位，最大回位误差 TCP 0.146 mm、单关节 0.017°。复用使几何就绪 p95 两对分别减少 1.07、1.26 ms。tick 到提交中位时间增加 1.05–1.44 ms，角向相关峰延迟两对均相等，其中一对的平移延迟增加一个 20 ms 周期。TCP 线跃度两对变化方向不同，当前实测支持把复用用作计算优化。 [匹配预演](../reports/teleop_research_left_collision_reuse_20261207_zero_motion/command_audit.json) · [真机指标](../reports/teleop_research_left_collision_reuse_20261207_live/metrics.json) · [往返同轴图](../reports/teleop_research_left_collision_reuse_20261207_plots/can1.png)

追加的零空间姿态权重搜索覆盖两臂 84 个离线片段对照。用两批真机数据分别拟合的响应模型复核时，左臂姿态增益 3 的调参跃度中位数相对基线低约 0.04%，纯转腕留出片段的最大单关节偏移从 37.09° 升至 37.24°。较强的关节偏移惩罚能减小部分关节行程，但左臂纯转腕留出片段的末端误差变大。现有实测证据仍以右臂两次 IK 为优先候选。候选排名按全局和单臂报告，并同时检查平移、转腕时延及调参与留出数据的完整性。闭环真机报告也补充了转腕响应时延及回起点误差。 [姿态权重网格](../reports/teleop_research_posture_20261207/ranking.json) · [独立响应模型复核](../reports/teleop_research_posture_fits_20261207/replay/ranking.json) · [真机角向指标](../reports/teleop_research_closed_20261207_live/metrics_with_angular_lag.json)

## 双手同时输入的时序

07:39 正式基准逐手录制。07:25 USB 试录保留两段约 3.2 秒的双手同时按键且均有效追踪的片段。`--bimanual-window` 让两个预演进程共享回放时钟，保留原始到达间隔并读 CAN 反馈。按 Quest 帧序号对齐两臂候选目标，记录两臂都使用三次 IK 与仅右臂使用两次 IK 的差异。两种配置交替运行，每一对均要求两臂覆盖指定按键窗口；窗口开始或结束的候选目标相差超过 40 ms、或窗口内退出跟随时，该对会保留明细并排除出汇总。

```bash
source ./activate_quest.sh
python scripts/quest_raw_preview.py data/quest_20261207_072533_3vie1wad \
  --bimanual-window 446661:446953 --bimanual-window 459909:460197 --repeats 2 \
  --output reports/双手原始输入零运动对照
```

共做四对零运动对照，两对覆盖完整。右臂改为两次 IK 后，输入到候选目标延迟 p95 的配对变化中位数为右臂 +0.72 ms、左臂 +0.35 ms。同一 Quest 帧两臂出点时差的 p95 分别从 8.06 降至 4.86 ms、从 10.47 升至 11.50 ms。另一片段在两种配置各有一次左臂提前结束跟随，当时静止的编码器位置约束下找不到可接受的候选点。该轮数据用于核对并行规划时序，双臂同时运动的跟踪与顺滑度仍待实测。 [双手配对汇总](../reports/teleop_research_bimanual_20261207/comparison.json) · [各臂预演记录](../reports/teleop_research_bimanual_20261207/result.json)

04:07 的历史实机日志另有两段双手同时按键，持续 0.76 和 0.57 秒。42 个同帧目标的两臂 MOVE_J SDK 调用完成时差 p50 为 3.21 ms、p95 为 10.85 ms。这些时刻量到主机 SDK 返回。每臂在同一输入窗口内还可能选到不同的 Quest 帧，报告会同时列出每臂提交数量和同帧配对数量。 [历史双臂时间轴](../reports/teleop_research_bimanual_historical_20261207/timing.json) · [第一段的 Quest、MOVE_J 与反馈同轴图](../reports/teleop_research_bimanual_historical_20261207_plot/timing.png)

## Ruckig 限跃度与反向实验

离线入口另提供 Ruckig 0.12.2 社区版的逐目标对照。每个 20 ms 控制周期从上次接受的位置、速度和加速度求解，目标来自现有受约束差分 IK。比较 80 rad/s³ 零终端速度、80 和 180 rad/s³ 估计终端速度，以及将 Ruckig 位移步长与原位移步长混合的版本。估计终端速度取相邻目标的差分并约束在当前期望运动方向。反馈前导、位置范围、TCP 步幅和禁越过当前目标等检查优先，截短后从接受的步长重建状态。混合或保护截短后的轨迹按实际输出计算跃度。Ruckig 只在显式选择这些离线候选时加载。 [Ruckig 状态到状态接口](https://docs.ruckig.com/tutorial.html) · [实验使用的 PyPI 版本](https://pypi.org/project/ruckig/0.12.2/)

```bash
source ./activate_quest.sh
python -m pip install --only-binary=:all: --no-deps --target /tmp/nero-ruckig ruckig==0.12.2
export PYTHONPATH="/tmp/nero-ruckig${PYTHONPATH:+:$PYTHONPATH}"
python scripts/auto_research_teleop.py data/quest_20261207_073941_1i3odlb4 \
  --clips reports/teleop_smoothness_inputs/baseline_20261207_073941_clips.json \
  --candidate current --candidate two-iterations --candidate jerk-ramp-80 \
  --candidate ruckig-rest-80 --candidate ruckig-moving-80 --candidate ruckig-moving-180 \
  --response-fit reports/teleop_research_closed_20261207_live/response_fit.json \
  --output reports/Ruckig对照
python scripts/quest_research_rank.py reports/Ruckig对照 --output reports/Ruckig对照/ranking.json
python scripts/quest_research_metrics.py reports/Ruckig对照 --offline-phases \
  --output reports/Ruckig对照/translation_phases.json
```

四个平移与反向片段以映射位移最大的基座轴作比较。用 50 Hz 网格、居中七点三阶 Savitzky–Golay 算速度、加速度和跃度。连续三个样本沿同一方向达到 20 mm/s 判定起步或反向，反向固定用相反方向。每次对照最多容许 300 ms 后达到阈值，之后记为未测到。停手尾移沿用手工标记的静止窗口。

72 个离线对照中，`ruckig-rest-80` 的调参片段跃度比值中位数为 0.318，但 12 段的平移 RMSE 中位数由 7.03 升至 22.79 mm，转角 RMSE 由 3.12 升至 9.01°。四个起步片段的指令额外延迟为 40–60 ms，反向额外延迟为 40–60 ms。约 26% 的控制步被现有包络截短。两个估计终端速度配置也都在 6 个留出段超出门槛，其中 `ruckig-moving-80` 有一次反向的模拟反馈在 300 ms 内未达到阈值。三组都停留在离线阶段。 [候选和门槛结果](../reports/teleop_research_ruckig_20261207/ranking.json) · [起步与反向指标](../reports/teleop_research_ruckig_20261207/translation_phases.json) · [右臂留出段同轴图](../reports/teleop_research_ruckig_20261207_plots/010_can0.png)

右臂留出反向段 `can0:22122` 的可达投影由 1 次增到 5 次，片段末点相对映射手柄的指令误差由 5.05 增到 46.69 mm。现有逻辑在投影时用接受的位置更新局部锚点，手停后会保持该位置。应同时看尾移和末端偏差，以免把大误差下的稳定误判为改善。 [逐点实验日志](../reports/teleop_research_ruckig_20261207/010_can0_ruckig-rest-80.jsonl)

随后用首批实机反馈独立拟合的响应模型，比较 5%、10%、20% 和 40% 四种混合比重。用上面的命令替换候选为 `current` 与 `ruckig-blend-05`、`ruckig-blend-10`、`ruckig-blend-20` 或 `ruckig-blend-40`，并改用下方的首批响应拟合。10% 混合在四段的指令起步和反向中均无可分辨的额外延迟（步长 20 ms），但仍有 3 个留出段超出门槛。20% 混合的调参跃度比值中位数为 0.953，停手尾移中位数由 3.17 降至 2.94 mm，同样有 3 个留出段超限。40% 混合有 5 个留出段超限。 [首批响应拟合](../reports/teleop_research_posture_fits_20261207/independent_response_fit.json) · [低比重混合排名](../reports/teleop_research_ruckig_mild_20261207/ranking.json) · [20% 与 40% 混合排名](../reports/teleop_research_ruckig_blend_20261207_v2/ranking.json)

把静止窗末点的位置和转角误差纳入筛选后，用同样的 12 个片段复跑。5%、10%、20% 和 40% 混合分别有 4、3、5 和 5 个留出段超限。此轮使用同一批留出数据复核，结果用于排除候选。 [含停手末点门槛的结果](../reports/teleop_research_ruckig_stop_gate_20261207/ranking.json)

## 同时平移和转腕、反向的受限片段

离线相位分析从 50 Hz 输入时间轴选取至少连续三个样本、平移速度达到 35 mm/s 且转腕速度达到 20°/s 的窗口。几种配置在相同的输入样本上比较平移误差、转角误差和三类跃度。记录的右臂两个混合片段各有 64 和 63 个符合条件的样本，分布在多个窗口。左臂两个片段各有 0 和 25 个。根据转角残差临时增加第三次 IK 的方案与固定两次或三次的结果近似重合。在基线的每四个控制点取样一次，尺度化雅可比的最小奇异值最低约 0.069，均未进入当前 0.060 的附加奇异阻尼区间。降低握持滤波器速度估计的下降带宽也未通过留出筛选。 [分相位 A/B](../reports/teleop_research_adaptive_ik_20261207/phases.json) · [滤波对照](../reports/teleop_research_grip_decay_20261207/ranking.json)

从基准另选两臂各一段平移加转腕和一段反向，用 `replay_from`、`replay_until` 指定原始按键段内的回放窗口。两类计划均通过 TCP 22 mm、转角 8°、单关节 6° 和 TCP 速度 50 mm/s 的离线检查。混合片段统一慢放六倍，反向片段慢放五倍。混合片段中的两种输入强同时重叠仍较短，计划用于受限路径复验。 [混合片段与计划](../reports/teleop_research_mixed_20261207_scale6/batch.json) · [反向片段与计划](../reports/teleop_research_reversal_20261207/batch.json)

`quest_research_batch.py simulate 批次目录 --output 新目录` 使用虚拟时钟和固定在起点的编码器数据，执行真实闭环求解和路径检查。结果标记为仿真，设备执行仍要求同一版本的 CAN 零运动预演。慢放八倍后，左右反向和右臂混合片段的两种配置都完成模拟往返。左臂混合片段的后段在固定反馈条件下仍触发单关节速度限额，且该短段没有达到三个样本的强重叠判据，继续留作离线分析。 [右臂混合及左臂模拟停止记录](../reports/teleop_research_mixed_20261207_simulated/result.json) · [双臂反向模拟](../reports/teleop_research_reversal_20261207_simulated/result.json)

`pair-submit-phase` 从同一受限计划生成两种相位，保持支臂、起点、输入、几何复用和路径限额相同。先用右臂反向留出片段 `22307–22388`，再单独使用右臂混合留出片段 `23876–24009`。原始混合片段在走廊内保留一个 3 样本的强重叠窗口，八倍慢放后按实际 50 Hz 时间轴核对跟踪。反向的检测阈值从原始输入的 20 mm/s 按慢放倍数转换为 2.5 mm/s，仍要求连续 3 个样本与原方向一致。测得的延迟用实际硬件毫秒报告。 [反向计划](../reports/teleop_research_reversal_phase_20261207/batch.json) · [混合计划](../reports/teleop_research_mixed_phase_20261207/batch.json)

```bash
source ./activate_quest.sh
python scripts/quest_research_batch.py pair-submit-phase reports/teleop_research_reversal_20261207_scale8 \
  --candidate current --channel can0 --baseline-ms 14 --compare-ms 10 --collision-reuse \
  --output reports/右臂反向相位对照
python scripts/quest_research_batch.py simulate reports/右臂反向相位对照 \
  --repeats 2 --output reports/右臂反向相位仿真
python scripts/quest_research_batch.py run reports/右臂反向相位对照 \
  --repeats 2 --output reports/右臂反向相位零运动预演
```

右臂反向片段完成四轮实机对照，四轮的全部 CAN 目标载荷一致，最大回位误差为 TCP 0.073 mm、单关节 0.008°。10 ms 相位把 tick 到提交的中位时间分别提前 5.00、5.29 ms，两对的最长前向提交间隔从 29.50、26.63 ms 变为 26.45、26.21 ms。TCP 线跃度 p95 分别降低 13.2%、2.4%，提交间隔 p5–p95 宽度分别变化 −0.01、+0.38 ms。整段计划 tick 到平移反馈的相关峰四轮均为 60 ms。反向窗口单独估计时，两对分别从 60 降至 40 ms、保持 40 ms，估计分辨率为一个 20 ms 控制周期。 [逐轮数据](../reports/teleop_research_reversal_phase_20261207_live/metrics.json) · [反向同轴图](../reports/teleop_research_reversal_phase_20261207_plots/can0.png)

右臂混合动作也完成四轮，CAN 目标载荷四轮一致，最大回位误差为 TCP 0.072 mm、单关节 0.013°。10 ms 相位使提交中位时间提前 5.03–5.15 ms，前向最长提交间隔从 32.20–33.12 ms 降至 29.25–30.34 ms。计划 tick 到角向反馈的相关峰两对均从 60 降至 40 ms，平移两对分别增加和减少一周期。强重叠窗口原始 3 个样本，在慢放中得到 24–25 个反馈采样点。该窗口 10 ms 的 TCP 跟踪误差为 0.353–0.358 mm，14 ms 为 0.346–0.414 mm。TCP 线跃度 p95 两对分别下降 35.9% 和 10.2%。综合两个独立留出片段，10 ms 优先用于后续右臂实时输入验证，较长的混合片段和左臂同类动作仍需复测。 [逐轮数据与重叠窗口](../reports/teleop_research_mixed_phase_20261207_live/metrics.json) · [平移、转腕和提交同轴图](../reports/teleop_research_mixed_phase_20261207_plots/can0.png)

左臂旧反向截取片段只检出一个达到阈值的方向。将留出窗口改为 `17733–17833` 后，离线检测到正向启动和负向接续，原始起步标记为 17739，反向标记为 17821。片段按八倍慢放生成 441 个 50 Hz 点，固定编码器仿真完整通过 22 mm、8°、6° 和 50 mm/s 的几何与速度约束。 [标记](../reports/teleop_smoothness_inputs/left_reversal_two_directions_20261207_073941_clip.json) · [检测结果](../reports/teleop_research_left_reversal_bidirectional_20261207_offline/phases.json) · [仿真](../reports/teleop_research_left_reversal_bidirectional_20261207_simulated/result.json)

该片段的 0 ms 与 10 ms 对照完成四轮零运动预演。基线实机轮完成往返并回位，第二轮在首个运动目标前因左臂反馈过期触发监督联锁，余下两轮取消。联锁比工作进程报告反馈就绪早 615 ms，该轮的运动和 HOLD 帧数均为零。停批后只读巡检 4 s，每臂共 301 次均通过，左臂各反馈分量的最大年龄为 22.84 ms，编码器距最后一次核验 HOLD 的最大单关节偏差为 0.010°，两条 CAN 口发帧增量均为零。旧联锁只有汇总原因，尚无法定位是哪路反馈先过期。新版在同一阈值下会保留控制器、夹爪和各关节驱动的反馈年龄。 [停批时间轴](../reports/teleop_research_left_reversal_phase_20261207_live/abort_verification.json) · [只读巡检](../reports/teleop_research_left_reversal_phase_20261207_live/feedback_passive_after_abort.json)

## 实时输入提交相位预演

右臂的普通 Quest 预演可显式开启 10 ms 相位。IK 和几何处理结束后，早于相位的候选等待至相位时间。松开 A、按下 B、追踪丢失或输入代次变化会提前唤醒等待。随后用现有的 CAN 反馈、输入和关节路径检查决定候选是否生效。另用带注入边沿的独立轨迹副本做四轮零运动验证，捕获到 16 次等待期间的候选取消，其中 5 次松 A、5 次按 B、6 次右手丢踪。16 个周期均无候选目标输出，运动帧均为零。 [注入轨迹标记](../reports/teleop_research_raw_phase10_interruptions_20261207_input/interrupted_input.json) · [取消核对](../reports/teleop_research_raw_phase10_interruptions_20261207/interruption_verification.json)

```bash
./scripts/quest_session.sh teleop --arms can0 --preview --rotation --right-preview-submit-ms 10
source ./activate_quest.sh
python scripts/quest_raw_preview.py data/quest_20261207_073941_1i3odlb4 \
  --clips reports/teleop_smoothness_inputs/baseline_20261207_073941_clips.json \
  --clip can0:22122 --clip can0:23876 --compare submit-phase --repeats 2 \
  --output reports/右臂实时提交相位预演
```

未修改的右臂原始输入完成八轮回放，四对中有三对完整覆盖按键窗口。两对起停和反向记录中，10 ms 相位把同次接手内的候选间隔 p95 分别缩短 3.56、3.86 ms，主机收到输入到候选的 p95 分别缩短 5.25、0.01 ms。完整的混合动作一对中，这两个指标分别增加 0.93、0.81 ms。实时输入的收益随片段变化，因此 10 ms 仍作为预演候选。 [原始输入时间轴对照](../reports/teleop_research_raw_phase10_20261207_timestamp_audit/comparison.json)

在三轮完整 0 ms 基线的时间轴上，另离线估算相邻候选的 15 ms 最小间隔。保持原记录的输入选择、计划结束时刻和检查耗时，按 `max(原候选时刻, 同次接手的上一个候选时刻 + 15 ms)` 计算时刻，并排除模型中已经遇到松键或 40 ms 截期的样本。该方法把三轮的 p5–p95 间隔宽度分别缩小约 2.31、3.87、2.73 ms，额外等待 p95 为 1.33–2.66 ms。模型对照用于挑选下一轮零运动候选。 [调度敏感性数据](../reports/teleop_research_raw_phase10_20261207_timestamp_audit/proposal_schedule_sensitivity.json)

右臂零运动预演也支持同次接手内的最小候选间隔。计时基准是上一条通过检查并进入日志的候选，新接手以及丢弃超期目标后的重锚会重新开始计时。等待仍可被松键、停止键、丢踪或传输状态变化唤醒，并且在等待后重新核对输入、编码器和故障状态。

```bash
./scripts/quest_session.sh teleop --arms can0 --preview --rotation --right-preview-min-submit-ms 15
source ./activate_quest.sh
python scripts/quest_raw_preview.py data/quest_20261207_073941_1i3odlb4 \
  --clips reports/teleop_smoothness_inputs/baseline_20261207_073941_clips.json \
  --clip can0:22122 --clip can0:23876 --compare submission-spacing --repeats 3 \
  --output reports/右臂候选间隔预演
```

用原始起停、反向和混合片段完成了三组换序、共 18 轮零运动预演。15 ms 方案的 1,971 个受约束间隔都达到下限，最短实测为 15.13 ms。相对现版，六对里五对的候选间隔 p5–p95 宽度收窄，变化中位数为 −2.98 ms。主机收到输入到候选的 p95 变化中位数为 −0.02 ms，超过 40 ms 的停顿次数未出现一致改善。固定 10 ms 相位在六对中的四对收窄间隔分布，变化中位数为 −2.03 ms。 [三配置原始回放结果](../reports/teleop_research_raw_spacing15_20261207/comparison.json)

同一注入轨迹在 15 ms 模式下触发 5 次等待期间的取消，包括松 A 两次、按 B 两次、右手丢踪一次，关联的周期均没有候选输出。实机有限回放的最小间隔以 MOVE_J 返回时刻为基准，和实际 TCP、关节速度所需的最短时间取较大值。最后一点继续遵循原有速度约束，40 ms 截期覆盖全部点。 [等待取消审计](../reports/teleop_research_raw_spacing15_interruptions_20261207/interruption_verification.json) · [有限回放计划](../reports/teleop_research_reversal_spacing15_20261207/batch.json)

```bash
python scripts/quest_research_batch.py pair-submit-phase reports/teleop_research_reversal_20261207_scale8 \
  --candidate current --channel can0 --baseline-ms 10 --compare-min-submit-ms 15 --collision-reuse \
  --output reports/右臂反向间隔对照
python scripts/quest_research_batch.py simulate reports/右臂反向间隔对照 \
  --repeats 2 --output reports/右臂反向间隔仿真
python scripts/quest_research_batch.py run reports/右臂反向间隔对照 \
  --repeats 2 --output reports/右臂反向间隔零运动预演
```

右臂反向的四轮实机对照均通过回位，最大回位误差为 TCP 0.090 mm、单关节 0.008°。四轮 CAN 目标载荷一致。15 ms 方案的 718 个受约束实机间隔均通过，最短为 15.36 ms。该方案比固定 10 ms 提前约 3.04–3.16 ms 提交，平移反馈相关峰一对提前 20 ms、一对相同，末点保持后的最大残余位移两对分别减少 0.61 mm、0.14 mm。前向最长提交间隔从 25.05–28.05 ms 增至 32.20–33.51 ms，间隔 p5–p95 宽度两对分别增加 4.67 ms、3.32 ms，TCP 线跃度 p95 分别增加 7.4%、2.5%。这批反向实机优先保留固定 10 ms 作为顺滑度候选。 [实机指标](../reports/teleop_research_reversal_spacing15_20261207_live/metrics.json) · [15 ms 下限核对](../reports/teleop_research_reversal_spacing15_20261207_live/spacing_verification.json) · [同轴图](../reports/teleop_research_reversal_spacing15_20261207_plots/can0.png)

从实机阶段时间戳核对，固定 10 ms 在两轮的 359 个内部点中分别安排了 328、341 次额外等待，15 ms 最小间隔分别安排了 97、95 次。这里的额外等待从几何和速度约束均就绪后起算。 [逐轮等待数据](../reports/teleop_research_reversal_spacing15_20261207_live/pacing_wait_budget.json)

## 原速混合动作验证

从正式基准的留出按键段重新选取两侧低速混合窗口。原始 Quest 帧和主机到达间隔用于离线采样，实机回放按原速运行 50 Hz 控制循环，并用实时编码器重算。两组都启用 `--enforce-submit-speed`，往返中在两次实际 SDK 返回之间检查由关节和 TCP 位移推导的最短间隔。每点仍受原 40 ms 截期限制。 [原速片段标记](../reports/teleop_smoothness_inputs/native_rate_qualified_20261207_073941_clips.json) · [双臂原速计划](../reports/teleop_research_native_rate_qualified_20261207/batch.json)

```bash
source ./activate_quest.sh
python scripts/quest_research_batch.py pair-submit-phase reports/teleop_research_native_rate_qualified_20261207 \
  --candidate current --channel can0 --baseline-ms 0 --compare-ms 10 --collision-reuse --enforce-submit-speed \
  --output reports/右臂原速相位对照
python scripts/quest_research_batch.py simulate reports/右臂原速相位对照 \
  --repeats 2 --output reports/右臂原速相位仿真
python scripts/quest_research_batch.py run reports/右臂原速相位对照 \
  --repeats 2 --output reports/右臂原速相位零运动预演
```

右臂每轮包含 46 个前向点，首末点相隔 0.90 s，四轮均完成回位。CAN 目标载荷完全一致。10 ms 将两对的前向提交间隔 p5–p95 宽度缩小 9.28、8.33 ms，TCP 线跃度 p95 分别降低 17.2%、11.1%，跟踪 RMSE 从 0.499–0.532 mm 降至 0.450–0.480 mm。实际 tick 到 SDK 返回的中位时间增加 2.63–3.17 ms。把原录制的主机到达时刻对齐到首个实机计划 tick 后，到 SDK 返回的 p95 为基线 28.89–31.56 ms、候选 29.85–30.20 ms。这个估计包含回放时钟漂移，起点为记录的主机收帧时刻。最大往返目标速度为 TCP 21.53 mm/s、单关节 13.48°/s。该窗口有平移与转腕，未达到强重叠窗口的速度判据。 [实测对照](../reports/teleop_research_right_native_rate_phase_20261207_live/metrics.json) · [发点速度复核](../reports/teleop_research_right_native_rate_phase_20261207_live/submit_speed_verification.json) · [原速同轴图](../reports/teleop_research_right_native_rate_phase_20261207_plots/can0.png)

左臂四轮各包含 31 个前向点，首末点相隔 0.60 s，全部回位，CAN 目标载荷一致。10 ms 将提交间隔 p5–p95 宽度缩小 3.25、8.18 ms，tick 到 SDK 返回的中位时间增加 4.19、4.73 ms。TCP 线跃度 p95 分别增加 10.0%、降低 4.1%，关节跃度 p95 增加 11.9%、53.2%，TCP 角跃度 p95 增加 41.8%、22.2%。实际关节反馈到提交目标的 TCP RMSE 为基线 0.574–0.685 mm、候选 0.650–0.660 mm。该短段无法稳定估计反馈相关延迟。四轮最大回位误差为 TCP 0.123 mm、单关节 0.022°。最大往返目标速度为 TCP 42.44 mm/s、单关节 13.73°/s。左臂保留现有节拍。 [实测对照](../reports/teleop_research_left_native_rate_phase_20261207_live/metrics.json) · [发点速度复核](../reports/teleop_research_left_native_rate_phase_20261207_live/submit_speed_verification.json) · [原速同轴图](../reports/teleop_research_left_native_rate_phase_20261207_plots/can1.png)

两臂原速批次的 8 轮均无超过 40 ms 的前向提交间隔。动态指标按 50 Hz 对齐，关节与平移线性插值，旋转用 SLERP，速度、加速度和跃度统一用七点三阶 Savitzky–Golay 估算并去除边缘点。实测来自录制输入的有限回放。更长的原速强混合动作和直接用头显操控时的物理响应仍待复测。

常规右臂跟随现可通过 `--right-submit-phase` 显式开启同一 10 ms 相位。默认仍为 0 ms。该选项使用原有的等待中断条件及提交前的输入、CAN 和几何检查。新增入口使用相同的注入输入副本做了四轮零运动验证，在等待期间取消 22 个候选，包含松 A、按 B 和右手丢踪。对应输入均未产生候选，四轮实发运动帧均为零。 [操作入口](OPERATIONS.md#记录位置和离线回看) · [新增入口中断核对](../reports/teleop_research_right_phase_option_interruptions_20261207/interruption_verification.json)

另从独立的右腕留出片段截取原速持键停手窗口。Quest 序号 23611–23690 内保留 44 个 50 Hz 点，持键静止窗从 23635 起。截取按当前几何、速度和停手前的位移筛选，使用原始位姿。四轮先经零运动核对，再完成实机回位。CAN 目标载荷一致，最大回位误差为 TCP 0.185 mm、单关节 0.023°，最大往返目标速度为 TCP 46.51 mm/s、单关节 13.33°/s。 [片段标记](../reports/teleop_smoothness_inputs/right_native_held_stop_20261207_073941_clip.json) · [发点速度复核](../reports/teleop_research_right_native_held_stop_20261207_live/submit_speed_verification.json) · [往返同轴图](../reports/teleop_research_right_native_held_stop_20261207_plots/can0.png)

这次 10 ms 相位在两对中分别将提交间隔 p5–p95 宽度缩小 5.14、9.93 ms。控制 tick 到 SDK 返回的中位时间增加 3.87、3.16 ms，TCP 线跃度 p95 分别下降 3.9%、增加 14.9%，关节跃度 p95 分别增加 3.1%、31.2%。持键窗内映射手柄仍移动约 0.59 mm，目标移动约 0.83 mm。实测尾移第一对从 1.50 降至 1.34 mm，第二对从 1.35 增至 1.44 mm。按 0.5 mm、1° 持续 200 ms 的判据，两对分别提前约 26 ms、推迟约 19 ms 进入收敛区。该片段未显示一致的拖尾收益，右臂相位继续按需开启。 [逐轮与停手指标](../reports/teleop_research_right_native_held_stop_20261207_live/metrics.json)

早先的一轮 0 ms 预演在已就绪后遇到驱动帧时间戳无效并停批，运动输出为零。随后的只读巡检检查了 247 次，没有复现无效时间戳。工作进程现在会在反馈联锁记录中保存被拒收的内核时间、接收墙钟和主机单调时间，反馈有效性与停批门槛继续沿用原值。 [初次停批日志](../reports/teleop_research_raw_phase10_20261207/01_can0_23876_phase0.log) · [时间戳只读检查](../reports/teleop_research_raw_phase10_20261207/kernel_timestamp_passive_check.json)

上面三个原速批次共 12 轮，均逐臂测试并在回位核验后结束。最大回位误差为 0.185 mm、0.023°，最长前向提交间隔为 29.91 ms。现有数据支持用 10 ms 减少右臂提交间隔波动。右臂拖尾、左臂跃度、较长的原速强混合动作和双臂同时运动仍需新的独立实机证据。

## 长程八轨迹验收

12 月 7 日 21:18 的长程实机遥操记录中，左臂在同一锚点下有 17 次超过 40 ms 的提交间隔，右臂有 66 次。两次同步长间隔分别约 103–104 ms 和 112 ms。对应窗口内 Quest 帧间隔最大 11.46 ms，主机接收间隔最大 12.63 ms。两臂对应的 MOVE_J 调用用时 72.30–91.56 ms，同期记录到工作进程处理 Quest 输入的间隔达 74–88 ms。当前日志无法区分 SDK 发帧、工作进程调度与日志写入的具体占比。零运动采集记录候选阶段并单独保留共享原始流。真机研究批次和开启 `--timing-audit` 的实机工作进程还会逐帧记录 CAN 发送调用的进入、返回与审计日志时刻。 [会话时间轴](../reports/teleop_long_diagnosis_20261207_211846/timing.json) · [右臂两次长间隔详表](../reports/teleop_long_diagnosis_20261207_211846/can0_shared_submit_gaps.json) · [左臂详表](../reports/teleop_long_diagnosis_20261207_211846/can1_shared_submit_gaps.json)

从这场历史日志选取四段 11.6–49.9 秒的输入作为调参数据，完整重放当前、转角残差触发的自适应 IK，以及 5 ms 因果重采样。自适应 IK 的位姿误差和跃度大体接近现版。5 ms 重采样在两个片段的平移 RMSE 分别增加 9.69 和 19.56 mm，另外两段下降，留待新轨迹的独立验收。 [历史调参片段](../reports/teleop_long_diagnosis_20261207_211846/tuning_clips.json) · [预先离线结果](../reports/teleop_long_diagnosis_20261207_211846/offline_diagnostic/results.json)

用户自由录制的方案为左四条、右四条。21:18 会话有 45 个完整持键段，其中一些持键段包含多个重复动作。按相对头显的平移、转腕形状和时间顺序标出八组候选，固定每组的第一遍调参和第二遍验收，并保留两遍连在一起的窗口。每个窗口用 `clip_id` 引用，同一按键段内可以保留多个窗口。原始事件文件仍用于取位姿、按键、Quest 时间、主机时间、下发和实测反馈。该会话没有单独的浏览器原始帧文件。 [实机录制会话](../data/quest_20261207_211846_5phza_7_/session.json) · [八组及逐遍标记](../reports/teleop_long_diagnosis_20261207_211846/eight_inferred_repeats.json) · [八组重复叠图](../reports/teleop_long_diagnosis_20261207_211846/eight_repeat_overlay.png) · [手柄同轴总览](../reports/teleop_long_diagnosis_20261207_211846/eight_trajectory_overview.png)

当前控制器在八组整窗的离线目标峰值为 TCP 377–900 mm/s，历史起点距当前实测 HOLD 约 94–277 mm。以当前 HOLD 为共同起点重算后，八组的规划单关节相对起点偏移仍为 30.5–58.6°。右臂三个整窗的目标半径约 138–239 mm，超过当前场地配置中右臂 100 mm 的许可半径。给实机计划准备命令加 `--require-complete`。任一点触发空间或速度约束时，准备命令报告候选、Quest 序号和第一个越界控制点，整条计划退回预检。每个子段实机结果须带自己的覆盖标记。 [整窗离线限额核对](../reports/teleop_long_diagnosis_20261207_211846/eight_full_route_preflight.json) · [实时只读 HOLD 样本](../reports/teleop_long_diagnosis_20261207_211846/current_hold_readonly.json) · [共起点重算](../reports/teleop_long_diagnosis_20261207_211846/hold_rebased_full/results.json)

```bash
source ./activate_quest.sh
python scripts/auto_research_teleop.py data/quest_20261207_211846_5phza_7_ \
  --clips reports/teleop_long_diagnosis_20261207_211846/eight_inferred_repeats.json \
  --candidate current --candidate grip-8hz --candidate projection-ease-1mm \
  --output reports/长程重复对照
python scripts/quest_research_rank.py reports/长程重复对照 --output reports/长程重复对照/ranking.json
```

8 Hz 手柄滤波和 1 mm 的投影回补过渡通过了 8 个独立遍次的相对误差与延迟门槛，调参跃度比值中位数接近 1.000。Ruckig 的移动终端方案显著减小了跃度，但 16 个遍次的跟踪、延迟或相关性均触发回退。5% 和 10% 混合也各有超限遍次。 [滤波和 IK 对照](../reports/teleop_long_diagnosis_20261207_211846/repeat_offline_ab/ranking.json) · [投影过渡对照](../reports/teleop_long_diagnosis_20261207_211846/projection_ab/ranking.json) · [Ruckig 对照](../reports/teleop_long_diagnosis_20261207_211846/ruckig_ab/ranking.json)

先选取 R2、L2 中能满足短段许可范围的部分。闭环慢放的固定编码器仿真先触到关节速度约束。在计划中启用 `--bounded-planner` 后，差分 IK 的关节步长和 TCP 步长提前按研究限额预留余量，反馈前导窗仍采用设备速度。两个闭环候选仍在转角达到限额时停在仿真。后续的固定路径对照直接使用预检通过的有限关节点，入口、实机反馈和往返联锁相同。 [右臂闭环仿真](../reports/teleop_long_diagnosis_20261207_211846/R2_bounded_simulated/result.json) · [左臂闭环仿真](../reports/teleop_long_diagnosis_20261207_211846/L2_bounded_simulated/result.json)

右臂 R2 固定段慢放五倍，左臂 L2 固定段慢放八倍，前向各为 101、121 点。两臂各完成四轮同载荷实机对照且均通过回位，最大回位误差为 TCP 0.215 mm、单关节 0.020°。右臂 10 ms 让提交间隔 p5–p95 宽度缩小 5.80–8.86 ms，关节跃度 p95 两对均下降，线跃度一升一降。tick 到 SDK 返回的中位时间增加 3.47–4.92 ms。左臂 6 ms 让同一提交间隔宽度缩小 1.42–5.37 ms，关节跃度 p95 两对分别升高 13.6%、9.6%。两臂维持现有默认节拍。该批前向无超过 40 ms 的停顿，单帧 SocketCAN 发送调用 p95 为 0.223–0.383 ms。短程单臂测试尚未复现历史的双臂长停顿。 [右臂实测](../reports/teleop_long_diagnosis_20261207_211846/R2_fixed_live/metrics.json) · [左臂实测](../reports/teleop_long_diagnosis_20261207_211846/L2_fixed_live/metrics.json) · [发点速度核对](../reports/teleop_long_diagnosis_20261207_211846/pilot_actual_speed_verification.json)

从两个工作进程中核对相同的 4,131 个解码事件，按保留的主机到达时刻重新封装，供原速双臂零运动读入。此封装保留位姿、按键、Quest 时钟和房间标识，浏览器帧计数、ACK 和原始传输代次缺失。两个同时持键窗分别长 11.62 和 28.46 秒，覆盖八组所在的长段。共完成八轮。左臂三轮因实测固定姿态下的反馈前导和路径条件提前退出跟随，四对中一对完整覆盖。该对右臂 10 ms 的建议间隔宽度缩小 2.84 ms，收帧到候选的 p95 增加 1.08 ms。 [封装数据来源](../reports/teleop_long_diagnosis_20261207_211846/reader_event_replay_source/smoothness_capture.json) · [双臂原速对照](../reports/teleop_long_diagnosis_20261207_211846/long_bimanual_phase_zero_motion/comparison.json)

```bash
python scripts/quest_raw_preview.py reports/teleop_long_diagnosis_20261207_211846/reader_event_replay_source \
  --bimanual-window 1091030:1092073 --bimanual-window 1092194:1094749 \
  --pre-roll-s 2 --compare submit-phase --repeats 2 --output reports/双臂长程零运动
```

用较早的长段实机上报拟合延迟加一阶响应，在另一长段验证，右、左的关节 RMSE 分别为 0.874°、0.961°。以此模型测试在达到 70% 或 85% 反馈前导窗后渐减向外目标步长。两种候选均未使中位跃度比优于 1.000，留作离线对照。 [响应拟合](../reports/teleop_long_diagnosis_20261207_211846/historical_long_response_fit.json) · [反馈前导渐减结果](../reports/teleop_long_diagnosis_20261207_211846/feedback_lead_ab/ranking.json)

继续使用现有八条。逐组复核原速双臂预演日志时，右臂四组各有两对完整对照，左臂 L1、L2 各有一对完整对照，L3、L4 各有包含整组输入的单轮。后续实机使用各组通过限额的源轨迹子段，工作记录明确标注截取边沿及慢放倍数。 [八组原速预演覆盖](../reports/teleop_long_diagnosis_20261207_211846/eight_original_zero_motion_coverage.json) · [额外六组子段界限](../reports/teleop_long_diagnosis_20261207_211846/existing_eight_additional_pilot_envelopes.json)

在原录制的真实下发时间上对齐反馈，八组有约 25%–69% 的已发目标发生过投影。完整实发覆盖的七组里，实际 TCP 到映射手柄的位置 RMSE 为 56–195 mm，到实际下发目标的 RMSE 为 15–58 mm。L2 只有 16 个已下发且可对齐的点，单列保存。大幅动作既受可达目标裁剪影响，也受执行延迟影响。 [原录制逐组跟踪和投影](../reports/teleop_long_diagnosis_20261207_211846/eight_historical_actual_tracking.json)

八组固定子段各四轮，共 32 轮。每组发点载荷在两种配置间一致，全部通过范围、实际发点速度和回位核对。最长前向提交间隔 36.54 ms，最大回位误差 0.215 mm、0.024°。右臂 10 ms 把四组、八对的提交间隔宽度缩小 5.18–8.86 ms，只有 R2 同时通过该批的跃度选择条件。左臂的 4 ms 或 6 ms 仅在 L3 同时通过节拍和跃度条件。默认节拍留在 0 ms，右臂保留可选 10 ms。 [32 轮逐组指标](../reports/teleop_long_diagnosis_20261207_211846/eight_fixed_pilots_summary.json) · [逐组提交节拍和跃度图](../reports/teleop_long_diagnosis_20261207_211846/eight_fixed_pilots_comparison.png)

左臂单独以原速重放包含 L3、L4 的完整 29.5 秒持键段，0 ms 与 4 ms 各两轮。两对均未完整覆盖，结果用于定位候选中断，无法据此采用 4 ms。离线另比较 8°、16°软关节余量加权，以及在平移需求接近步长上限时将旋转雅可比权重柔性降到 80% 或 60%。软关节余量触发筛选回退，混合动作权重的中位跃度比仍约 1.00000。 [左臂单独原速预演](../reports/teleop_long_diagnosis_20261207_211846/left_long_phase4_zero_motion/comparison.json) · [关节软余量对照](../reports/teleop_long_diagnosis_20261207_211846/joint_margin_ab/ranking.json) · [混合动作权重对照](../reports/teleop_long_diagnosis_20261207_211846/mixed_rotation_ab/ranking.json)

按原始 1:1 手柄平移样本计算，R1、R3、R4 的最大点间距离分别为 398.8、295.6、406.9 mm。右侧许可半径为 100 mm。仅考虑这个球形上界，任意单一中心下的末端位置峰值误差分别至少为 99.4、47.8、103.4 mm。 [逐条空间误差下界](../reports/teleop_long_diagnosis_20261207_211846/eight_1to1_workspace_lower_bounds.json)

### 编码器前导边界修复

回查六次早先的左臂前导中断，两次的末条已记录目标在规划使用的加法边界上，而回退路径的减法比较把它判为超出约 2.8×10⁻¹⁷ rad。已统一规划、目标回退和提交复核的边界表达式，并沿用提交检查原有的 1×10⁻¹⁰ rad 数值容差。修复后的四轮左臂单独原速复测，完整覆盖从 1/4 增至 3/4；双臂完整对照从 1/4 对增至 2/4 对。新增的中断日志记录实际失败 tick 的关节值。左臂剩余一次中断记录到编码器偏移 0.003°，双臂剩余的两次分别超出硬前导 0.004° 和 0.001°。 [旧日志边界核查](../reports/teleop_long_diagnosis_20261207_211846/lead_boundary_previous_interruptions.json) · [左臂复测](../reports/teleop_long_diagnosis_20261207_211846/left_long_lead_boundary_zero_motion/comparison.json) · [双臂复测](../reports/teleop_long_diagnosis_20261207_211846/bimanual_lead_boundary_zero_motion/comparison.json)

零运动候选在前导窗内给新发目标预留 0.01°，覆盖左臂固定姿态的相邻样本最大变化 0.008°。余量随反馈消耗时，允许保留在硬边界以内的已接纳目标和向内续行。提交复核使用原硬前导窗；越过该窗仍走原保护路径。

```bash
source ./activate_quest.sh
python scripts/quest_raw_preview.py reports/teleop_long_diagnosis_20261207_211846/reader_event_replay_source \
  --bimanual-window 1091030:1092073 --bimanual-window 1092194:1094749 \
  --pre-roll-s 2 --compare feedback-lead-reserve --repeats 3 --output reports/双臂前导余量对照
```

在两臂同时预演的交替顺序对照中，基线完整覆盖 5/6 个双臂窗口，余量候选完整覆盖 6/6 个。逐条看，余量候选覆盖原录制的八条各三轮，基线的 L1、L2 各覆盖两轮。五组有效配对中，Quest 接收到候选的 p95 配对差中位数为左臂 −0.299 ms、右臂 +0.236 ms。候选仍用于零运动预演。暂停统计按目标窗口本身计算，窗口内重锚前后的提出间隔也计入。 [交替次序逐条复核](../reports/teleop_long_diagnosis_20261207_211846/feedback_lead_reserve_review.json)

在原速和此前获准的短段范围下，八条整段控制目标均在速度检查被拒。把现有目标间隔放宽到原间隔的 20 倍并用配置上界离线诊断时，R1 和 R4 首先越过 TCP 范围，其余六条首先越过单关节偏移范围。这次诊断保留既有目标几何和完整样本索引，记录每条最先被拒的点。 [整段发点范围核对](../reports/teleop_long_diagnosis_20261207_211846/eight_full_control_target_admission_review.json)

### 原始动作的速度下界与离线逆解

在各条完整验收遍的 Quest 原始时间轴上，取任意两个样本。原始映射的 1:1 TCP 距离减去两帧之间机械臂的最大可行路程，正差值的一半就是这两个时刻中至少一个时刻的位置误差下界。遍历所有样本对并记录产生最大下界的序号。即使允许给整条轨迹一个恒定延迟，两帧之间的时长仍相同，这个下界仍成立。已知接手原点时，还可用该原点、速度和 TCP 半径得到更紧的固定时钟下界。样本时间来自头显，计算不对位移做滤波。 [逐条原始样本及 50 Hz 结果](../reports/teleop_long_diagnosis_20261207_211846/eight_geometry_speed_screen.json)

在同一 50 Hz 理想目标序列和 HOLD 起点上，另从上一接受姿态逐点做非线性 IK。两种逆解都检查模型关节余量、配置的自碰撞对、关节路径与左 300 mm／右 100 mm 的 TCP 半径，单关节偏移上限为 30°。再把原录制控制间隔、100 mm/s 和 30°/s 的研究上限以及设备速度限额加回去，检查原速结果。现版列保留原来跟随控制器的限额，作为同一目标的参考。此筛选无 CAN 输出。 [八组时间轴误差图](../reports/teleop_long_diagnosis_20261207_211846/eight_geometry_screen_plots/geometry_screen.png)

| 轨迹 | 现版位置 RMSE (mm) | 自由定时逆解 RMSE (mm) | 原速限速逆解 RMSE (mm) | 原始 Quest 样本峰值误差下界，50 / 100 mm/s (mm) |
| --- | ---: | ---: | ---: | ---: |
| L1 | 67.5 | 24.5 | 170.5 | 189.3 / 177.3 |
| L2 | 37.8 | 76.0 | 62.7 | 35.1 / 27.4 |
| L3 | 23.5 | 10.1 | 81.0 | 107.1 / 87.4 |
| L4 | 35.8 | 6.1 | 79.9 | 94.1 / 77.6 |
| R1 | 83.0 | 139.5 | 164.8 | 183.9 / 169.0 |
| R2 | 49.4 | 77.0 | 70.3 | 37.2 / 30.5 |
| R3 | 36.7 | 30.8 | 91.5 | 124.5 / 102.6 |
| R4 | 71.3 | 64.5 | 139.2 | 179.3 / 162.2 |

L3 和 L4 的自由定时逆解降低了位置误差，但这两条返回的关节路径按最急一步计算，均匀回放至少需要放慢约 7.4 倍和 19.1 倍，其中 L3 姿态 RMSE 从 7.0° 增到 7.7°。三条右臂大幅动作继续受前述空间下界约束。原速限速逆解在八条上均增加了位置 RMSE，继续保留现版在线控制。逆解使用有限初值，速度筛选未模拟加速度、真实跟踪、尾移或回位。实际表现仍以通过范围和联锁的往返实测为准。

```bash
source ./activate_quest.sh
python scripts/quest_geometry_screen.py reports/teleop_long_diagnosis_20261207_211846/hold_rebased_full \
  --output reports/八轨迹速度和几何诊断.json
conda deactivate
env -u PYTHONPATH -u PYTHONHOME -u PYTHONNOUSERSITE -u LD_LIBRARY_PATH MPLBACKEND=Agg \
  /home/generic/miniconda3/bin/python scripts/quest_timing_report.py reports/八轨迹速度和几何诊断.json \
  --geometry-screen --output reports/八轨迹速度和几何图
```

### MOVE_J 首帧截期

从原会话的 12,117 次提交逐次配对 `arm_command` 与四条 CAN 帧日志。两次双臂同步长间隔分别为 102.91–103.90 ms 和 111.70–111.77 ms，其中从提交入口到首帧审计占 64.38–82.36 ms。平时这段的 p95 为 1.19–1.22 ms。旧会话的首帧时间戳在 sender 返回、取得审计锁后才记下，覆盖了调用准备、发送等待和调度时间。开启 `--timing-audit` 时，逐帧的 `send_start_ns`、`send_return_ns` 与提交阶段的 `sdk_start_ns`、`sdk_end_ns` 可进一步拆分。 [历史逐帧时间轴](../reports/teleop_long_diagnosis_20261207_211846/move_j_first_frame_breakdown.json)

在线设备跟随和有限往返回放现在在首条 CAN 帧进入 sender 前再次核对原有的 40 ms 截期。超期且尚未发送时，在线跟随记录 `arm_first_frame_cancelled`，用当前反馈和按键状态走原有的暂停、保持或重锚逻辑。有限往返在此情形停批。已经开始的一组四帧继续按原顺序提交。此检查覆盖进入 sender 前的延误，sender 内阻塞仍需靠逐帧实测定位。

在虚拟 CAN 上用真实 SDK 编码重放八条全部 1,117 个目标。正常时两版的 CAN 载荷逐点一致。每条各注入一次 sender 前 64 ms 延时，八次均从完整超期发送变为零帧提交。另向首帧 sender 内各注入一次 82 ms 延时，两版四帧均完整提交。这组注入验证截期分支和编码完整性。 [虚拟重放记录](../reports/teleop_long_diagnosis_20261207_211846/move_j_cutoff_virtual_verified.json)

```bash
source ./activate_quest.sh
python scripts/quest_move_j_timing.py breakdown data/quest_20261207_211846_5phza_7_ \
  --output reports/双臂逐帧提交时间.json
python scripts/quest_move_j_timing.py replay reports/teleop_long_diagnosis_20261207_211846/hold_rebased_full \
  --output reports/八轨迹虚拟截期对照.json
```

新版双臂原速零运动复测中，两组双臂窗口在基线和 0.01° 预留候选下均完整覆盖，四次预演的运动输出均为零。右臂 R2 原比例定长子段另通过两轮匹配的零运动预演，再按 0 ms 和 10 ms 相位各做一次实机往返。每轮 101 个前向点、101 个回程点，808 条目标帧的 ID 和载荷两轮一致。总计 404 个往返点均按各自截期完整提交，首帧距截期的最小余量为 23.10 ms，回位误差最大约 0.113 mm、0.019°。 [双臂预演](../reports/teleop_long_diagnosis_20261207_211846/first_frame_deadline_zero_motion/comparison.json) · [右臂匹配预演](../reports/teleop_long_diagnosis_20261207_211846/first_frame_deadline_R2_preview/result.json) · [逐帧和回位核对](../reports/teleop_long_diagnosis_20261207_211846/first_frame_deadline_R2_live/deadline_and_return_verification.json)

这对实机中，10 ms 相位的最长前向提交间隔由 30.40 ms 缩短到 25.18 ms，tick 到提交的中位数增加 5.74 ms，TCP 跟踪 RMSE 从 0.528 mm 增至 0.585 mm，TCP 角跃度 p95 增加 28.9%。保留 0 ms 默认节拍。本次短段实机未复现百毫秒停顿，也未触发首帧取消，超期分支的证据来自虚拟注入。 [实机指标](../reports/teleop_long_diagnosis_20261207_211846/first_frame_deadline_R2_live/metrics.json) · [实机同轴图](../reports/teleop_long_diagnosis_20261207_211846/first_frame_deadline_R2_plots/can0.png)

### 50 Hz 控制时钟对照

相对等待从每次实际唤醒重新计时，正常唤醒误差会逐周期累积。绝对时钟候选以计划的单调时刻递推 20 ms。若补相位会把相邻计划 tick 压到 18 ms 以下，或本轮结束时只剩不足 2 ms 等待，则重定相位。规划仍使用实际 tick，并沿用原反馈、按键和截期检查。该入口仅用于零运动预演。

此前的 R4 双臂预演中，右臂出现 95.41 ms 控制间隔。此时右臂首个恢复的收帧审计比重放安排晚 89.18 ms，左臂一次 tick 的审计也晚于采时 86.21 ms。该预演没有下发 CAN 运动帧，现有时间戳仍不足以区分宿主机调度、输入服务、同步日志写入等耗时。

同一条双臂输入分别用相对时钟和绝对时钟重放，交替顺序复测两轮。两版均用同一 0.01° 前导余量，四对双臂长窗口都完整，八组原验收遍各有两对完整对照。按八组的 16 个片段计算，累计漂移中位数从 15.07 ms 降到 0.08 ms，14/16 个对照漂移减少。八组内超过 40 ms 的候选间隔两版各有两次，最坏间隔由 41.34 ms 增至 46.83 ms。放回较长的整段持键窗口，超过 40 ms 的间隔从 7 次降到 3 次，收帧到候选 p95 的配对差中位数为左 −0.43 ms、右 −0.39 ms。 [双臂整窗结果](../reports/teleop_long_diagnosis_20261207_211846/absolute_cadence_zero_motion/comparison.json) · [八条逐段数据](../reports/teleop_long_diagnosis_20261207_211846/eight_absolute_cadence_review.json) · [同轴漂移图](../reports/teleop_long_diagnosis_20261207_211846/eight_absolute_cadence_plots/control_cadence.png)

候选目标的跃度按实际提出时刻在 50 Hz 对齐。平移与关节线性插值，旋转用 SLERP，采用七点三阶 Savitzky–Golay。间隔超过 40 ms 或发生重锚时先分段。绝对时钟下，左臂八个留出对照的目标关节跃度 p95 均增加。右臂 R2 两次目标 TCP 线跃度 p95 下降约 21% 和 27%，在两版共同引用的 Quest 序号上，位置目标 RMSE 分别增加 14.58 和 16.91 mm。这组结果支持减少时钟累计漂移，在线控制继续使用原节拍。实际运动的跟踪和顺滑度仍以实机为准。

```bash
source ./activate_quest.sh
python scripts/quest_raw_preview.py reports/teleop_long_diagnosis_20261207_211846/reader_event_replay_source \
  --bimanual-window 1091030:1092073 --bimanual-window 1092194:1094749 \
  --pre-roll-s 2 --compare control-cadence --repeats 2 --output reports/双臂控制时钟对照
python scripts/quest_cadence_report.py reports/双臂控制时钟对照 \
  reports/teleop_long_diagnosis_20261207_211846/eight_inferred_trajectories.json \
  --output reports/八条控制时钟核对.json
conda deactivate
env -u PYTHONPATH -u PYTHONHOME -u PYTHONNOUSERSITE -u LD_LIBRARY_PATH MPLBACKEND=Agg \
  /home/generic/miniconda3/bin/python scripts/quest_timing_report.py reports/八条控制时钟核对.json \
  --control-cadence --output reports/八条时钟漂移图
```

### 双臂停顿中的回放、规划和审计耗时

零运动回放现在可分别记录重放的计划时刻和实际 socket 发送时刻、工作进程实际收帧、审计锁取得、JSON 序列化和文件写入返回。`plan_completed` 另记录规划调用线程的 CPU 时间。各时间戳共用主机单调时钟。长间隔内的各阶段可互相重叠，文件写入或锁的墙钟时间也可能包含进程被切走的时间。 [阶段报告](../reports/teleop_long_diagnosis_20261207_211846/host_pause_stage_review_verified.json) · [两次最长间隔的同轴图](../reports/teleop_long_diagnosis_20261207_211846/host_pause_stage_plots/host_pause.png)

双臂以同一输入、相对控制时钟和 0.01° 前导余量做两轮交替对照。八条原轨迹各有两对完整覆盖。64 KiB 缓冲把每轮每臂的审计写入 p99 中位数从 2.239 ms 降到 0.090 ms，锁等待 p99 中位数从 0.298 ms 降到 0.011 ms。八条验收遍内超过 40 ms 的候选间隔由 3 次增到 9 次，最长由 42.64 ms 增到 69.12 ms。整段持键窗口内的候选间隔则由 9 次增到 19 次，实际收帧到候选的 p95 中位数由 21.27 ms 增到 21.54 ms。两版日志模式均保留在零运动入口，线上继续逐行写入。 [逐窗对照](../reports/teleop_long_diagnosis_20261207_211846/host_pause_audit_ab/comparison.json) · [八条逐段核对](../reports/teleop_long_diagnosis_20261207_211846/eight_audit_buffering_review.json)

逐行写入对照中，97.87 ms 的候选间隔包含双臂重放服务在实际送帧前同时晚了约 64.5 ms。缓冲对照的 79.46 ms 间隔中，实际送帧到读入最长为左 22.49 ms、右 28.13 ms，两臂最大单次规划墙钟为左 36.94 ms、右 46.05 ms。在带线程 CPU 计时的独立复测中，75.19 ms 的候选间隔与两次规划重叠，左臂墙钟 42.01 ms、线程 CPU 31.07 ms，右臂墙钟 36.11 ms、线程 CPU 29.45 ms。规划计算占了这些周期的大部分，接下来的诊断应在规划内部拆分逆解、步长限制和路径检查耗时。以上重放没有下发运动，历史实机的双臂停顿仍需同样的分段时间戳复验。 [规划 CPU 复测](../reports/teleop_long_diagnosis_20261207_211846/host_pause_planner_cpu_review.json)

```bash
source ./activate_quest.sh
python scripts/quest_raw_preview.py reports/teleop_long_diagnosis_20261207_211846/reader_event_replay_source \
  --bimanual-window 1091030:1092073 --bimanual-window 1092194:1094749 \
  --pre-roll-s 2 --compare audit-buffering --repeats 2 --output reports/双臂主机分段对照
python scripts/quest_host_pause_report.py reports/双臂主机分段对照 --output reports/双臂主机分段核对.json
python scripts/quest_cadence_report.py reports/双臂主机分段对照 \
  reports/teleop_long_diagnosis_20261207_211846/eight_inferred_trajectories.json \
  --variants line-audit buffered-audit --output reports/八条日志缓冲核对.json
conda deactivate
env -u PYTHONPATH -u PYTHONHOME -u PYTHONNOUSERSITE -u LD_LIBRARY_PATH MPLBACKEND=Agg \
  /home/generic/miniconda3/bin/python scripts/quest_timing_report.py reports/双臂主机分段核对.json \
  --host-pause --output reports/双臂主机分段图
```

### 放大幅度和提速的实机复测

从八条原始输入按段重新接手，以最新已复核的两臂 HOLD 为起点。筛选保留 1:1 位移映射，以每段可接受的关节序列做 50 Hz 时间插值和检查。此次逐臂试验的范围为 TCP 距起点 45 mm、转角 12°、单关节偏移 10°，下发速度上限为 TCP 70 mm/s 和单关节 20°/s。L2 选取 Quest 序号 1091742–1091785，时间放慢五倍。R2 选取 1091796–1091841，时间放慢四倍。两段可核对的规划最大 TCP 位移为 40.42 mm 和 30.35 mm。路径受实时安全规划约束，映射手柄到所选规划路径的平移 RMSE 为 20.41 mm 和 10.73 mm。 [八条筛选结果](../reports/teleop_long_diagnosis_20261207_211846/expanded_45mm_70mms_verified_plans/expanded_selection.json)

两轮实机均通过往返和回位核对。左、右实测 TCP 最大偏移分别为 37.62 mm 和 28.67 mm，峰值速度为 63.63 mm/s 和 44.33 mm/s，单关节峰值速度为 13.96°/s 和 18.46°/s。速度按 50 Hz 对齐的编码器数据，使用七点三阶 Savitzky–Golay 估算。实测到下发 TCP 的平移 RMSE 为 1.16 mm、0.92 mm，最大回位误差为 0.062 mm、0.014°，最长前向提交间隔 28.90 ms。两轮覆盖的是原轨迹子段。 [实测速度复核](../reports/teleop_long_diagnosis_20261207_211846/expanded_45mm_70mms_live/expanded_speed_verification.json) · [左臂同轴图](../reports/teleop_long_diagnosis_20261207_211846/expanded_45mm_70mms_plots/can1.png) · [右臂同轴图](../reports/teleop_long_diagnosis_20261207_211846/expanded_45mm_70mms_plots/can0.png)

### 相邻连杆全范围自碰撞证明

带线程 CPU 计时的零运动预演中，最慢的若干周期有 12–20 ms 用于候选点验证，逆解与步长限制的耗时较短。对离线目标的逐对计时中，成本主要来自 `link2_0` 和 `link3_0`。模型拓扑表明，这对几何的相对位姿只由 `joint3` 决定。在 URDF 硬限位 −2.75 至 +2.75 rad 内用 276 个样本测最小距离。相邻样本间网格点移动上界为垂直轴半径乘最大半步角度。最小测得间隙为 0.807 mm，扣除该移动量和 0.25 mm 数值余量后得到 0.066 mm 的模型间隙下界。只有检查通过的对可以复用该结论，其他自碰撞对仍逐点验证。 [逐段规划 CPU](../reports/teleop_long_diagnosis_20261207_211846/planner_phase_cache_review.json)

1,117 个离线控制点的 Quest 序号、时刻、七轴目标和投影状态逐点一致，各条规划耗时 p95 从 1.70–2.56 ms 降到 0.37–0.82 ms。原速双臂零运动预演覆盖八条，四个逐臂窗口的候选验证线程 CPU p95 从 6.80–7.94 ms 降到 0.59–0.63 ms。收帧到候选 p95 的配对变化中位数为左 +0.35 ms、右 +0.12 ms。常规 `device` 遥操和录制默认使用完整网格检查，可显式启用 `--certified-adjacent-clearance`。启动时用本机模型重新计算证明，记录证书和耗时。如果没有网格对通过证明，继续使用完整网格。 [离线逐点核对](../reports/teleop_long_diagnosis_20261207_211846/adjacent_clearance_eight_offline/identical_targets.json) · [零运动分段 CPU](../reports/teleop_long_diagnosis_20261207_211846/adjacent_clearance_planner_review.json)

```bash
source ./activate_quest.sh
python scripts/quest_expanded_windows.py data/quest_20261207_211846_5phza_7_ \
  reports/teleop_long_diagnosis_20261207_211846/eight_inferred_trajectories.json \
  --tcp-mm 45 --rotation-deg 12 --joint-deg 10 --tcp-speed-mm-s 70 --joint-speed-deg-s 20 \
  --maximum-retime 5 --output reports/放大原录制子段
python scripts/quest_research_batch.py pair-adjacent-clearance reports/放大原录制子段 \
  --output reports/相邻连杆间隙对照
python scripts/quest_research_batch.py simulate reports/相邻连杆间隙对照 --output reports/相邻连杆间隙仿真
python scripts/quest_research_batch.py run reports/相邻连杆间隙对照 --output reports/相邻连杆间隙零运动预演
```

在上述放大路径上，左右各完成一次完整几何、一次间隙证明的实机往返。每臂两轮的目标序号、七轴目标和全部 CAN 目标帧载荷完全一致。左臂控制 tick 到几何就绪的 p95 从 7.95 ms 降至 1.71 ms，右臂从 8.35 ms 降至 1.29 ms。控制 tick 到提交的 p95 分别从 12.80 降至 4.51 ms、从 18.13 降至 3.87 ms。最长前向提交间隔分别从 27.36 降到 22.99 ms、从 27.98 降到 21.96 ms。左臂 TCP 跟踪 RMSE 为 1.210、1.204 mm，右臂为 0.887、0.897 mm。四轮全部验证回位，最大回位误差为 0.066 mm、0.015°。TCP 线跃度 p95 在两对中分别降低约 5.4% 和 6.0%，每臂只有一对，较长动作仍需复测。 [实机同载荷与时序核对](../reports/teleop_long_diagnosis_20261207_211846/expanded_clearance_live/metrics.json) · [左臂往返同轴图](../reports/teleop_long_diagnosis_20261207_211846/expanded_clearance_plots/can1.png) · [右臂往返同轴图](../reports/teleop_long_diagnosis_20261207_211846/expanded_clearance_plots/can0.png)

与常规跟随对应的零运动对照使用 `--compare device-clearance`。沿用常规三次 IK、夹爪反馈配置和默认编码器前导窗。两组按原始主机到达时间间隔从相同输入开始，分别使用完整网格和启动证明。候选轨迹按原始动作时间对齐。启动时先检查驱动和反馈，完成证明后重新等待新鲜反馈，再读取用来核对 HOLD 和接手的姿态。

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_raw_preview.py "$work/reader_event_replay_source" \
  --bimanual-window 1091030:1092073 --bimanual-window 1092194:1094749 \
  --pre-roll-s 2 --compare device-clearance --repeats 3 --output reports/常规双臂几何对照
python scripts/quest_raw_preview.py data/quest_20261207_072533_3vie1wad \
  --bimanual-window 446661:446953 --bimanual-window 459909:460197 \
  --pre-roll-s 2 --compare device-clearance --repeats 2 --output reports/常规双臂独立录制对照
```

| 常规双臂零运动对照 | 完整配对 | 左／右规划线程 CPU p95 | 左／右收帧到候选 p95 配对差 | 最长候选间隔 |
| --- | ---: | --- | --- | --- |
| 原速 11.62／28.46 s 长窗 | 1 | 9.00／8.26 → 5.42／5.20 ms | −0.69／+0.04 ms | 39.15 → 51.65 ms |
| 独立 USB 双臂持键窗 | 4 | 8.67／8.93 → 4.16／4.13 ms | −3.03／−2.03 ms | 39.96 → 34.71 ms |
| 1:1 双臂短程派生输入 | 2 | 4.84／5.16 → 1.98／1.88 ms | −3.53／−2.80 ms | 28.53 → 24.71 ms |

表中只用双臂均完整覆盖的配对。原速长窗首轮保留在原始对照，因启动证明的位置在该轮之后调整，表中只统计其后两轮。51.65 ms 间隔附近的左臂候选在末次反馈复核时因前导越界被丢弃，控制 tick 到该次复核耗时 7.80 ms。原速长窗各组因固定编码器前导触边中断的超出量为 0.001–0.006°。在八条录制当天的实动日志中，8 次丢弃事件均超过 40 ms 且未记录前导越界，其中两次落在标记的验收动作内，L3 为 51.27 ms，R2 为 46.44 ms。两类日志分别说明固定姿态预演和实动时的瓶颈。启动证明降了规划成本，长窗停顿仍须按实动提交节拍核验。 [零运动复核总表](../reports/teleop_long_diagnosis_20261207_211846/device_clearance_native_summary.json) · [八条原速分段数据](../reports/teleop_long_diagnosis_20261207_211846/device_clearance_native_eight.json) · [同轴对照图](../reports/teleop_long_diagnosis_20261207_211846/device_clearance_native_timeline.png) · [原实动左臂](../data/quest_20261207_211846_5phza_7_/can1/events.jsonl) · [原实动右臂](../data/quest_20261207_211846_5phza_7_/can0/events.jsonl)

在驱动预检和反馈重读顺序定稿后，独立 USB 窗口 `446661–446953` 完成两组完整的交替零运动对照。证明每臂启动增加约 1.63 s。左／右收帧到候选 p95 的配对差中位数为 −5.77／−4.18 ms，最长候选间隔从 27.73 到 28.97 ms。对于两臂实际采用同一 Quest 序号的帧，两组绝对候选时间差 p95 分别由 3.07 到 7.99 ms、由 2.94 到 10.68 ms。两臂采用相同序号的样本数分别由 138 到 89、由 160 到 47。两版均无候选丢弃或超过 40 ms 的间隔。保留可选配置，双臂实动同步性仍待验证。 [定稿后对照](../reports/teleop_long_diagnosis_20261207_211846/device_clearance_reacquire_feedback/comparison.json)

### 先调整 Quest 时间轴，再做逆解

从原始连续持键记录取相对头显的手柄位姿。按 Quest 采样时刻对平移做线性插值，对旋转做最短弧 SLERP。把同一段输入按原始动作进度对齐后，比较先规划再插值关节轨迹、先放慢输入再规划，以及先放慢输入并按研究下发速度规划。位移增益均为 1。离线反馈使用前一候选关节位置。八条均按完整输入分析。L3/L4 先放慢约六倍、再限速规划时，整段模拟 TCP RMSE 各约 2 mm，但都超出诊断用的 30° 单关节偏移限额。其余轨迹分别保留空间、速度或关节越界记录，以及虽覆盖输入但跟踪误差较大的候选。 [完整输入对照](../reports/teleop_long_diagnosis_20261207_211846/input_retime_full_and_expanded/comparison.json) · [八条重定时对照图](../reports/teleop_long_diagnosis_20261207_211846/input_retime_plots/input_retime.png)

在已验证的 45 mm、12°、10°、70 mm/s 和 20°/s 试验范围内重新筛选，从 L3 的 Quest 序号 1093314–1093327、R3 的 1093317–1093332 各取一段。原始时长分别为 0.145 s、0.167 s。输入时间伸长五倍并对齐 20 ms 控制栅格后，实际计划时长分别为 0.80 s、0.90 s。L3 先规划再放慢的离线平移 RMSE 为 12.79 mm，先放慢有速度限额的输入后降至 0.98 mm。R3 在同一时钟下先规划再放慢的候选峰值为 75.54 mm/s，未通过试验限额，先放慢并限速规划的候选通过，RMSE 为 0.92 mm。 [逐段筛选与配对指标](../reports/teleop_long_diagnosis_20261207_211846/input_retime_locally_feasible/comparison.json)

两段使用最新编码器闭环重算，先过仿真和零运动预演，再逐臂闭环实跑并回位。左、右编码器对同一时间轴 1:1 手势目标的 TCP 平移 RMSE 分别为 3.06 mm 和 2.81 mm，转角 RMSE 为 0.58° 和 0.50°。实测最大幅度为 38.40 mm、40.79 mm，TCP 峰值速度为 68.75 mm/s、63.61 mm/s。前向最长提交间隔为 25.18 ms，全部点在截期内提交，最大回位误差为 0.100 mm、0.009°。这些结果覆盖两条原轨迹的原幅子段，完整原速长轨迹仍需验收。 [实测指标](../reports/teleop_long_diagnosis_20261207_211846/input_retime_local_live/metrics.json) · [实测速度核对](../reports/teleop_long_diagnosis_20261207_211846/input_retime_local_live/live_geometry_and_speed_verification.json) · [左臂手势与反馈同轴图](../reports/teleop_long_diagnosis_20261207_211846/input_retime_local_plots/can1.png) · [右臂手势与反馈同轴图](../reports/teleop_long_diagnosis_20261207_211846/input_retime_local_plots/can0.png)

```bash
source ./activate_quest.sh
python scripts/quest_input_retime.py data/quest_20261207_211846_5phza_7_ \
  reports/teleop_long_diagnosis_20261207_211846/eight_inferred_trajectories.json \
  --expanded reports/teleop_long_diagnosis_20261207_211846/expanded_45mm_70mms_verified_plans/expanded_selection.json \
  --scales 2 3 4 5 6 --scan-expanded --output reports/输入重定时筛选
python scripts/quest_research_batch.py simulate reports/输入重定时筛选/matched_expanded_candidate \
  --output reports/输入重定时仿真
python scripts/quest_research_batch.py run reports/输入重定时筛选/matched_expanded_candidate \
  --output reports/输入重定时零运动
```

### 长程关节路径和回放时钟

以同一个左臂 HOLD 为起点，固定第一帧，在 30° 单关节偏移内拟合 L3、L4 的整个关节路径。目标仍为原始 Quest 1:1 位姿。逆解按 50 Hz 优化位置、旋转和相邻关节变化，再按每个原始 Quest 采样时刻评价拟合，L3 和 L4 分别有 323 和 245 个样本。L3 平移／转角 RMSE 为 6.69 mm／8.16°，峰值为 18.23 mm／21.75°。L4 为 5.15 mm／4.58°，峰值为 15.43 mm／11.42°。换离线起始肘姿后，最佳 L4 为 4.72 mm／3.74°，L3 变化小于 0.10 mm／0.01°。同一方法在 L2 和 R2 的长程转腕中仍有 49.42 mm／62.03°和 55.34 mm／59.44° 的 RMSE。 [整段拟合](../reports/teleop_long_diagnosis_20261207_211846/whole_l3_l4_ik_checked/results.json) · [起始肘姿对照](../reports/teleop_long_diagnosis_20261207_211846/whole_l3_l4_alternate_elbow/results.json) · [转腕对照](../reports/teleop_long_diagnosis_20261207_211846/whole_wrist_dominant_ik_checked/results.json)

用同一条关节曲线比较匀速伸时、按速度逐段伸时，以及用平方相位速度处理关节加速度与 TCP 速度约束。平方相位速度与分段常加速度做法参考 TOPPRA，整段输入已知才能提前求解。按速度独立伸时会使相位加速度上升，两条都比匀速伸时更慢。加入关节加速度约束后可以更快，但 TCP 跃度 p95 分别升到 9,547、10,294 mm/s³。再次伸时并复验，使 TCP 与单关节最大绝对跃度各自的 p95 低于匀速基线。跃度使用 50 Hz 的七点三阶 Savitzky–Golay 估算。每条曲线的起止相位速度为零。 [算法论文](https://arxiv.org/abs/1707.07239) · [约束源码](https://hungpham2511.github.io/toppra/_modules/toppra/constraint/linear_joint_acceleration.html) · [同轴对照图](../reports/teleop_long_diagnosis_20261207_211846/whole_l3_l4_jerk_plots/joint_retime.png)

| 轨迹 | 原始持键时长 | 匀速回放 | 速度与加速度约束 | 匹配基线跃度 | TCP 跃度 p95 匀速 → 匹配 | 关节跃度 p95 匀速 → 匹配 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| L3 | 3.587 s | 31.62 s | 14.60 s | 31.28 s | 2,042 → 1,934 mm/s³ | 715 → 698 °/s³ |
| L4 | 2.717 s | 26.26 s | 12.98 s | 24.76 s | 2,798 → 2,754 mm/s³ | 945 → 881 °/s³ |

完整规划路径的 TCP 偏移分别达 167 mm 和 203 mm，超出原幅子段的实机验证范围。回放计划标记为只读，运行入口和独立设备入口都禁止对该计划执行实机动作。观察数据用于复核起点、控制循环和双向候选验证。完整路径的实机跟踪误差、提交间隔和回位留待路径净空核验后实测。录制原时长与回放时长的差值属于离线时间伸缩，实时端到端延迟沿用实机时间轴指标。 [计划数据](../reports/teleop_long_diagnosis_20261207_211846/whole_l3_l4_jerk_timing/results.json)

匹配跃度计划的仿真和零运动预演均完成，L3 前向及反向各检查 1,565 个目标，L4 各检查 1,239 个。两条从 50 Hz 控制 tick 到几何就绪的 p95 分别为 1.38 ms、1.17 ms，没有提交目标帧。 [零运动结果](../reports/teleop_long_diagnosis_20261207_211846/whole_l3_l4_jerk_zero_motion/result.json) · [预演时序](../reports/teleop_long_diagnosis_20261207_211846/whole_l3_l4_jerk_zero_motion/preview_timing.json)

对同样位姿用 `--third-difference-weight .18` 增加关节三阶差分惩罚。与各自原匀速方案相比，重新拟合后 L3 的匀速回放为 30.84 s，TCP 和关节跃度 p95 分别降至 1,301 mm/s³ 和 304°/s³。L4 为 21.94 s、2,109 mm/s³ 和 419°/s³。两条平移 RMSE 各增加不到 0.02 mm，转角 RMSE 各增加不到 0.02°。这是现有候选里兼顾速度和顺滑度的离线改进，仍需在实机验证。 [关节拟合对照](../reports/teleop_long_diagnosis_20261207_211846/whole_l3_l4_third_difference/results.json) · [时序和跃度对照](../reports/teleop_long_diagnosis_20261207_211846/whole_l3_l4_third_difference_timing/results.json)

```bash
source ./activate_quest.sh
python scripts/quest_trajectory_ik.py reports/teleop_long_diagnosis_20261207_211846/hold_rebased_full \
  --clip L3 --clip L4 --output reports/整段关节逆解
python scripts/quest_joint_retime.py reports/整段关节逆解 \
  --preview-variant matched-jerk --output reports/整段回放时钟
python scripts/quest_research_batch.py simulate reports/整段回放时钟/preview_batch \
  --output reports/整段回放仿真
python scripts/quest_research_batch.py run reports/整段回放时钟/preview_batch \
  --output reports/整段回放零运动
```

### 60 mm 范围的原幅实机子段

逐臂从同一八条录制筛选更大的 1:1 动作，计划限制为 TCP 偏移 60 mm、转角 15°、单关节偏移 12°、TCP 80 mm/s、单关节 22°/s。L3 取 Quest 序号 1093524–1093539，R3 取 1093312–1093330，原始时长 0.167 s 和 0.201 s。先调整输入时间，再以 50 Hz 闭环求解。计划前向时长为 0.90 s 和 1.10 s。依据 URDF 碰撞及可视网格包围盒和关节弧长，仿真及零运动候选的总偏移上界小于 67 mm，实机编码器重建的上界为 63.80 mm 和 67.10 mm。历史日志的 −Z 是模型基坐标方向。重力方向的净空核对使用安装校准。现场看护和净空核对覆盖外物和线缆。 [筛选结果](../reports/teleop_long_diagnosis_20261207_211846/expanded_60mm_80mms_retimed/comparison.json) · [零运动连杆范围](../reports/teleop_long_diagnosis_20261207_211846/expanded_60mm_80mms_zero_motion/preview_mesh_sweep.json) · [实机编码器连杆范围](../reports/teleop_long_diagnosis_20261207_211846/expanded_60mm_80mms_live/encoder_mesh_sweep.json)

| 实机测量 | 左 L3 | 右 R3 |
| --- | ---: | ---: |
| TCP 最大幅度 | 52.45 mm | 56.07 mm |
| TCP 峰值速度 | 71.13 mm/s | 70.88 mm/s |
| 反馈到排定 Quest 位姿的平移 RMSE | 3.71 mm | 3.03 mm |
| 反馈到排定 Quest 位姿的转角 RMSE | 1.01° | 0.48° |
| 前向最长提交间隔 | 23.22 ms | 23.16 ms |
| 回位 TCP 误差 | 0.097 mm | 0.174 mm |

两轮逐臂往返共 204 个目标全部在截期内，未出现超过 40 ms 的提交暂停。最后一次测试提交后的最大额外位移分别是 2.90 mm、1.62 mm，约 359 ms、318 ms 后完成含 300 ms 驻留确认的收敛检查。编码器速度按 50 Hz 等间隔对齐后，用七点三阶 Savitzky–Golay 估算。录制子段和上一轮不同，顺滑度的因果对照需要重放同一段。 [实测指标](../reports/teleop_long_diagnosis_20261207_211846/expanded_60mm_80mms_live/metrics.json) · [左臂同轴图](../reports/teleop_long_diagnosis_20261207_211846/expanded_60mm_80mms_plots/can1.png) · [右臂同轴图](../reports/teleop_long_diagnosis_20261207_211846/expanded_60mm_80mms_plots/can0.png)

```bash
source ./activate_quest.sh
record=data/quest_20261207_211846_5phza_7_
labels=reports/teleop_long_diagnosis_20261207_211846/eight_inferred_trajectories.json
python scripts/quest_expanded_windows.py "$record" "$labels" --tcp-mm 60 --rotation-deg 15 \
  --joint-deg 12 --tcp-speed-mm-s 80 --joint-speed-deg-s 22 --certified-adjacent-clearance \
  --output reports/60mm子段
python scripts/quest_input_retime.py "$record" "$labels" --expanded reports/60mm子段/expanded_selection.json \
  --scales 3 4 5 --scan-expanded --output reports/60mm子段输入重定时
python scripts/quest_swept_motion.py reports/60mm子段输入重定时/matched_expanded_candidate \
  --output reports/60mm子段输入重定时/nominal_mesh_sweep.json
```

### 同一实机子段上的关节平滑对照

先在八条完整原时输入检查平移限速时按同一比例截短转角。R3 的混合动作区间里，TCP 跃度 p95 由 144,746 降到 127,164 mm/s³，平移 RMSE 由 47.25 降到 45.86 mm，转角 RMSE 由 19.66° 降到 17.13°。同段关节跃度上升，L1、R1 和 R4 的部分误差增加。该变体保留为离线对照。 [八条同输入分析](../reports/teleop_long_diagnosis_20261207_211846/mixed_synchronized_step_full/mixed_summary.json)

随后固定 60 mm 实机子段的 Quest 位姿、50 Hz 回放时钟、起点及末点，用相邻关节目标的三阶差分惩罚比较整段平滑。两臂均从最近实测回位的 HOLD 做新一轮共同起点。L3 选内部权重 8，离线 TCP 与单关节跃度 p95 分别降低约 15% 和 16%，末点前速度基本持平。R3 选带起止驻留的权重 512，两类跃度分别降低约 42% 和 45%，离线最后一个 TCP 步长折算速度由 38.43 降到 6.42 mm/s。其离线位置 RMSE 增加 0.26 mm，转角 RMSE 增加 0.01°。位置误差对照始终用同一份 1:1 Quest 参考。驻留惩罚需要完整路径，应用在有限回放。 [离线参数与结果](../reports/teleop_long_diagnosis_20261207_211846/expanded_fixed_joint_smoothing_boundaries/comparison.json)

首批两臂各两组交替 A/B，随后右臂重复两组并同时采四路原始关节 CAN 帧。十二轮均复核回位，最大回位误差 0.172 mm、0.020°，最长前向提交间隔 25.35 ms。R3 四对的停手尾移由 1.47–1.84 mm 降至 0.24–0.44 mm，实机对排定 Quest 位姿的平移 RMSE 中位数由 3.00 mm 升到 3.24 mm。左臂两组的编码器 TCP 跃度 p95 上升约 18% 和 19%。 [首批实测](../reports/teleop_long_diagnosis_20261207_211846/expanded_fixed_joint_smoothing_live/metrics.json) · [右臂复测](../reports/teleop_long_diagnosis_20261207_211846/fixed_joint_can0_capture_live/metrics.json)

右臂原始采集每组约 200 Hz，逐组按各自的 SocketCAN 内核收帧时间对齐到同一 50 Hz 网格。SDK 快照和逐组重建的 TCP 差值 p95 为 0.20–0.32 mm。用相同的中段样本和七点三阶 Savitzky–Golay，驻留候选两次的原始编码器 TCP 跃度分别比同组基线上升约 18% 和 92%。十一点和十五点窗口中也有上升，SDK 合成快照误差不足以解释这组变化。候选筛选现同时检查全段以及中间样本的 TCP、关节跃度 p95。 [逐组对齐结果](../reports/teleop_long_diagnosis_20261207_211846/fixed_joint_can0_capture_live/native_encoder_comparison.json) · [原始帧](../reports/teleop_long_diagnosis_20261207_211846/fixed_joint_can0_native_capture_verified.jsonl)

右臂加入中段门槛后选出内部权重 2，另做两组交替 A/B。逐组对齐的 TCP 中段跃度 p95 一次由 16,097 降到 12,426 mm/s³，另一次由 12,897 升到 15,285 mm/s³。SDK 快照两对都下降约 20%，原始帧的结果仍未稳定复现。位置 RMSE 在 2.93–3.01 mm，四轮回位验证通过。 [中段筛选](../reports/teleop_long_diagnosis_20261207_211846/expanded_fixed_joint_smoothing_interior_check/comparison.json) · [原始帧对照](../reports/teleop_long_diagnosis_20261207_211846/fixed_joint_can0_interior_live/native_encoder_comparison.json) · [实测日志](../reports/teleop_long_diagnosis_20261207_211846/fixed_joint_can0_interior_live/metrics.json)

重力方向复核用安装校准中的上向量。L3 和 L4 的关节三阶差分完整拟合，其网格水平、向下位移上界分别达到 273 mm 和 216 mm。直接对原始 1:1 理想 TCP 位姿计算刚性腕部网格，在 50 Hz 参考点上可测到 L3 法兰约 296 mm 的水平位移和 L4 夹爪约 208 mm 的下降位移。这两项超出现场已给出的 200 mm 水平、100 mm 向下净空，完整轨迹留在离线和只读预演。 [完整路径的方向包络](../reports/teleop_long_diagnosis_20261207_211846/whole_l3_l4_third_difference_preview_plan/site_direction_sweep.json) · [理想姿态的刚性网格位移](../reports/teleop_long_diagnosis_20261207_211846/whole_l3_l4_third_difference_preview_plan/ideal_rigid_wrist_clearance.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_joint_smoothing_ab.py "$work/expanded_60mm_80mms_retimed/matched_expanded_candidate" \
  --output reports/同子段关节平滑
python scripts/quest_joint_can_capture.py can0 --output reports/右臂原始关节.jsonl
```

单独启动接收进程后，等待已收到四组 CAN 反馈的提示。实机批次仍由 `quest_research_batch.py` 管理起点、往返和联锁。回放结束后停止接收进程，用 `quest_joint_can_capture.py can0 --capture 原始关节.jsonl --batch 实机日志目录 --output 对照.json` 生成逐组对齐报告。复现首次权重筛选可显式使用 `--score-full-window-only`。

### 整段 L3 的接手起点搜索

在保留原始 1:1 平移和相对转角的前提下，对整条轨迹施加同一个起点平移。用原 Quest 时间和 50 Hz 参考点计算刚性腕部各网格点的位移，先求水平包络和竖直范围，再用原 HOLD 与新起点的共同 30° 关节范围重算全程逆解。模型限额用现场给出的向下 100 mm、水平和向上各 200 mm，并报告扣除 10 mm 余量后的结果。全部网格位移从原 HOLD 计算，包含进场和完整动作。 [候选搜索](../reports/teleop_long_diagnosis_20261207_211846/whole_l3_l4_clearance_rebase_full_span/results.json)

L3 选定起点在已校准的操作者坐标系向右 105.64 mm、向后 7.39 mm。完整定时路径的网格上界为向下 74.81 mm、水平 181.80 mm、向上 103.15 mm。与处于复核 HOLD 的右臂之间，模型间隙下界为 264.11 mm，已扣除相邻关节目标间的网格位移上界。L3 原始输入时长 3.59 s，进场 5.98 s，驻留 0.30 s，测试 31.92 s。模型峰值 TCP 速度为进场 24.16 mm/s、测试 64.16 mm/s。用所有原始 Quest 样本评估，平移和转角 RMSE 为 8.00 mm、10.19°，两个混合动作转折附近的峰值为 21.43 mm、26.94°。 [时钟和连杆间隙](../reports/teleop_long_diagnosis_20261207_211846/l3_rebased_qualification/qualification.json) · [原轴误差和净空包络](../reports/teleop_long_diagnosis_20261207_211846/l3_rebased_plots/rebased_path.png)

仿真及实际 50 Hz 零运动预演完成，前向及反向各检查 1,911 个候选。两臂编码器与模型姿态的最大单关节差为左 0.045°、右 0.004°。只读计划记录进场、换起点后完整输入以及反向回程。实机全程的编码器跟踪、顺滑度和回位仍待验证。 [仿真](../reports/teleop_long_diagnosis_20261207_211846/l3_rebased_virtual/result.json) · [起点复核](../reports/teleop_long_diagnosis_20261207_211846/l3_rebased_qualification/passive_start_check.json) · [零运动结果](../reports/teleop_long_diagnosis_20261207_211846/l3_rebased_zero_motion/result.json)

同样的起点搜索覆盖其余七条。右 R1、R3、R4 的完整 TCP 点间跨度为 399、296、407 mm，已超出其 100 mm 许可半径下的任意平移范围。L4 理想腕部的竖直跨度约 286 mm，上下各留 10 mm 余量后只剩 280 mm。L1 的刚性腕部水平跨度约 398 mm。L2 的搜索未找到满足起始姿态精度的候选。右 R2 在保持相对转角的前提下尝试改变起始转角，最好一轮的转角 RMSE 仍有 50.27°，其向下模型位移达到 118 mm。 [六条起点筛选](../reports/teleop_long_diagnosis_20261207_211846/remaining_six_clearance_rebase/results.json) · [转腕起点对照](../reports/teleop_long_diagnosis_20261207_211846/wrist_centering_reproducible/results.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_clearance_rebase.py "$work/whole_l3_l4_third_difference" \
  --clearance-mm 100 200 200 --reserve-mm 10 --fit-attempts 12 --output reports/整段换起点
python scripts/quest_clearance_preview.py reports/整段换起点 --clip L3 --output reports/整段L3预演计划
python scripts/quest_research_batch.py simulate reports/整段L3预演计划/preview_batch --output reports/整段L3仿真
python scripts/quest_research_batch.py run reports/整段L3预演计划/preview_batch --output reports/整段L3零运动
python scripts/quest_clearance_rebase.py "$work/whole_wrist_dominant_ik_checked" \
  --clearance-mm 100 200 200 --wrist-centering --output reports/完整转腕起点
```

### L3、L4 的起始腕姿和更快回放

对完整 L3 的两段混合动作回查关节轨迹，原重置候选在两个误差峰附近都碰到 J2、J6 的边界。调整接手腕姿时，各目标转角右乘同一个旋转，保留其相对第一帧的基座坐标旋转与原 1:1 平移。L3 在原来平移接手点把起始腕姿绕操作者后向轴转 18°，平移和转角 RMSE 由 8.00 mm、10.19° 降至拟合的 7.03 mm、8.91°。L4 选择操作者坐标下的 `[-20,142,-20]` mm 接手平移与绕右向轴 24° 的起始腕姿。这个组合通过了此前固定起始腕姿无法满足的净空检查。 [L3 腕姿对照](../reports/teleop_long_diagnosis_20261207_211846/l3_wrist_refined/results.json) · [L4 腕姿与起点对照](../reports/teleop_long_diagnosis_20261207_211846/l4_wrist_refined_clearance/results.json)

用关节 B 样条的控制点保持关节坐标界限，再对单调回放时钟做样条平滑。起止相位速度和加速度均为零。脚本逐个校核稠密速度、加速度采样以及每个 20 ms 目标的往返路径，并在相对于原始 Quest 时间的同轴图上复核拟合误差。筛选比较同一输入的原始参考，要求 50 Hz、七点三阶 Savitzky–Golay 所测 TCP 与单关节跃度的 p95 和峰值均不高于此前时钟参考。 [SciPy B 样条说明](https://docs.scipy.org/doc/scipy/reference/generated/scipy.interpolate.BSpline.html) · [离线轨迹凸包约束](https://manipulation.csail.mit.edu/trajectories.html) · [L3 十二组对照](../reports/teleop_long_diagnosis_20261207_211846/l3_wrist_spline_qualified/spline_comparison.json) · [L4 十二组对照](../reports/teleop_long_diagnosis_20261207_211846/l4_wrist_spline_qualification/spline_comparison.json)

| 完整零运动计划 | L3 | L4 |
| --- | ---: | ---: |
| 原始输入时长 | 3.59 s | 2.72 s |
| 进场时长 | 5.88 s | 8.24 s |
| 测试回放时长 | 19.32 s | 17.38 s |
| 对原始输入的计划 TCP RMSE | 7.20 mm | 1.90 mm |
| 对原始输入的计划转角 RMSE | 8.93° | 2.26° |
| TCP 跃度 p95 | 948 mm/s³ | 1,041 mm/s³ |
| 水平、向下、向上网格位移上界 | 185、86、106 mm | 145、74、171 mm |
| 前向、反向各检查 | 1,276 点 | 1,297 点 |

L3 的时长由 31.92 秒缩短约 39%，计划 TCP 跃度 p95 由 1,466 降至 948 mm/s³。两条完整计划均通过仿真和实际零运动预演，复核原 HOLD、右臂静止姿态和相对于重力方向的整臂网格。真实全程跟踪、停手和回位仍需复验。 [L3 资格数据](../reports/teleop_long_diagnosis_20261207_211846/l3_wrist_spline_qualified/qualification.json) · [L3 零运动](../reports/teleop_long_diagnosis_20261207_211846/l3_wrist_spline_zero_motion/result.json) · [L4 资格数据](../reports/teleop_long_diagnosis_20261207_211846/l4_wrist_spline_qualification/qualification.json) · [L4 零运动](../reports/teleop_long_diagnosis_20261207_211846/l4_wrist_spline_zero_motion/result.json)

用两个独立 60 mm 批次实机验证进场。L3 验证前半程，实际 TCP 幅度 53.18 mm，跟踪已下发目标的 RMSE 为 0.545 mm，尾移 0.453 mm，回位误差 0.027 mm、0.005°。L4 验证约前三分之一，实际 TCP 幅度 51.79 mm，跟踪 RMSE 为 0.539 mm，尾移 0.120 mm，回位误差 0.255 mm、0.017°。最长前向提交间隔分别为 21.84 ms、23.58 ms。两个批次的测量都对应进场轨迹。 [L3 实测](../reports/teleop_long_diagnosis_20261207_211846/l3_new_wrist_entry_live/metrics.json) · [L4 实测](../reports/teleop_long_diagnosis_20261207_211846/l4_new_wrist_entry_live/metrics.json) · [L3 同轴图](../reports/teleop_long_diagnosis_20261207_211846/l3_new_wrist_entry_plots/can1.png) · [L4 同轴图](../reports/teleop_long_diagnosis_20261207_211846/l4_new_wrist_entry_plots/can1.png)

额外离线扩大 L2、R2 求解器的关节搜索范围，保持实机入口的原有限制。即使允许拟合在原 HOLD 约 90° 范围中搜索，所测最优转角 RMSE 仍为 L2 约 36°、R2 约 19°，相应模型网格位移上界超出当前净空。当前 L2、R2 的固定腕姿与转动范围仍限制全程跟踪。 [宽关节范围离线诊断](../reports/teleop_long_diagnosis_20261207_211846/wrist_hardware_envelope_offline/results.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_clearance_rebase.py "$work/whole_l3_l4_third_difference" --clip L3 \
  --clearance-mm 100 200 200 --refine-from "$work/whole_l3_l4_clearance_rebase_full_span" \
  --wrist-rotation 0 0 18 --output reports/L3新腕姿
python scripts/quest_clearance_preview.py reports/L3新腕姿 --clip L3 \
  --spline-reference "$work/l3_rebased_qualification/qualification.json" --output reports/L3新时钟
python scripts/quest_clearance_rebase.py "$work/whole_l3_l4_third_difference" --clip L4 \
  --clearance-mm 100 200 200 --operator-offset-mm -20 142 -20 --wrist-rotation 24 0 0 \
  --output reports/L4新腕姿
python scripts/quest_clearance_preview.py reports/L4新腕姿 --clip L4 \
  --spline-reference "$work/l4_wrist_refined_clearance/prior_uniform_jerk_reference.json" \
  --output reports/L4新时钟
python scripts/quest_research_batch.py run reports/L4新时钟/preview_batch --output reports/L4整段零运动
python scripts/quest_clearance_entry_pilot.py "$work/l3_wrist_spline_qualified" \
  --fraction .5 --output reports/L3进场前半程
python scripts/quest_clearance_entry_pilot.py "$work/l4_wrist_spline_qualification" \
  --fraction .35 --output reports/L4进场约前三分之一
```

### 八条长程录制的实时算法留出对照

用原始 Quest 采样时间与主机到达时间做因果回放。八条完整动作先用同一反馈模型比较包络投影后的转向恢复、平移与旋转分别投影，然后把方向恢复的两个强度与原版扩展到同一批 16 个重复动作。L4 的单条完整动作在方向恢复候选下，平移 RMSE 由 39.47 mm 降至 34.32 mm，TCP 线跃度 p95 降低 8.4%。两个弱权重在留出动作中均有回退，调参段四类跃度的候选与原版比值中位数为 1.0058 和 1.0005。 [完整八条](../reports/teleop_long_diagnosis_20261207_211846/online_projection_full_ab/results.json) · [重复动作与留出排名](../reports/teleop_long_diagnosis_20261207_211846/online_projected_reversal_repeats/ranking.json)

同样的 16 个动作还比较了控制周期内已经到达的全部帧。两种方法分别按原滤波递推和线性帧间输入的一阶响应处理 90 Hz 源，外环保持 50 Hz，参考只使用该 tick 前已经到达的帧。两种候选均通过留出跟踪误差门槛，调参段的跃度比值中位数为 1.0145 和 1.0661。这两项仍作为离线实验选项，实时遥操默认参数沿用已验证配置。 [原速重采样对照](../reports/teleop_long_diagnosis_20261207_211846/online_native_grip_repeats/results.json)

将右臂 TCP 半径临时按 200 mm 做离线筛选，现场配置仍为 100 mm。R4 的理想 TCP 直径 407 mm 超出该假设。L3、L4 使用过的整段接手腕姿思路也在 R1、R3 上复核。R1 的四种转腕候选拟合后整臂水平位移至少 204.10 mm，R3 的三个已拟合候选向下至少 106.29 mm。此筛选保持原录制的相对平移和转角。 [右臂 200 mm 假设](../reports/teleop_long_diagnosis_20261207_211846/right_workspace200_offline_screen/results.json) · [右臂接手腕姿对照](../reports/teleop_long_diagnosis_20261207_211846/right_workspace200_wrist_centering/results.json)

### 整段回放的反馈与出点余量

用两段左臂进场的真实指令和编码器反馈，拟合 5 ms 纯延迟与 15 ms 一阶时间常数。每段留出时，另一段的模型对其关节位置 RMSE 均约 0.011°。两个实机短段中，控制器读到的编码器年龄 p95 为 6.22 ms。模拟额外增加 40 ms 驱动响应延迟时，完整 L3 和 L4 前向的最大指令领先量分别达到现有门槛的 20.2% 和 17.8%。该模型只用两段进场数据拟合，全程实机跟踪仍由新鲜反馈复验。 [模型、交叉验证和敏感性分析](../reports/teleop_long_diagnosis_20261207_211846/l3_l4_paced_feedback_screen.json)

首轮全程候选将步间 TCP 速度限制为 50 mm/s、单关节限制为 20°/s。L4 额外预留 0.5° 目标关节余量，参数为 `--target-joint-excursion-deg 29.5`，现有实机偏移护栏保留 30°。原始 Quest 位移用 1:1 目标，接手点与腕姿整体调整，回放时钟依据连续关节路径放慢。

| 50 Hz 计划及零运动测量 | L3 | L4 |
| --- | ---: | ---: |
| 录制动作时长 | 3.59 s | 2.72 s |
| 进场与测试时长 | 5.88 / 23.40 s | 8.24 / 21.98 s |
| 到原始参考的计划平移、转角 RMSE | 7.20 mm / 8.93° | 2.03 mm / 2.41° |
| 进场、全程及原路返回的水平、向下、向上网格上界 | 185 / 86 / 106 mm | 145 / 75 / 172 mm |
| 前向和反向各检查 | 1,480 点 | 1,527 点 |
| 零运动下发、超期 | 0 / 0 | 0 / 0 |
| 最窄前向提交准备余量 | 36.74 ms | 35.95 ms |

零运动前向准备余量计算到日志中的几何与节拍检查完成，同臂短程实机的 SDK 提交尾段最长为 2.14 ms。完整回放批次另外绑定用于连杆净空校核的静止臂编码器姿态，轮次开始前和运行中持续核对。主动臂起点、驱动、反馈、几何、提交速度与急停检查继续由现有受联锁入口执行。 [资格核验 L3](../reports/teleop_long_diagnosis_20261207_211846/l3_first_full_peer_bound_qualification/qualification.json) · [资格核验 L4](../reports/teleop_long_diagnosis_20261207_211846/l4_first_full_peer_bound_qualification/qualification.json) · [绑定批次的零运动结果](../reports/teleop_long_diagnosis_20261207_211846/l3_l4_paced_supervised_preview/result.json) · [截止时刻统计](../reports/teleop_long_diagnosis_20261207_211846/l3_l4_paced_supervised_preview/deadline_budget.json)

轨迹图前两行对齐到原 Quest 采样时间，末行使用实际回放计划时钟。虚线表示原 1:1 平移参考，位姿误差由同一原始时间相位的计划样本计算。新资格核验会写出绘图用的 `test_timeline.json`。 [原始位姿与计划同轴图](../reports/teleop_long_diagnosis_20261207_211846/l3_l4_paced_plan_comparison.png)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_clearance_rebase.py "$work/whole_l3_l4_third_difference" --clip L4 \
  --clearance-mm 100 200 200 --operator-offset-mm -20 142 -20 --wrist-rotation 24 0 0 \
  --target-joint-excursion-deg 29.5 --output reports/L4腕姿与反馈余量
python scripts/quest_clearance_preview.py reports/L4腕姿与反馈余量 --clip L4 \
  --spline-reference "$work/l4_wrist_refined_clearance/prior_uniform_jerk_reference.json" \
  --tcp-speed-mm-s 50 --joint-speed-deg-s 20 --output reports/L4限速资格核验
python scripts/quest_replay_feedback_screen.py "$work/l3_first_full_peer_bound_qualification/preview_batch" \
  "$work/l4_first_full_peer_bound_qualification/preview_batch" \
  --pilot "$work/l3_new_wrist_entry_live" --pilot "$work/l4_new_wrist_entry_live" \
  --output reports/整段编码器敏感性.json
python scripts/quest_research_batch.py simulate "$work/l3_l4_paced_supervised_batch" \
  --output reports/原全程批次的离线复现
MPLBACKEND=Agg /home/generic/miniconda3/bin/python scripts/quest_clearance_timeline_plot.py \
  "$work/l3_first_full_timeline" "$work/l4_first_full_timeline" \
  --output reports/整段同轴对照.png
```

现场确认对应整段往返净空与看护后，在同一批次运行 `quest_research_batch.py run` 时加上 `--execute --site-clear --supervised --preview-result reports/整段监督预演/result.json`，并指定新的输出目录。批次遇到联锁或回位验证失败时结束，日志保存停点与最后的实测反馈。

实机完成后，可用 `--full-path-qualification` 把每个实际提交点与同相位的原 Quest 目标对齐。该统计核对关节路径、顺序和批次限额，跳过进场与回程，保留按 50 Hz 对齐的编码器误差和相对排定输入的延迟。常规统计同时保留提交间隔、尾移和回位误差。

```bash
python scripts/quest_research_metrics.py reports/整段实机 --output reports/整段实机/metrics.json \
  --full-path-qualification "$work/l3_first_full_timeline" "$work/l4_first_full_timeline"
MPLBACKEND=Agg /home/generic/miniconda3/bin/python scripts/quest_timing_report.py reports/整段实机 \
  --research-run --output reports/整段编码器同轴对照
```

### 同等跃度约束下的提速

先保持同一个关节拟合和接手位姿，把离线速度上限从 50 mm/s、20°/s 提升到 70 mm/s、22°/s 以及 80 mm/s、25°/s。较宽的跃度门槛允许 L3 测试段缩短到 20.78 s、L4 到 18.68 s，此时 TCP 跃度 p95 分别比 50 mm/s 计划高 13.9% 和 38.1%。 [L3 速度对照](../reports/teleop_long_diagnosis_20261207_211846/l3_full_80mms_offline/qualification.json) · [L4 速度对照](../reports/teleop_long_diagnosis_20261207_211846/l4_full_80mms_offline/qualification.json)

进一步扫描单调相位时钟的样条结点间距，要求 TCP 和关节跃度的 p95 与最大值都低于或等于同条 50 mm/s 路径。L4 时间最短的匀速候选的 TCP 跃度 p95 达到 2,064 mm/s³。用 `--require-spline-match` 选择通过参考跃度门槛的全程计划。两条轨迹继续使用各自同一组 1:1 参考、接手点和腕姿。跃度用 50 Hz 计划序列的七点三阶 Savitzky–Golay 估计，关节列取单关节绝对值的最大值。

| 同一跃度门槛内的离线结果 | L3 | L4 |
| --- | ---: | ---: |
| 全程动作计划时长 | 23.40 → 22.80 s | 21.98 → 21.06 s |
| 计划 TCP 峰值速度 | 48.50 → 66.01 mm/s | 42.75 → 65.71 mm/s |
| TCP 跃度 p95 | −10.6% | −28.6% |
| 单关节跃度 p95 | −19.4% | −43.8% |
| 平移、转角 RMSE | 7.20 mm / 8.93° | 2.03 mm / 2.41° |

提速候选的整臂方向位移模型上界分别为 L3 水平 184、向下 85、向上 106 mm，以及 L4 水平 145、向下 74、向上 171 mm。两个候选通过独立仿真和绑定静止臂的零运动预演。前向和反向各核对 1,450 个 L3 点、1,481 个 L4 点，均为零下发、零超期。最窄前向准备余量为 37.09 和 35.05 ms。全程实机编码器和现场跟踪仍待测。 [L3 全部时钟候选](../reports/teleop_long_diagnosis_20261207_211846/l3_full_80mms_match_50mms_jerk/spline_comparison.json) · [L4 全部时钟候选](../reports/teleop_long_diagnosis_20261207_211846/l4_full_80mms_strict_jerk/spline_comparison.json) · [提速同轴图](../reports/teleop_long_diagnosis_20261207_211846/l3_l4_80mms_matched_plan_comparison.png) · [零运动预演](../reports/teleop_long_diagnosis_20261207_211846/l3_l4_80mms_matched_supervised_preview/result.json) · [预演时间统计](../reports/teleop_long_diagnosis_20261207_211846/l3_l4_80mms_matched_supervised_preview/deadline_budget.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_clearance_preview.py "$work/l4_rebased_feedback_headroom" --clip L4 \
  --spline-reference "$work/l4_first_full_timeline/qualification.json" --require-spline-match \
  --tcp-speed-mm-s 80 --joint-speed-deg-s 25 --clock-smoothing-s 0 .08 .16 .24 .32 .48 .64 \
  --output reports/L4同等跃度提速
```

### 原速投影接续与 L1 整段走廊

八条现版离线回放按同一 50 Hz 网格、七点三阶 Savitzky–Golay 重新比对。各取 TCP 线跃度最高的 5% 样本，57 点中有 51 点的原 1:1 输入速度超过 100 mm/s。全段 1,069 点中有 960 点超过这一研究速度。投影状态在前后三个 tick 内改变的比例在高跃度样本约为 74%，全段约为 79%。以此排查的接续候选只在手继续沿同一方向移动时带入少量上一 tick 的裁剪残差，停手、反向或明确关节触限时消除对应方向残差。 [八条原速状态对齐](../reports/teleop_long_diagnosis_20261207_211846/projection_jerk_attribution.json)

位置残差上限为 2 mm 和 5 mm 的两组候选，在 16 个重复动作的调参段上，跃度比值中位数比现版分别增加 4.2% 和 8.2%。八个完整验收动作分别有 3 个和 5 个超出跟踪或延迟门槛。另一套六个带标记持键停手的留出片段中，两组各有四个超出门槛，尾移最大增加 0.12 和 0.30 mm，两组结果保留在离线实验中。 [完整原速对照](../reports/teleop_long_diagnosis_20261207_211846/projection_carry_full/ranking.json) · [重复动作](../reports/teleop_long_diagnosis_20261207_211846/projection_carry_repeats/ranking.json) · [持键停手](../reports/teleop_long_diagnosis_20261207_211846/projection_carry_holdouts/ranking.json)

L1 的接手点平移后，回放路径对原 HOLD 的幅度比对接手点的幅度更小。整段重算与重新定时现在都用原 HOLD 校核走廊，与受联锁执行入口一致。统计步间速度仍从实际前一个计划点计算。L1 保留原始 1:1 参考，原始手势在水平方向的跨度为 394.16 mm。四个起始腕姿中，三组在新走廊计算及 1 mm 诊断余量下通过拟合环节。 [L1 四组腕姿及各关节界限](../reports/teleop_long_diagnosis_20261207_211846/l1_centered_hold_corridor/results.json)

整臂网格位移上界按关节线性插值逐段计算。每个连杆固定偏移的二阶位置导数上界为其长度乘以祖先关节总转角的平方。曲线偏离两端点连线的上界为该导数上界乘以归一化时间段长度平方再除以八。用这一弦偏差计算相对 HOLD 的径向和方向位移。对臂间隙核验继续用两端点之间的关节弧长界。L1 先前把同一网格的全程最大弧长余量加到所有采样峰值，夹爪的计算上界因此多出约 10 mm。 [修正前的网格细分对照](../reports/teleop_long_diagnosis_20261207_211846/l1_clearance_mesh_breakdown.json)

选定的 L1 起始腕姿旋转 9.47°。50 mm/s 限额下进场 10.66 s、完整动作 57.74 s，计划峰值为 48.54 mm/s。原输入相位上的计划平移和转角 RMSE 为 0.584 mm、0.345°。整臂相对原 HOLD 的模型位移上界为水平 198.52 mm、向下 76.20 mm、向上 61.47 mm。对臂间隙下界为 256.69 mm。这条路径在水平边界只留约 1.49 mm 模型差值，当前批次用于仿真及只读核对。只读实际往返各检查 3,436 点，零运动下发、零超期，最窄的前向提交准备余量为 36.30 ms。 [L1 资格核验](../reports/teleop_long_diagnosis_20261207_211846/l1_hold_corridor_full_qualification/qualification.json) · [仿真](../reports/teleop_long_diagnosis_20261207_211846/l1_hold_corridor_full_virtual/result.json) · [只读往返](../reports/teleop_long_diagnosis_20261207_211846/l1_hold_corridor_full_readonly_preview/result.json) · [截止时刻统计](../reports/teleop_long_diagnosis_20261207_211846/l1_hold_corridor_full_readonly_preview/deadline_budget.json) · [1:1 目标与完整计划同轴图](../reports/teleop_long_diagnosis_20261207_211846/l1_hold_corridor_full_plan_comparison.png)

80 mm/s 限额的均匀回放将 L1 动作段缩短到 36.10 s，TCP 跃度 p95 从 124.36 升到 400.85 mm/s³。以 50 mm/s 的跃度和跟踪作为严格门槛时，扫描的三次及五次样条最小平移 RMSE 约为 1.49 mm，超出 0.25 mm 的附加误差门槛。只读批次选用 50 mm/s 的完整路径。 [80 mm/s 离线资格](../reports/teleop_long_diagnosis_20261207_211846/l1_hold_corridor_full_uniform_80mms/qualification.json) · [样条对照](../reports/teleop_long_diagnosis_20261207_211846/l1_hold_corridor_full_spline_80mms/spline_comparison.json)

右臂也按原始 1:1 位姿重算。对测试过的起始腕姿，同时解整条 TCP 最小包围球和刚性腕部方向净空，R1 和 R3 所需半径最小分别为约 199.51 和 159.62 mm。R4 单凭原始 TCP 点间距就至少需要 203.43 mm 半径。即使在离线假设半径内，R1 的接手精度仍超限，R3 的完整拟合网格水平上界为 200.69 mm。实机右臂配置为 100 mm。 [理想包围球](../reports/teleop_long_diagnosis_20261207_211846/right_exact_1to1_minimal_tcp_envelopes.json) · [R1 接手检验](../reports/teleop_long_diagnosis_20261207_211846/r1_minimum_radius_adjusted_wrist_fit/results.json) · [R3 整臂检验](../reports/teleop_long_diagnosis_20261207_211846/r3_minimum_radius_adjusted_wrist_fit/results.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_clearance_rebase.py "$work/remaining_six_reference_poses" --clip L1 \
  --clearance-mm 100 200 200 --reserve-mm 1 --wrist-centering --target-joint-excursion-deg 29.5 \
  --output reports/L1原HOLD走廊
python scripts/quest_clearance_preview.py reports/L1原HOLD走廊 --clip L1 \
  --tcp-speed-mm-s 50 --joint-speed-deg-s 20 --output reports/L1全程资格
python scripts/quest_research_batch.py run reports/L1全程资格/preview_batch --output reports/L1只读全程
```

### L2、R2 的全程转腕与关节行程

固定接手姿态的旧拟合还叠加了一层以接手关节角为中心的范围。现在拟合与执行均使用原 HOLD 的关节范围，以接手点开始计算实际步间运动。与此同时，新增离线求解器把接手的七个关节和整段路径一起拟合。每个目标的平移为接手 TCP 加原始位移，转角为原始相对旋转左乘接手腕姿。拟合用 TCP 半径与方向网格余量引导，完整进场、原始时间相位、触限和两臂净空交给独立检查。 [固定接手点复核](../reports/teleop_long_diagnosis_20261207_211846/wrist_centering_single_hold_joint_box/results.json) · [L2 联合求解](../reports/teleop_long_diagnosis_20261207_211846/l2_free_clutch_anchor/results.json) · [R2 联合求解](../reports/teleop_long_diagnosis_20261207_211846/r2_free_clutch_anchor/results.json)

下表为按原 Quest 相位比较的计划平移和转角 RMSE。45° 和 60° 是离线敏感性比较，仍用原实机入口的关节范围判定准入。

| 拟合关节范围 | L2 平移 / 转角 RMSE | R2 平移 / 转角 RMSE |
| --- | ---: | ---: |
| 29.5°，查验通过的模型路径 | 22.88 mm / 29.18° | 20.05–20.08 mm / 19.93–19.94° |
| 45°，离线诊断 | 12.63 mm / 8.65° | 11.83 mm / 3.78° |
| 60°，离线诊断 | 1.28 mm / 1.13° | 6.22 mm / 1.54° |

45°、60° 比较按拟合目标函数选择。29.5° 时，L2 的 J5、J6、J7 分别在 59、47、91 个 50 Hz 计划点距界限不超过 0.25°，R2 的 J2、J5、J6、J7 对应为 39、59、15、30 个点。当前实机范围对这两条的全姿态跟踪仍有可量化的限制。60° 比较保持原始手势和模型净空，触发原有的关节行程检查。 [误差、关节偏移与原 Quest 同轴图](../reports/teleop_long_diagnosis_20261207_211846/wrist_joint_start_bound_sweep.png) · [逐条行程和关节触限统计](../reports/teleop_long_diagnosis_20261207_211846/wrist_joint_start_bound_sweep.json)

原关节范围下保留的完整路径完成了进场及反向回程仿真。L2 以 50 mm/s 和 20°/s 限额运行，进场 9.44 s，测试段 55.84 s。整臂网格位移上界为水平 186.80、向下 35.26、向上 186.67 mm。R2 以同一速度限额规划，进场 6.80 s，测试段 74.32 s。网格位移上界为水平 186.99、向下 82.46、向上 162.22 mm。两条完整路径的编码器跟踪、停手和回位仍待有联锁的实机复验。 [L2 资格](../reports/teleop_long_diagnosis_20261207_211846/l2_joint_start_qualification/qualification.json) · [L2 仿真](../reports/teleop_long_diagnosis_20261207_211846/l2_joint_start_virtual/result.json) · [R2 资格](../reports/teleop_long_diagnosis_20261207_211846/r2_joint_start_qualification/qualification.json) · [R2 仿真](../reports/teleop_long_diagnosis_20261207_211846/r2_joint_start_virtual/result.json)

两次本机只读预演覆盖完整往返。L2 每向 3,280 个点，R2 每向 4,072 个点，总计 14,704 个点。两条均为零运动下发、零超期。相对于 40 ms 截期，最窄的前向提交准备余量分别为 33.05 ms 和 36.41 ms。 [L2 预演与日志](../reports/teleop_long_diagnosis_20261207_211846/l2_joint_start_readonly_preview/result.json) · [L2 时序](../reports/teleop_long_diagnosis_20261207_211846/l2_joint_start_readonly_preview/deadline_budget.json) · [R2 预演与日志](../reports/teleop_long_diagnosis_20261207_211846/r2_joint_start_readonly_preview/result.json) · [R2 时序](../reports/teleop_long_diagnosis_20261207_211846/r2_joint_start_readonly_preview/deadline_budget.json)

只对 J5、J6、J7 试用较宽拟合范围，J1–J4 仍在 29.5° 内。离线 L2 的平移和转角 RMSE 为 1.41 mm、2.45°，R2 为 5.02 mm、1.47°。两条均按现行关节行程检查判定为不可进入实机批次。 [L2 仅放宽腕部的诊断](../reports/teleop_long_diagnosis_20261207_211846/l2_joint_start_wrist_only_diagnostic/results.json) · [R2 仅放宽腕部的诊断](../reports/teleop_long_diagnosis_20261207_211846/r2_joint_start_wrist_only_diagnostic/results.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_joint_start_rebase.py "$work/whole_wrist_dominant_ik_checked" --clip L2 \
  --clearance-mm 100 200 200 --constrain-fit-clearance --repeats 3 --max-evaluations 110 \
  --output reports/L2接手与整段联合拟合
python scripts/quest_clearance_preview.py reports/L2接手与整段联合拟合 --clip L2 \
  --tcp-speed-mm-s 50 --joint-speed-deg-s 20 --output reports/L2完整资格
python scripts/quest_research_batch.py run reports/L2完整资格/preview_batch --output reports/L2完整只读
python scripts/quest_joint_start_rebase.py "$work/whole_wrist_dominant_ik_checked" --clip R2 \
  --clearance-mm 100 200 200 --constrain-fit-clearance --fit-buffer-mm 8 \
  --repeats 3 --max-evaluations 110 --output reports/R2接手与整段联合拟合
```

### 右臂其余三条的半径与净空下界

对 R1、R3、R4 保留同一 1:1 输入，单独提高离线拟合器使用的半径参数，仍按 100 mm 的现行右臂半径检查准入。对三组诊断路径的入场和完整关节插值分别复查模型自碰撞、可用关节范围、整臂网格位移及与静止对臂的间隙。R1 和 R3 的拟合误差已明显降低，所需模型路径半径为 193.68 和 155.25 mm。R4 在把拟合半径由 245 增至 270 mm 后误差几乎相同，整个路径仍受竖直净空约束。

| 轨迹 | 诊断模型路径半径 | 平移 / 转角 RMSE | 现行右臂半径给出的最小可能峰值误差 |
| --- | ---: | ---: | ---: |
| R1 | 193.68 mm | 3.38 mm / 1.57° | 99.38 mm |
| R3 | 155.25 mm | 0.88 mm / 0.63° | 47.78 mm |
| R4 | 233.60 mm | 22.63 mm / 0.69° | 103.43 mm |

峰值误差下界取自原始采样位移最远的两点。两点在直径 200 mm 的球内输出时，至少一端的误差不小于超出直径的距离的一半。R4 原始 TCP 竖直跨度为 379.36 mm，仅由向下 100 mm 加向上 200 mm 的净空可推出至少 39.68 mm 的峰值误差。两条下界都适用于任何接手平移或时间重定标。 [三条原始位移下界与独立模型审查](../reports/teleop_long_diagnosis_20261207_211846/right_full_diagnostic_geometry_audit.json)

### 相位速度优化与接近终点的节拍

沿固定录制相位建模速度平方。三次样条在采样点共同满足 TCP 速度、单关节速度与加速度约束。可选跃度引导把局部速度上界代入关节跃度公式，得到对速度平方及其一阶和二阶导数的线性约束。用积分把相位还原成 50 Hz 计划时间，在该时间轴重查每个关节段、净空、三类跃度和原始相位的跟踪误差。另一种三次样条把关节控制点放在指令关节盒内，同时保留全速率的源关节点作为拟合目标。它通过两端重复控制点让首末关节速度为零。这里的线性规划使用离散约束和独立复检。 [速度平方与路径参数化](https://arxiv.org/abs/1707.07239) · [关节跃度公式](https://doi.org/10.1017/S026357472300022X)

五条已完成全程零运动预演的基线共核对 27,590 个往返点。用同样 50 mm/s 和 20°/s 限额重定时。跃度取 50 Hz 计划点的七点三阶 Savitzky–Golay 结果，其中 TCP 角跃度来自基座坐标下的连续转角增量。下表为新增候选的计划结果。 [五条对照数据](../reports/teleop_long_diagnosis_20261207_211846/bounded_phase_clock_five_trajectory_summary.json) · [提速和跃度百分比图](../reports/teleop_long_diagnosis_20261207_211846/bounded_phase_clock_comparison.png)

| 轨迹 | 原计划 / 局部时钟动作段 | TCP 线跃度 p95 | TCP 角跃度 p95 | 单关节跃度 p95 |
| --- | ---: | ---: | ---: | ---: |
| L1 | 57.74 / 44.44 s | −52.2% | −27.9% | −30.6% |
| L2 | 55.84 / 36.32 s | −19.0% | −13.9% | −22.7% |
| R2 | 74.32 / 64.58 s | −11.3% | −52.1% | −46.6% |
| L3 | 23.40 / 29.56 s | −3.8% | −14.3% | −29.1% |
| L4 | 21.98 / 23.78 s | −14.1% | −42.2% | −45.2% |

L1、L2、R2 的提速候选共核对 17,320 个往返点，零运动下发、零超期。三个候选的跟踪误差对原始时间相位几乎相同。以已有的实机短段拟合简化响应模型，预测命令到末端的 TCP RMSE 分别由 0.888、0.293、0.195 mm 升至 1.113、0.479、0.285 mm。延迟再人为增加 40 ms 时，三个候选仍处于原有编码器领先额度内。该模型用于灵敏度比较。 [L1 只读](../reports/teleop_long_diagnosis_20261207_211846/l1_bounded_phase_clock_readonly/result.json) · [L2 只读](../reports/teleop_long_diagnosis_20261207_211846/l2_bounded_phase_clock_readonly/result.json) · [R2 只读](../reports/teleop_long_diagnosis_20261207_211846/r2_bounded_phase_clock_readonly/result.json) · [反馈响应模型](../reports/teleop_long_diagnosis_20261207_211846/bounded_phase_clock_feedback_sensitivity.json)

按录制末 50 ms 的相位另行比较时，L1、L2、R2 的初版候选从 1.30、1.17、1.50 s 分别变为 1.47、2.93、11.76 s。回放相位接近终点的用时与终点驻留期间由编码器测出的余移是两个量。L2 的末段匹配候选令总时长为 43.98 s，末 50 ms 对应 1.08 s。L1、R2 的末段匹配对照保留原时钟。这次 L3、L4 的全程实机批次采用已确认的 23.40 s 和 21.98 s 计划。 [L1 末段匹配](../reports/teleop_long_diagnosis_20261207_211846/l1_terminal_phase_clock_50mms/spline_comparison.json) · [L2 末段匹配](../reports/teleop_long_diagnosis_20261207_211846/l2_terminal_phase_clock_50mms/qualification.json) · [R2 末段匹配](../reports/teleop_long_diagnosis_20261207_211846/r2_terminal_phase_clock_50mms/spline_comparison.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_clearance_preview.py "$work/l2_joint_start_mesh_guide" --clip L2 \
  --spline-reference "$work/l2_joint_start_qualification/qualification.json" \
  --local-clock-stride 2 4 8 16 --match-terminal-phase \
  --tcp-speed-mm-s 50 --joint-speed-deg-s 20 --output reports/L2局部时钟与末段匹配
```

### L3、L4 首次全程真机往返

左臂 `can1` 依次回放 L3 和 L4，右臂保持。沿用现场核对过的 50 mm/s TCP 和 20°/s 单关节指令限速。两轮共提交 6,014 个目标点，零超期，均由编码器核对回到原 HOLD。动作段的采样和对齐使用 50 Hz，平移与关节角线性插值，旋转用 SLERP。表中的滞后根据目标速度和编码器速度的相关性估算，时间分辨率为 20 ms。TCP 余移是到达终点容差后 300 ms 驻留中的最大位移。 [实机批次](../reports/teleop_long_diagnosis_20261207_211846/l3_l4_paced_supervised_live/result.json) · [指标与滤波说明](../reports/teleop_long_diagnosis_20261207_211846/l3_l4_paced_supervised_live/metrics.json) · [同轴对照图](../reports/teleop_long_diagnosis_20261207_211846/l3_l4_paced_supervised_live_plots/can1.png)

| 实测量 | L3 | L4 |
| --- | ---: | ---: |
| 对原 1:1 Quest 参考的 TCP 平移 / 转角 RMSE | 7.74 mm / 9.88° | 3.39 mm / 2.75° |
| 对下发目标的 TCP 平移 / 转角 RMSE | 3.82 mm / 1.51° | 1.39 mm / 0.54° |
| 目标到编码器估算平移 / 转角滞后 | 20 / 80 ms | 20 / 40 ms |
| 动作段最长提交间隔 | 25.18 ms | 24.85 ms |
| 40 ms 以上动作段暂停 | 0 | 0 |
| 编码器 TCP 线跃度 p95 | 23,130 mm/s³ | 17,990 mm/s³ |
| 编码器 TCP 角跃度 / 单关节跃度 p95 | 3,015 / 4,977 °/s³ | 2,250 / 3,759 °/s³ |
| 终点驻留最大 TCP 余移 | 0.10 mm | 0.04 mm |
| 回位 TCP / 最大单关节差 | 0.07 mm / 0.012° | 0.21 mm / 0.014° |

编码器与 CAD 网格重建显示，L3 的整臂水平位移为 191.23 mm（实测编码器样本），样本间线性关节插值的模型上界为 191.26 mm，超过现场确认的 185 mm。L3 因此未通过本批净空验收。L4 的水平、向下、向上运动模型上界依次为 141.12、69.77、166.72 mm，均在本批范围内。两臂保留在原 HOLD，本批之后转入离线分析。 [确认范围](../reports/teleop_long_diagnosis_20261207_211846/l3_l4_paced_supervised_live/operator_confirmation.json) · [编码器扫掠重建](../reports/teleop_long_diagnosis_20261207_211846/l3_l4_paced_supervised_live/encoder_mesh_sweep.json)

在 L3 水平位移峰值样本，名义目标网格的位移为 178.00 mm。同期 J6 的编码器值落后目标 4.91°，仅在该样本用 J6 目标值代替编码器值，夹爪网格位移就减少 14.74 mm。L3 中 J6 请求速度绝对值超过 15°/s、且沿同向存在至少 1° 领先的样本中，请求与实测速度的中位数分别是 17.40 和 13.95°/s。此结果定位到关节跟踪，固件响应还需单独测量。 [峰值样本与关节对照](../reports/teleop_long_diagnosis_20261207_211846/l3_l4_paced_supervised_live/scope_and_tracking_diagnosis.json)

新版完整路径实验在启动、动作、返回与驻留时检查活动臂的 CAD 网格位移，并在提交前的最新编码器向量改变时重查。名义路径相对已确认的范围预留 10 mm，L3 的在线停止阈值设为现场范围内侧 5 mm，即水平 180 mm、向下 81 mm、向上 101 mm。原日志中首个触发样本出现在第一次提交后 16.25 s，当时水平为 180.11 mm。事后记录的峰值出现在 29.22 s。新版停止阈值在离线回放样本上的单次网格计算耗时 p95 约 0.19 ms，计算测量尚未包含实机循环的调度和 CAN 开销。停止阈值量化的是模型与编码器，现场外物、工具和线缆净空仍按现有操作流程确认。 [旧样本触发点与新路径压力复验](../reports/teleop_long_diagnosis_20261207_211846/l3_encoder_mesh_fast_stress.json)

离线调节 L3 接手腕姿并保留全部相对运动后，名义水平扫掠上界降至 171.18 mm。再使用局部时钟便可把动作段从均匀慢放的 43.44 s 降到 30.52 s，较首轮实机计划增加 7.12 s。相对于首轮计划，按原 Quest 相位计算的平移／转角 RMSE 从 7.20 mm／8.93°降至 1.26 mm／0.75°，计划 TCP 线跃度和单关节跃度 p95 分别降低 13.8% 和 35.8%。整段把 J6 计划速度限制为 12°/s 时，均匀慢放需要 72.38 s。把首轮的编码器误差按同一录制相位叠到 30.52 s 候选上，模型往返的水平位移样本峰值为 173.30 mm。新候选在虚拟时钟验证了 3,468 个往返点，实机跟踪和提交时序仍待复验。 [新路径与时钟](../reports/teleop_long_diagnosis_20261207_211846/l3_encoder_headroom_fast_qualification/qualification.json) · [J6 限速对照](../reports/teleop_long_diagnosis_20261207_211846/l3_encoder_headroom_j6_12_qualification/qualification.json) · [往返仿真](../reports/teleop_long_diagnosis_20261207_211846/l3_encoder_headroom_fast_sim/result.json) · [相位对齐的网格和动作时钟对比](../reports/teleop_long_diagnosis_20261207_211846/l3_encoder_scope_corrective_comparison.png)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_clearance_preview.py "$work/l3_encoder_headroom_rebase" --clip L3 \
  --spline-reference "$work/l3_first_full_timeline/qualification.json" \
  --local-clock-stride 2 4 8 16 --tcp-speed-mm-s 50 --joint-speed-deg-s 20 \
  --output reports/L3新版扫掠资格
python scripts/quest_swept_motion.py "$work/l3_l4_paced_supervised_live" \
  --feedback-stress "$work/l3_first_full_timeline" reports/L3新版扫掠资格 \
  --output reports/L3编码器误差复验.json
python scripts/quest_research_batch.py simulate reports/L3新版扫掠资格/preview_batch \
  --output reports/L3新版虚拟往返
python scripts/quest_research_batch.py prepare-qualified reports/L3新版扫掠资格 \
  --output reports/L3新版单臂批次
```

### L3 新路径的实机复测与单程回位准备

新版的左臂真机零运动预演核对 3,468 个往返点，起始编码器与原 HOLD 的最大单关节差为 0.015°，动作段几何就绪后至截期的最小余量为 31.33 ms。获得现场确认后执行一轮，在第 1,470 个目标处因截期超时停批并保持当时位置。编码器样本与 CAD 网格重建的整臂水平、向下、向上扫掠上界为 171.25、71.90、92.36 mm，均在新版软件停止阈值之内。停点距原起点 75.49 mm，最大关节差 27.19°。 [零运动记录](../reports/teleop_long_diagnosis_20261207_211846/l3_encoder_headroom_fast_readonly/result.json) · [截期余量](../reports/teleop_long_diagnosis_20261207_211846/l3_encoder_headroom_fast_readonly/deadline_budget.json) · [实机停批及完整日志](../reports/teleop_long_diagnosis_20261207_211846/l3_encoder_headroom_fast_live/result.json) · [编码器扫掠复核](../reports/teleop_long_diagnosis_20261207_211846/l3_encoder_headroom_fast_live/encoder_mesh_sweep.json)

对两轮共同覆盖的 269 个 Quest 原始采样相位作配对，编码器相对各自 1:1 接手参考的平移／转角 RMSE 从 7.59 mm／10.13° 变为 4.53 mm／2.08°，位置峰值则由 17.18 mm 增至 17.73 mm。由于中断，比对覆盖录制的 0.011–2.996 s。超期点的四帧分别提交至 `0x155`、`0x156`、`0x157`、`0x170`。单帧写入耗时 0.040–0.103 ms，最长的 22.14 ms 间隔出现在第 2 帧写入返回和第 3 帧开始之间。SDK 调用共用 22.74 ms，比截期晚 6.64 ms。现有记录可以定位帧间空窗，尚不能确定其底层调度原因。 [共同相位与超期帧时间轴](../reports/teleop_long_diagnosis_20261207_211846/l3_encoder_headroom_fast_live/matched_prefix_and_deadline.json) · [实测误差同轴图](../reports/teleop_long_diagnosis_20261207_211846/l3_encoder_headroom_fast_live/matched_prefix_error.png)

用之前两条已完整执行的 L3、L4 拟合每个关节的延迟和一阶时间常数，按整条轨迹交叉留出，并比较是否限制模拟速度。J6 在两个方向的留出拟合中都选择了约 14°/s 的有效上限。留出 L3 的 J6 误差由 0.970° 降至 0.043°，留出 L4 由 0.454° 降至 0.036°。这个数值用于生成后续时钟和提交余量候选，代表这两次试验中的实测响应拟合。按 TCP 40 mm/s 和 J6 14°/s 规划的新 L3 动作段为 34.94 s，实际提交的硬限仍为 50 mm/s 和单关节 20°/s。 [留出拟合](../reports/teleop_long_diagnosis_20261207_211846/l3_l4_measured_per_joint_rate_response.json) · [新节拍计划](../reports/teleop_long_diagnosis_20261207_211846/l3_headroom_j6_14_pacing_qualification/qualification.json)

原路回放的关节位置相对故障 HOLD 最多偏离 46.00°，超出回位的双起点 30° 走廊。独立检查的直达单程回位以两端停止的关节时间曲线限速，网格范围相对原起点为水平 33.51 mm、向下 72.21 mm、向上 12.47 mm。模型峰值 TCP 速度为 7.30 mm/s，单关节为 2.58°/s，回位硬限为 10 mm/s 和 5°/s。零运动预演核对 989 点。实际回位使用同一计划、匹配的零运动记录和独立现场确认。 [回位范围和限速](../reports/teleop_long_diagnosis_20261207_211846/l3_deadline_direct_recovery_plan/qualification.json) · [单程零运动预演](../reports/teleop_long_diagnosis_20261207_211846/l3_deadline_direct_recovery_readonly/result.json)

授权后的单程回位完成 989 次提交，零超期。按实际提交间隔计算的目标 TCP 和单关节峰值速度为 9.64 mm/s、3.46°/s。编码器重建的水平、向下、向上网格位移上界为 33.53、72.36、12.56 mm。回位 TCP 误差为 0.008 mm，最大单关节误差为 0.003°，达到容差后新鲜编码器连续满足条件 316 ms。此轮只回位一次，原起点现已更新为最新 HOLD。 [现场回位核验](../reports/teleop_long_diagnosis_20261207_211846/l3_deadline_direct_recovery_live/recovery_verified.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_research_plant.py "$work/l3_l4_paced_supervised_live" --axis-response \
  --output reports/长程实测关节响应.json
python scripts/quest_research_recovery.py "$work/l3_encoder_headroom_fast_live" \
  --output reports/L3独立回位计划
python scripts/quest_research_batch.py run reports/L3独立回位计划 --output reports/L3独立回位预演
```

### 右臂 R1、R3 的完整诊断时钟

保留原始 1:1 相对位姿，将前面已经查过整臂空间的 R1 和 R3 拟合路径按 50 mm/s、20°/s 重新计时。R1 动作段 50.08 s，原始相位的平移／转角 RMSE 为 3.39 mm／1.57°。R3 为 43.56 s、0.89 mm／0.62°。R1 和 R3 的虚拟往返分别覆盖 6,062 和 4,846 个点。右臂当前许可半径为 100 mm，这两份诊断批次分别用 210 和 175 mm 作离线走廊检查，因此保留为只读计划。 [R1 计划](../reports/teleop_long_diagnosis_20261207_211846/r1_whole_50mms_diagnostic/qualification.json) · [R1 往返仿真](../reports/teleop_long_diagnosis_20261207_211846/r1_whole_50mms_virtual/result.json) · [R3 计划](../reports/teleop_long_diagnosis_20261207_211846/r3_whole_50mms_diagnostic/qualification.json) · [R3 往返仿真](../reports/teleop_long_diagnosis_20261207_211846/r3_whole_50mms_virtual/result.json)

R4 另按向上 305 mm、TCP 半径 285 mm 作离线空间假设，保留向下 100 mm 与水平 200 mm。42.30 s 动作段的平移／转角 RMSE 为 3.52 mm／1.09°，整臂模型上界为水平 186.13 mm、向下 86.13 mm、向上 279.13 mm。虚拟往返核对 5,316 点。所需向上空间比当前登记值多 79.13 mm，且仍需要更大的 TCP 半径。 [R4 空间和时钟](../reports/teleop_long_diagnosis_20261207_211846/r4_whole_50mms_expanded_up_diagnostic/qualification.json) · [R4 往返仿真](../reports/teleop_long_diagnosis_20261207_211846/r4_whole_50mms_expanded_up_virtual/result.json)

### L3、L4 新版全程复测

回位后对 L3 和 L4 的新版计划走同一份零运动预演，再按本批现场确认由左臂依次执行 L3 和 L4，右臂 `can0` 保持。L3 用较低的规划速度给 J6 跟踪和主机提交留出余量，计划 J6 峰值由上一候选的 18.38°/s 降至 13.51°/s。L4 调整接手姿态以增加净空余量。两轮使用各自原录制的 1:1 相对输入，并沿受检的路径回位。两轮共提交 7,280 个点，零超期、动作段零次超过 40 ms 的提交间隔。下表将本批与首次全程实机测量比较。 [新版真机批次](../reports/teleop_long_diagnosis_20261207_211846/l3_l4_encoder_headroom_protected_live/result.json) · [前后指标](../reports/teleop_long_diagnosis_20261207_211846/l3_l4_encoder_headroom_protected_live/full_before_after_summary.json) · [原录制时间轴误差图](../reports/teleop_long_diagnosis_20261207_211846/l3_l4_encoder_headroom_protected_live/common_quest_phase.png) · [回放与提交节拍](../reports/teleop_long_diagnosis_20261207_211846/l3_l4_encoder_headroom_protected_live_plots/can1.png)

| 实测指标 | L3 首轮 → 新版 | L4 首轮 → 新版 |
| --- | ---: | ---: |
| 对 Quest 位姿的 TCP 平移 RMSE | 7.74 → 1.51 mm | 3.39 → 1.78 mm |
| 对 Quest 位姿的 TCP 转角 RMSE | 9.88 → 0.98° | 2.75 → 0.70° |
| 编码器 TCP 线跃度 p95 | −25.9% | −9.3% |
| 编码器 TCP 角跃度 p95 | −20.7% | −0.9% |
| 编码器单关节跃度 p95 | −24.4% | −8.1% |
| 下发目标到编码器的平移／转角滞后 | 20／80 → 20／20 ms | 20／40 → 20／20 ms |
| 动作段最长提交间隔 | 25.18 → 29.32 ms | 24.85 → 29.10 ms |
| 终点驻留最大 TCP 余移 | 0.101 → 0.101 mm | 0.043 → 0.274 mm |
| 终点确认用时 | 308 → 315 ms | 317 → 317 ms |
| 新版回位误差（TCP／最大单关节） | 0.120 mm／0.009° | 0.229 mm／0.017° |

测量继续采用 50 Hz 时间对齐、平移及关节线性插值、旋转 SLERP 和七点三阶 Savitzky–Golay 导数。时间滞后的估算分辨率为 20 ms。L3 的动作段时长由 23.40 s 增到 34.94 s，L4 由 21.98 s 增到 23.92 s。按实际提交间隔核算，新版两条的最高指令 TCP 速度为 48.05 和 48.92 mm/s，最高单关节速度为 19.52 和 19.53°/s。编码器测得的整臂位移经模型重建后，水平／向下／向上上界分别为 L3 的 171.35／72.53／92.34 mm，以及 L4 的 131.12／60.86／158.23 mm，均低于本批软件停止阈值。新版各有一轮完整实机证据，L4 的终点余移和两条的提交间隔仍有优化空间。 [原始测量和单位](../reports/teleop_long_diagnosis_20261207_211846/l3_l4_encoder_headroom_protected_live/metrics.json) · [新版整臂扫掠](../reports/teleop_long_diagnosis_20261207_211846/l3_l4_encoder_headroom_protected_live/encoder_mesh_sweep.json) · [匹配零运动节拍](../reports/teleop_long_diagnosis_20261207_211846/l3_l4_encoder_headroom_protected_readonly/deadline_budget.json)

L4 的原始驻留记录中，首次终点反馈距末目标 0.209 mm。约 271 ms 后出现本次原始反馈的最大驻留位移，此时变动最大的关节是 J3，变化 0.035°，J6 的变化为 0.004°。L3 在同一速度门槛下另做两档 J6 关节一阶差分代价对照。权重由 0.010 提到 0.030 m/rad 后，计划 TCP 线跃度 p95 由 458 降至 299 mm/s³，时长由 34.94 增到 38.50 s，计划跟踪 RMSE 由 1.26 mm／0.75° 增至 1.30 mm／0.78°。权重 0.070 的候选在 37.12 s 时的 RMSE 为 1.53 mm／0.89°。两档仍在离线对照阶段。 [驻留编码器诊断](../reports/teleop_long_diagnosis_20261207_211846/l3_l4_encoder_headroom_protected_live/terminal_dwell_comparison.json) · [0.030 权重计划](../reports/teleop_long_diagnosis_20261207_211846/l3_j6_motion_weight_03_qualified/qualification.json) · [0.070 权重计划](../reports/teleop_long_diagnosis_20261207_211846/l3_j6_motion_weight_07_qualified/qualification.json)

### L1 完整动作的扫掠余量与预演节拍

重新拟合 L1 接手姿态与整段关节路径，原录制的相对位姿仍为 1:1 参考。整臂水平上界由 198.60 mm 收进到 188.48 mm，向下和向上分别为 88.07 和 71.48 mm。计划的平移／转角 RMSE 为 2.23 mm／0.29°，动作段 55.42 s。L1 首轮零运动复核完成 3,292 个前向点，回程在第 1,154 点因预演节拍超期而终止。该点直到 tick 后 29.05 ms 才读到编码器，几何检查在 29.97 ms 就绪，预演上一点的记账时间受日志空窗影响，致使速度释放时刻被计到 43.41 ms。预演模式现在用完成检查时的单调时钟作为模拟提交时间，日志写入仍计入后续 tick 的耗时。实机模式继续使用 SDK 返回时间。 [L1 新路径资格](../reports/teleop_long_diagnosis_20261207_211846/l1_encoder_guard_pacing_qualification/qualification.json) · [首次预演停点](../reports/teleop_long_diagnosis_20261207_211846/l1_encoder_guard_pacing_readonly/01_01_can1/events.jsonl)

修正后 L1 零运动重测完整覆盖 6,584 个往返点，最窄前向准备余量为 25.00 ms。获得现场确认后，真机运行在第 1,921 个前向目标处触发 40 ms 截期联锁，未进入回程。该组四个 CAN 帧都在 6.88 ms 之内写入返回，SDK 最终到 79.64 ms 才返回，其中末帧返回后的长空窗为 72.76 ms。编码器重建的整臂水平／向下／向上上界为 188.48／52.11／71.68 mm，低于 195／95／195 mm 停止阈值。截期停机后的独立回位在原起点和故障 HOLD 两端验证走廊，计划 TCP 峰值为 7.53 mm/s，2,236 点通过零运动验证。 [匹配零运动结果](../reports/teleop_long_diagnosis_20261207_211846/l1_encoder_guard_pacing_readonly_retry/result.json) · [实机截期记录](../reports/teleop_long_diagnosis_20261207_211846/l1_encoder_guard_pacing_live/deadline_trace.json) · [回位范围](../reports/teleop_long_diagnosis_20261207_211846/l1_deadline_direct_recovery_plan/qualification.json) · [回位零运动](../reports/teleop_long_diagnosis_20261207_211846/l1_deadline_direct_recovery_readonly/result.json)

有限回放现在按原时间戳把审计事件送入文件写入队列。CAN 发送线程保留事件序列化和入队，后台线程写入日志文件。积压或写入异常会在下一组命令前触发停止。40 ms 截期继续以同一时钟在 SDK 返回时检查。回位零运动预演已用新版审计代码完整走完。 [新版零运动审计清单](../reports/teleop_long_diagnosis_20261207_211846/l1_deadline_direct_recovery_readonly/01_01_can1/manifest.json)

两臂的被动编码器复核均读到完整反馈，左臂与故障 HOLD 的最大单关节差为 0.003°。获授权后，左臂完成 2,236 个单程回位点，零提交超期，编码器持续约 310 ms 满足原起点容差。末端误差为 0.039 mm，最大单关节误差为 0.003°。回位的最高实际下发 TCP 速度为 9.76 mm/s，SDK 最长返回用时 3.13 ms。 [故障保持只读复核](../reports/teleop_long_diagnosis_20261207_211846/l1_current_fault_hold_passive_recheck.json) · [真实回位验证](../reports/teleop_long_diagnosis_20261207_211846/l1_deadline_direct_recovery_live/recovery_verified.json)

用 L1 实机停止前的 16 组目标和实际的 `CommandGuard` 进行离线回放。在 4 组末帧的模拟写入处各注入 72.76 ms 的等待。同步写入的 SDK 最长用时为 72.99 ms，4 组超过 40 ms；后台写入最长为 0.16 ms，16 组中均在 40 ms 内完成。两组输出的 64 帧载荷及顺序完全一致。这次注入验证软件写入延迟的隔离，主机线程调度空窗和搬运负载仍由真实回放验收。 [离线回放源码](../reports/teleop_long_diagnosis_20261207_211846/audit_stall_offline_validation.py) · [前后时序数据](../reports/teleop_long_diagnosis_20261207_211846/audit_stall_offline_validation.json)

### L2、R2 的转腕权重对照

从已有合格路径热启动，关节行程、TCP 走廊、网格净空和 1:1 位移参考保持原有约束。默认转角残差权重为 0.14 m/rad。改为 0.07 后，L2 的计划拟合平移／转角 RMSE 由 22.88 mm／29.18° 变为 5.83 mm／31.40°，R2 由 20.05 mm／19.94° 变为 8.75 mm／22.36°。0.28 的候选角度误差较低，但在独立检查触发整臂净空上限。L2、R2 的全姿态跟踪仍受腕部约束。较精确的宽腕部离线拟合中，两条的 J5 总行程均为 120°。在一个 30° 双向关节走廊内，即使移动中心，单关节总行程仍只有 60°。 [L2 平移权重](../reports/teleop_long_diagnosis_20261207_211846/l2_position_emphasis/results.json) · [L2 转角权重](../reports/teleop_long_diagnosis_20261207_211846/l2_rotation_emphasis/results.json) · [R2 平移权重](../reports/teleop_long_diagnosis_20261207_211846/r2_position_emphasis/results.json) · [R2 转角权重](../reports/teleop_long_diagnosis_20261207_211846/r2_rotation_emphasis/results.json)

0.07 的候选按 TCP 40 mm/s 规划，硬限为 50 mm/s。L2 和 R2 的动作段分别为 36.90 s、64.82 s，均已通过整段虚拟往返。L2 的平移峰值误差从约 52.70 mm 降到 13.48 mm，R2 从约 33.81 mm 降到 20.34 mm。L2 的转角峰值约 78.89°，R2 约 49.41°，仍需要改善腕部跟踪。 [L2 重定时](../reports/teleop_long_diagnosis_20261207_211846/l2_position_emphasis_pacing_qualification/qualification.json) · [L2 仿真](../reports/teleop_long_diagnosis_20261207_211846/l2_position_emphasis_virtual/result.json) · [R2 重定时](../reports/teleop_long_diagnosis_20261207_211846/r2_position_emphasis_pacing_qualification/qualification.json) · [R2 仿真](../reports/teleop_long_diagnosis_20261207_211846/r2_position_emphasis_virtual/result.json)

完整重定时的宽腕部诊断保持 J1–J4 在 29.5° 内，原录制的 1:1 参考保持原幅。L2 的动作段为 60.62 s，平移／转角 RMSE 为 1.41 mm／2.45°，需要 J5 和 J7 各约 60° 的起点偏移。R2 动作段为 64.80 s，RMSE 为 5.03 mm／1.47°，需要 J5 约 60°、J6 约 49.81°、J7 约 48.20°。两条进场和完整动作的模型整臂水平扫掠上界均约 186.15 mm。`--diagnostic-joint-range` 仅写出诊断和绘图数据，现有实机 30° 关节限制保持原样。 [L2 完整诊断](../reports/teleop_long_diagnosis_20261207_211846/l2_wrist_range_complete_timing_diagnostic/qualification.json) · [R2 完整诊断](../reports/teleop_long_diagnosis_20261207_211846/r2_wrist_range_complete_timing_diagnostic/qualification.json) · [原录制相位误差图](../reports/teleop_long_diagnosis_20261207_211846/l2_r2_wrist_corridor_timing_comparison.png)

### 右臂单批工作范围确认

右臂交互遥操沿用已登记的 100 mm TCP 半径。`prepare-qualified --propose-workspace` 可把诊断路径变成独立的零运动预演批次。只有同一计划的完整零运动预演、现场看护与净空确认齐全，才可用 `--workspace-confirmation` 运行该批次。确认记录绑定批次摘要、各路径摘要、输出目录、轮数、软件扫掠停止阈值和速度限额，程序在执行前复核。实际工作范围只在本次研究进程内生效。R1 和 R3 的提案分别为 210 和 175 mm TCP 半径，方向扫掠停止阈值均为水平 195 mm、向下 95 mm、向上 195 mm。至当前离线结果，R1 的动作段为 63.30 s，R3 为 52.14 s，完整计划的平移拟合 RMSE 分别为 3.39 和 0.89 mm。 [R1 软件资格](../reports/teleop_long_diagnosis_20261207_211846/r1_proposed_workspace_pacing_qualification/qualification.json) · [R3 软件资格](../reports/teleop_long_diagnosis_20261207_211846/r3_proposed_workspace_pacing_qualification/qualification.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_research_batch.py prepare-qualified "$work/r3_proposed_workspace_pacing_qualification" \
  --propose-workspace --output reports/R3单批范围
python scripts/quest_research_batch.py run reports/R3单批范围 --output reports/R3零运动往返
```

L1 回位后，后台审计版本依次完成 R3 和 L1 的预演。R3 核对 5,704 个往返点，L1 核对 6,584 个往返点，两个批次的运动提交计数均为零。R3 的诊断半径由现场确认绑定到该批次的路径摘要和输出目录。左臂仍处于故障 HOLD 时生成的 R3 只读副本保留独立的净空校核，当时模型双臂最小间隙下界为 140.76 mm；获准左臂回位后结束了该只读副本。 [R3 正式几何预演](../reports/teleop_long_diagnosis_20261207_211846/r3_proposed_workspace_queued_readonly/result.json) · [L1 后台审计预演](../reports/teleop_long_diagnosis_20261207_211846/l1_encoder_guard_pacing_queued_readonly/result.json) · [故障 HOLD 时的只读间隙](../reports/teleop_long_diagnosis_20261207_211846/r3_left_fault_hold_readonly_batch/peer_check.json)

### R3、L1 后台审计的全程实机复测

现场另行确认后，先执行右臂 R3，以本轮确认的 175 mm TCP 半径，并用编码器核对回位，再执行左臂 L1。每轮的另一臂保持。两轮共有 12,288 个真机提交点，零超期，动作段零次超过 40 ms 的提交间隔。两轮的速度和整臂扫掠均通过范围复核。表中的 1:1 目标误差在计划的录制相位上与编码器回放对齐，回放已重新计时。 [两轮验证摘要](../reports/teleop_long_diagnosis_20261207_211846/r3_l1_queued_both_motion_verified.json) · [R3 实机同轴图](../reports/teleop_long_diagnosis_20261207_211846/r3_proposed_workspace_queued_live_plots/can0.png) · [L1 实机同轴图](../reports/teleop_long_diagnosis_20261207_211846/l1_encoder_guard_pacing_queued_live_plots/can1.png)

| 实测量 | R3 | L1 |
| --- | ---: | ---: |
| 录制动作／新版动作段时长 | 3.60／52.14 s | 2.23／55.42 s |
| 相对原 1:1 参考平移／转角 RMSE | 1.31 mm／0.81° | 2.09 mm／0.31° |
| 下发目标到编码器的平移／转角滞后 | 20／20 ms | 20／20 ms |
| 动作段最长提交间隔 | 29.95 ms | 31.65 ms |
| 终点 300 ms 驻留最大 TCP 余移 | 0.031 mm | 0.057 mm |
| 回位误差（TCP／最大单关节） | 0.051 mm／0.015° | 0.144 mm／0.013° |
| 整臂水平／向下／向上扫掠上界 | 186.34／86.36／174.07 mm | 188.72／88.55／71.71 mm |

L1 沿用上次停批时的同一份目标路径，文件摘要及起始 HOLD 校验一致。旧审计方式的动作段最长提交间隔为 92.04 ms，记录包含停批的最后一组。新版整段最长间隔为 31.65 ms，SDK 最长用时为 7.92 ms，相对旧轮停批的 73.76 ms 缩短。真机结果验证了本批完整轨迹上的行为，横跨不同录制、不同速度和自由手持遥操的调度表现还需复验。 [L1 首次超期时间轴](../reports/teleop_long_diagnosis_20261207_211846/l1_encoder_guard_pacing_live/deadline_trace.json) · [新版详细实测和滤波](../reports/teleop_long_diagnosis_20261207_211846/l1_encoder_guard_pacing_queued_live/metrics.json)

R1 的 210 mm 单批候选完成 7,384 点零运动往返，最窄的前向提交准备余量为 31.23 ms。该轮使用后台审计及相同的速度、方向扫掠停止阈值和静止对臂编码器检查。 [R1 匹配零运动预演](../reports/teleop_long_diagnosis_20261207_211846/r1_proposed_workspace_queued_readonly/result.json) · [R1 截期余量](../reports/teleop_long_diagnosis_20261207_211846/r1_proposed_workspace_queued_readonly/deadline_budget.json)

### R1 单批全程实机与回位

现场确认后，右臂按匹配的零运动预演运行一次，左臂保持。7,384 次目标提交耗时 223.16 s，零超期。前向最长提交间隔 31.81 ms，没有超过 40 ms 的间隔。编码器连续满足回位容差 315 ms，最终 TCP 与最大单关节误差为 0.130 mm／0.019°。本轮右臂 TCP 半径为 210 mm，方向扫掠停止阈值为水平 195 mm、向下 95 mm、向上 195 mm。由编码器和 CAD 网格重建的三个方向上界为 187.05、86.27、82.59 mm。按实际提交间隔算出的前向指令峰值为 TCP 48.59 mm/s、单关节 12.63°/s，限额为 50 mm/s、20°/s。 [实机结果与逐点日志](../reports/teleop_long_diagnosis_20261207_211846/r1_proposed_workspace_queued_live/result.json) · [编码器重建与实际指令速度](../reports/teleop_long_diagnosis_20261207_211846/r1_proposed_workspace_queued_live/encoder_mesh_sweep.json) · [整轮回放与提交间隔](../reports/teleop_long_diagnosis_20261207_211846/r1_proposed_workspace_queued_live_plots/can0.png)

原录制动作是 2.55 s，按限制重定时后的动作段 63.30 s。按原 1:1 参考相位计算，实测 TCP 平移／转角 RMSE 为 3.41 mm／1.52°。目标提交到编码器响应的平移与转角滞后均为 20 ms，估计分辨率为 20 ms。终点驻留最大 TCP 余移 0.064 mm，稳定确认用时 313 ms。前向 50 Hz 对齐数据使用七点三阶 Savitzky–Golay 求导，TCP 线跃度、TCP 角跃度与关节向量跃度的 p95 分别为 12,362.53 mm/s³、27.72 rad/s³、40.43 rad/s³。 [R1 原始相位同轴图](../reports/teleop_long_diagnosis_20261207_211846/r1_original_phase_encoder.png) · [R3、L1 原始相位同轴图](../reports/teleop_long_diagnosis_20261207_211846/r3_l1_original_phase_encoder.png) · [R1 指标与滤波方法](../reports/teleop_long_diagnosis_20261207_211846/r1_proposed_workspace_queued_live/phase_aligned_metrics.json)

R1 最大平移误差对应原 Quest 约 0.545 s，编码器为 15.80 mm，离线计划在同一处已达 15.78 mm。当时计划 J7 距原 HOLD 29.50°，J1 距原 HOLD 28.56°。该点的计划 TCP 半径为 191.00 mm，模型水平扫掠为 186.24 mm。这个峰值的首要优化对象是逆解路径。 [R1 计划](../reports/teleop_long_diagnosis_20261207_211846/r1_proposed_workspace_pacing_qualification/qualification.json) · [峰值同轴图](../reports/teleop_long_diagnosis_20261207_211846/r1_original_phase_encoder.png)

沿用 R1 原录制及 1:1 目标，以平移残差的米数为基准，把逆解中的转角权重从 0.14 调到 0.10 和 0.07 m/rad。两组按 TCP 40 mm/s 规划，按同一个 50 mm/s、20°/s 硬限和已实测的跃度基准做整段时间资格。0.10 在转角跟踪、跃度和时长之间更均衡。它的模型整臂水平、向下、向上范围分别为 186.25、86.07、93.82 mm。 [权重 0.10](../reports/teleop_long_diagnosis_20261207_211846/r1_peak_position_weight_010_qualification/qualification.json) · [权重 0.07](../reports/teleop_long_diagnosis_20261207_211846/r1_peak_position_weight_007_qualification/qualification.json)

| R1 计划 | 原相位平移 RMSE／峰值 mm | 原相位转角 RMSE | TCP 线跃度 p95 mm/s³ | 动作时长 s |
| --- | ---: | ---: | ---: | ---: |
| 已实测计划，0.14 m/rad | 3.39／15.78 | 1.57° | 64.06 | 63.30 |
| 0.10 m/rad | 1.35／6.56 | 0.89° | 30.36 | 70.16 |
| 0.07 m/rad | 1.21／5.94 | 1.18° | 41.68 | 70.74 |

两条新路径分别通过 8,296、8,306 点完整虚拟往返。把首轮实测的关节误差按原相位转移，两条新路径在前向和回位都未触及扫掠停止阈值。固定首轮 63.30 s 的相位时钟，只换成 0.10 的关节路径，离线 TCP 线跃度 p95 从 64.06 降至 40.34 mm/s³。只换成 70.16 s 时钟、保留旧路径时为 52.53 mm/s³。换路径和时钟后为 30.36 mm/s³。这个交叉比较使用 50 Hz 同一求导方式，较快的交叉方案还需完整资格和实机复验。 [0.10 虚拟往返](../reports/teleop_long_diagnosis_20261207_211846/r1_peak_position_weight_010_virtual/result.json) · [0.07 虚拟往返](../reports/teleop_long_diagnosis_20261207_211846/r1_peak_position_weight_007_virtual/result.json) · [误差和提交耗时转移](../reports/teleop_long_diagnosis_20261207_211846/r1_peak_position_feedback_stress.json) · [路径与时钟交叉对照](../reports/teleop_long_diagnosis_20261207_211846/r1_route_and_clock_factorial.json)

0.10 的路径完成 8,296 点零运动预演，前向最小提交准备余量 30.69 ms。经现场确认后实机完成同样数量的提交，零超期，编码器确认回位。编码器和 CAD 网格重建的水平、向下、向上扫掠上界为 186.44、86.09、94.01 mm。实际前向提交按 TCP 峰值 48.40 mm/s、单关节峰值 8.67°/s 保持在确认限额内。 [新版零运动预演](../reports/teleop_long_diagnosis_20261207_211846/r1_peak_position_weight_010_readonly/result.json) · [新版实机批次](../reports/teleop_long_diagnosis_20261207_211846/r1_peak_position_weight_010_live/result.json) · [编码器扫掠](../reports/teleop_long_diagnosis_20261207_211846/r1_peak_position_weight_010_live/encoder_mesh_sweep.json)

| R1 两轮实测 | 首轮 | 新版 |
| --- | ---: | ---: |
| 同一 228 个原始相位的平移 RMSE／峰值 | 3.51／15.71 mm | 1.59／6.47 mm |
| 同一原始相位的转角 RMSE | 1.58° | 0.90° |
| 编码器线／角／关节跃度 p95 变化 | 基准 | −1.1%／−3.5%／−3.1% |
| 提交到编码器的平移／转角滞后 | 20／20 ms | 20／20 ms |
| 前向最长提交间隔 | 31.81 ms | 30.34 ms |
| 终点驻留最大余移／稳定确认时间 | 0.064 mm／313 ms | 0.021 mm／308 ms |
| 回位 TCP／最大单关节误差 | 0.130 mm／0.019° | 0.117 mm／0.013° |
| 计划动作段／实机整轮时长 | 63.30／223.16 s | 70.16／250.64 s |

两版各一轮，动作段都没有超过 40 ms 的提交间隔。跃度按各自实机时钟的 50 Hz 编码器样本和同一七点三阶滤波对比。图中 RMSE 是各轮 50 Hz 对齐误差，表中的误差用共同覆盖的原始 Quest 采样相位。 [新旧实机原相位同轴图](../reports/teleop_long_diagnosis_20261207_211846/r1_measured_original_phase_ab.png) · [配对指标](../reports/teleop_long_diagnosis_20261207_211846/r1_measured_before_after.json) · [新版编码器与提交间隔](../reports/teleop_long_diagnosis_20261207_211846/r1_peak_position_weight_010_live_plots/can0.png)

### 用实测提交耗时筛选更快回放时钟

在 L1、R3 已实测的路径上，仅改变规划 TCP 速度，仍用 50 mm/s、20°/s 硬限及同一 1:1 参考。用实际前向每点的几何就绪和放行后提交耗时配对序列，在八种循环偏移下加入候选的实际速度门限，按 20 ms 时钟检查 40 ms 截期。下表也列出每个候选在离线计划时钟上的 TCP 线跃度 p95。压力投影固定时钟，保留实测耗时的先后关系，结果用于筛选新路径。 [L1 耗时投影](../reports/teleop_long_diagnosis_20261207_211846/l1_queue_clock_recorded_cost_stress.json) · [R3 耗时投影](../reports/teleop_long_diagnosis_20261207_211846/r3_queue_clock_recorded_cost_stress.json)

| 轨迹 | 规划 TCP mm/s | 动作时长 s | 计划线跃度 p95 mm/s³ | 八种偏移最坏前向超期点数 |
| --- | ---: | ---: | ---: | ---: |
| L1 已实测 | 40 | 55.42 | 67.31 | 0 |
| L1 离线候选 | 45 | 58.94 | 56.19 | 0 |
| L1 离线候选 | 50 | 53.86 | 35.11 | 866 |
| R3 已实测 | 40 | 52.14 | 124.12 | 0 |
| R3 离线候选 | 45 | 53.76 | 108.82 | 0 |
| R3 离线候选 | 50 | 52.46 | 109.01 | 0 |

L1 的 50 mm/s 规划只缩短 1.56 s，最近两个出点之间为速度门限预留的时间单点最多 19.42 ms，给 20 ms 计划周期留下的提交余量过小。它在八种偏移下均有积压。R3 的 50 mm/s 候选在配对序列下均通过，持续施加实测最大耗时的压力对照仍积压，动作时长也增加了 0.32 s。L1、R3 继续用已实测的 40 mm/s 规划。 [L1 候选时钟](../reports/teleop_long_diagnosis_20261207_211846/l1_queue_clock_50/qualification.json) · [R3 候选时钟](../reports/teleop_long_diagnosis_20261207_211846/r3_queue_clock_50/qualification.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_swept_motion.py "$work/l1_encoder_guard_pacing_queued_live" \
  --feedback-stress "$work/l1_encoder_guard_pacing_qualification" \
  "$work/l1_encoder_guard_pacing_qualification" "$work/l1_queue_clock_45" "$work/l1_queue_clock_50" \
  --with-pacing --output reports/L1节拍压力复现.json
python scripts/quest_research_metrics.py "$work/r1_proposed_workspace_queued_live" \
  --full-path-qualification "$work/r1_proposed_workspace_pacing_qualification" \
  --output reports/R1原相位实测.json
MPLBACKEND=Agg /home/generic/miniconda3/bin/python scripts/quest_clearance_timeline_plot.py \
  "$work/r1_proposed_workspace_pacing_qualification" --physical-metrics reports/R1原相位实测.json \
  --output reports/R1编码器原相位图.png
```

### L2、R2 当前关节限制下的平移优先预演

平移优先方案的 L2、R2 分别完成 4,606 和 7,124 点只读往返，运动提交均为零。最窄的前向提交准备余量分别为 30.23 和 32.56 ms。按原录制相位计算的计划平移／转角 RMSE 为 L2 的 5.83 mm／31.40°、R2 的 8.75 mm／22.36°。腕部宽行程诊断里，仅取原动作段、去除进场后，L2 和 R2 的 J5 都跨约 120°。这两条已求得的路径即使重新选择关节走廊中心，J5 也至少需要 ±60°，超过当前的 ±30°。L2 的 J6 也至少需要 ±37.82°。当前走廊内的完整姿态还需要寻找另一组逆解路径。 [L2 零运动预演](../reports/teleop_long_diagnosis_20261207_211846/l2_position_emphasis_queued_readonly/result.json) · [R2 零运动预演](../reports/teleop_long_diagnosis_20261207_211846/r2_position_emphasis_queued_readonly/result.json) · [L2 宽腕路径](../reports/teleop_long_diagnosis_20261207_211846/l2_joint_start_wrist_only_diagnostic/L2_01.json) · [R2 宽腕路径](../reports/teleop_long_diagnosis_20261207_211846/r2_joint_start_wrist_only_diagnostic/R2_01.json)

从已通过几何检查的平移优先路径重新求解，转角权重取 0.10，单独比较把 J5 一阶差分权重由 0.01 提到 0.06。L2 的姿态 RMSE 仍约 30.64°，平移 RMSE 升至约 11.8 mm。R2 的姿态 RMSE 约 21.25°，平移 RMSE 升到 13.35 mm。增加 J5 惩罚对两条的平移和转角 RMSE 影响都低于 0.02，先保留已预演的 0.07 候选。 [L2 常规 J5 权重](../reports/teleop_long_diagnosis_20261207_211846/l2_balance_010/results.json) · [L2 增加 J5 权重](../reports/teleop_long_diagnosis_20261207_211846/l2_balance_010_j5/results.json) · [R2 常规 J5 权重](../reports/teleop_long_diagnosis_20261207_211846/r2_balance_010/results.json) · [R2 增加 J5 权重](../reports/teleop_long_diagnosis_20261207_211846/r2_balance_010_j5/results.json)

在中间权重 0.085 下对每臂各用四个不同关节初值重试。L2 的平移／转角 RMSE 落在 8.53–8.93 mm／31.05–31.17°，R2 落在 10.98–11.02 mm／21.78–21.79°。这八组试验仍受同一关节边界约束。 [L2 四组初值](../reports/teleop_long_diagnosis_20261207_211846/l2_balance_0085_restarts/results.json) · [R2 四组初值](../reports/teleop_long_diagnosis_20261207_211846/r2_balance_0085_restarts/results.json)

进一步做了腕部 55° 和 58° 的离线边界比较，J1–J4 的拟合范围保持 29°。58° 两条均完成进场、动作重定时、全路径整臂扫掠和静止对臂检查。逐轴峰值显示下一版只需要针对实际超出 30° 的腕关节确定范围。此诊断未生成可操作实机的批次。 [L2 的 55° 拟合](../reports/teleop_long_diagnosis_20261207_211846/l2_wrist_55_reserved_offline/results.json) · [R2 的 55° 拟合](../reports/teleop_long_diagnosis_20261207_211846/r2_wrist_55_reserved_offline/results.json) · [L2 完整 58° 离线时钟](../reports/teleop_long_diagnosis_20261207_211846/l2_wrist_58_reserved_timing_offline/qualification.json) · [R2 完整 58° 离线时钟](../reports/teleop_long_diagnosis_20261207_211846/r2_wrist_58_reserved_timing_offline/qualification.json)

| 58° 腕部诊断 | 动作时长 | 平移／转角 RMSE | J5／J6／J7 最大偏移 | 整臂水平／向下／向上上界 |
| --- | ---: | ---: | ---: | ---: |
| L2 | 62.56 s | 1.77 mm／3.12° | 58.00°／37.67°／58.00° | 186.13／60.73／186.43 mm |
| R2 | 60.32 s | 7.95 mm／1.90° | 58.00°／44.32°／45.05° | 182.21／82.33／158.16 mm |

### R4 按新核实的向上净空准备全程

现场核实向上 305 mm、水平 200 mm、向下 100 mm 的整条往返净空后，使用与此次场地对应的单批范围。软件扫掠停止阈值为水平 195 mm、向下 95 mm、向上 300 mm，临时 TCP 半径 285 mm。按照 TCP 40 mm/s、单关节 16°/s 规划，给 50 mm/s、20°/s 的实际提交硬限保留余量。保持原录制的 1:1 目标，动作时长由原始 2.71 s 调整到 45.94 s。计划平移／转角 RMSE 为 3.52 mm／1.09°。整臂模型三个方向的扫掠上界为 186.13、86.13、279.13 mm。 [本批资格核验](../reports/teleop_long_diagnosis_20261207_211846/r4_site305_proposed_pacing_qualification/qualification.json)

用两段已实测的同侧 R1、R3 提交耗时作压力输入。R4 速度门限给出的最大相邻点最小间隔为 15.53 ms。两套耗时序列在八种偏移下的最窄前向提交余量分别为 26.50、26.12 ms。由于轨迹不同，这个对照只用于检查出点节拍。 [同侧提交耗时压力记录](../reports/teleop_long_diagnosis_20261207_211846/r4_cross_clip_commit_cost_stress.json) · [新版虚拟往返](../reports/teleop_long_diagnosis_20261207_211846/r4_site305_proposed_virtual/result.json)

同一受检批次通过 5,680 点零运动预演，最窄前向提交准备余量 31.21 ms。现场确认后，右臂一轮实机完成 5,680 次提交，整轮运动时长 171.73 s，零超期，前向提交间隔最长 29.69 ms。编码器重建的水平、向下、向上扫掠上界为 186.23、86.32、279.28 mm。实际指令前向 TCP 和单关节峰值分别为 48.98 mm/s、9.14°/s。回位误差为 0.128 mm／0.019°，连续验稳 315 ms。 [R4 零运动预演](../reports/teleop_long_diagnosis_20261207_211846/r4_site305_proposed_readonly/result.json) · [R4 实机全部提交和回位](../reports/teleop_long_diagnosis_20261207_211846/r4_site305_proposed_live/result.json) · [整臂编码器扫掠](../reports/teleop_long_diagnosis_20261207_211846/r4_site305_proposed_live/encoder_mesh_sweep.json)

R4 首轮实机相对原 1:1 参考的 TCP 平移／转角 RMSE 为 3.08 mm／0.94°，平移峰值 12.10 mm。下发到编码器的平移、转角滞后均为 20 ms。终点驻留最大余移 0.023 mm，稳定确认用时 308 ms。按 50 Hz、七点三阶 Savitzky–Golay 求导，TCP 线／角与关节向量跃度 p95 分别为 13,284.48 mm/s³、26.77 rad/s³、38.54 rad/s³。 [R4 原始 Quest 相位与实测同轴图](../reports/teleop_long_diagnosis_20261207_211846/r4_measured_original_phase.png) · [详细实测](../reports/teleop_long_diagnosis_20261207_211846/r4_site305_proposed_live/phase_aligned_metrics.json) · [完整回放及提交节拍](../reports/teleop_long_diagnosis_20261207_211846/r4_site305_proposed_live_plots/can0.png)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_research_batch.py simulate "$work/r4_site305_proposed_batch" \
  --output reports/R4离线复现
python scripts/quest_research_batch.py run "$work/r4_site305_proposed_batch" \
  --output reports/R4零运动复现
```

截至这轮，L1、L3、L4、R1、R3、R4 六条都有完整限速实机和编码器回位证据。L2、R2 已完成当前关节限制内的零运动往返，原录制的完整转腕仍待验证。自由手持和原始速度仍需要单独的实机证据。 [原八条采样与分段索引](../reports/teleop_long_diagnosis_20261207_211846/eight_inferred_trajectories.json) · [原始采集](../data/quest_20261207_211846_5phza_7_/session.json)

### L2、R2 单批逐轴范围

用 `--diagnostic-joint-range --propose-wrist-stop-deg` 导出完整进场、动作和原路回位的逐轴资格。它只接受 L2 的 `can1` 路径或 R2 的 `can0` 路径，使用绑定的起始 HOLD、固定对臂编码器姿态和整臂扫掠停止阈值。J1–J4 继续使用 30°，J5–J7 应用各自相对起点的停止阈值。路径点、最新编码器和插值段仍通过硬件角限位、自碰撞、速度和编码器领先量检查。原来的标量关节范围仍用于其他回放。 [L2 逐轴资格](../reports/teleop_long_diagnosis_20261207_211846/l2_axis_scoped_qualification/qualification.json) · [R2 逐轴资格](../reports/teleop_long_diagnosis_20261207_211846/r2_axis_scoped_qualification/qualification.json)

| 逐轴批次 | J5／J6／J7 偏移停止阈值 | 计划平移／转角 RMS | 动作段时长 | 整臂水平／向下／向上模型上界 |
| --- | ---: | ---: | ---: | ---: |
| L2 `can1` | 60°／40°／60° | 1.77 mm／3.12° | 62.56 s | 186.13／60.73／186.43 mm |
| R2 `can0` | 60°／46°／47° | 7.95 mm／1.90° | 60.32 s | 182.21／82.33／158.16 mm |

两条的 TCP 及单关节硬速度上限为 50 mm/s 和 20°/s，方向停止阈值为水平 195 mm、向下 95 mm、向上 195 mm。左臂和右臂仍使用各自登记的 TCP 半径 300 mm 和 100 mm。离线前后向分别核对 L2 的 3,845 和 R2 的 3,520 个点。相同原始手势相位的对照图使用统一的误差纵轴。 [L2 离线对照图](../reports/teleop_long_diagnosis_20261207_211846/l2_axis_scope_original_phase_comparison.png) · [R2 离线对照图](../reports/teleop_long_diagnosis_20261207_211846/r2_axis_scope_original_phase_comparison.png)

`prepare-qualified` 把每条资格单独复制成一个批次。读取当前板卡编码器做预演时使用下面的命令。实机运行需要同一批次和程序版本的成功零运动结果，并由现场确认绑定同一份路径、逐轴限额、往返净空、看护和停机条件。 [L2 虚拟往返](../reports/teleop_long_diagnosis_20261207_211846/l2_axis_scoped_virtual/result.json) · [R2 虚拟往返](../reports/teleop_long_diagnosis_20261207_211846/r2_axis_scoped_virtual/result.json)

两臂依次在当前 HOLD 上完成逐轴零运动往返。L2 核对 7,690 点，R2 核对 7,040 点，两轮均记录零运动帧，双臂原 HOLD 记录保持有效。前向最窄提交准备余量分别为 31.96 ms 和 28.51 ms，同侧之前实机测得的最长提交尾段分别为 8.75 ms 和 9.09 ms。 [L2 零运动与日志](../reports/teleop_long_diagnosis_20261207_211846/l2_axis_scoped_readonly/result.json) · [L2 截期余量](../reports/teleop_long_diagnosis_20261207_211846/l2_axis_scoped_readonly/deadline_budget.json) · [R2 零运动与日志](../reports/teleop_long_diagnosis_20261207_211846/r2_axis_scoped_readonly/result.json) · [R2 截期余量](../reports/teleop_long_diagnosis_20261207_211846/r2_axis_scoped_readonly/deadline_budget.json)

R2 逐轴计划在原录制约 0.679 s 的平移峰值为 19.93 mm。该相位目标到原 HOLD 的 TCP 半径为 117.24 mm，拟合路径为 97.31 mm，处在 100 mm 半径的拟合留量附近。保持逐轴规划余量，另用 120 mm 和 125 mm 做离线拟合同样的 1:1 目标，最优试次的平移 RMS 分别为 3.65 mm 和 2.91 mm，转角 RMS 分别为 1.43° 和 1.38°。125 mm 最优试次的平移峰值为 9.14 mm，模型整臂水平／向下／向上位移约为 182.60／82.88／174.88 mm。现有已预演的 R2 逐轴批次仍对应 100 mm。 [120 mm 离线拟合](../reports/teleop_long_diagnosis_20261207_211846/r2_radius_120_axis_reserved_offline/results.json) · [125 mm 离线拟合](../reports/teleop_long_diagnosis_20261207_211846/r2_radius_125_axis_reserved_offline/results.json)

现场确认后，L2 以同一逐轴批次完成首次全程实机，右臂保持。全程 7,690 次提交耗时 232.37 s，零超期，前向最长间隔 31.10 ms。由实测编码器重建的整臂水平／向下／向上扫掠上界为 186.29／60.90／186.58 mm。实测 J5／J6／J7 最大偏移为 58.009°／37.672°／58.005°，J1–J4 中离各自限额最近的是 J3，仍有 0.979°。按相邻实际提交间隔计算，前向最大指令速度为 TCP 28.24 mm/s、单关节 19.41°/s。回位 TCP／最大单关节误差为 0.123 mm／0.011°，连续验稳 310 ms。 [L2 实机结果](../reports/teleop_long_diagnosis_20261207_211846/l2_axis_scoped_live/result.json) · [逐轴余量和回位](../reports/teleop_long_diagnosis_20261207_211846/l2_axis_scoped_live/axis_guard_and_return.json) · [L2 整臂编码器扫掠](../reports/teleop_long_diagnosis_20261207_211846/l2_axis_scoped_live/encoder_mesh_sweep.json)

L2 对原 1:1 参考的实测平移／转角 RMS 为 1.90 mm／3.46°，平移峰值为 5.92 mm。提交到编码器的平移与转角估计滞后均为 20 ms，终点余移 0.067 mm。按 50 Hz、七点三阶 Savitzky–Golay 求导，编码器 TCP 线／角与关节向量跃度 p95 为 10,971.54 mm/s³、38.60 rad/s³ 和 58.24 rad/s³。旧 30° 版在同轴图中显示离线计划误差，新版叠加实际编码器。L2 完成后，八条录制中已有七条完成全程限速实机往返。 [L2 实测与旧计划同轴图](../reports/teleop_long_diagnosis_20261207_211846/l2_axis_scope_measured_original_phase.png) · [L2 详细指标](../reports/teleop_long_diagnosis_20261207_211846/l2_axis_scoped_live/phase_aligned_metrics.json)

### R2 逐轴范围与 125 mm 半径的离线比较

R2 的 125 mm 方案沿用逐轴限额。用各轴自己的范围同时约束三次关节样条和时钟筛选后，以已预演的 100 mm 版为跃度门槛得到 68.06 s 候选。与 100 mm 的 60.32 s 计划相比，平移 RMS／峰值由 7.95／19.93 mm 降到 2.91／9.10 mm，转角 RMS 从 1.90° 降到 1.38°。计划 TCP 线跃度 p95 由 77.88 降到 45.92 mm/s³，计划角跃度和最大单关节跃度 p95 分别由 38.35 和 32.94 降到 24.82 和 17.39 °/s³。模型整臂水平／向下／向上上界为 182.22／82.18／174.29 mm。 [100 mm 预演计划](../reports/teleop_long_diagnosis_20261207_211846/r2_axis_scoped_qualification/qualification.json) · [125 mm 同跃度门槛的离线结果](../reports/teleop_long_diagnosis_20261207_211846/r2_radius125_same_jerk_axis_timing_diagnostic/qualification.json)

R2 的组合资格用 `--diagnostic-radius --diagnostic-joint-range --propose-wrist-stop-deg 60 46 47` 导出，`prepare-qualified --propose-workspace` 核对报告与路径中的半径和逐轴限额。该半径只在完全匹配的现场确认所授权的单批实机中生效。原登记半径继续用于交互遥操。

固定 60.32 s 的原相位时钟，只换成 125 mm 路径，计划 TCP 线跃度 p95 为 66.33 mm/s³。只把旧路径换到 68.06 s 时钟时为 56.73 mm/s³。路径和时钟一起更换时为 45.92 mm/s³。交叉组合用于离线定位两项因素，相同节拍的较快组合还需要独立资格核验。 [R2 路径与时钟交叉对照](../reports/teleop_long_diagnosis_20261207_211846/r2_route_and_clock_factorial.json)

把八条原始 1:1 平移参考逐段累加，在 50 mm/s 下精确通过所有采样点的平移时间下界为 8.01–32.01 s，原录制动作时长为 2.23–3.60 s。对已选的 L2、R2 关节路径，同时计入单关节 20°/s 后，动作段的理想速度下界分别为 25.30 和 25.18 s，其中腕部关节主导大部分时间约束，J5 主导的区间最多。该下界用于区分控制链延迟与保留相同路径产生的回放时长。 [八条原幅与选定路径的速度下界](../reports/teleop_long_diagnosis_20261207_211846/eight_full_size_speed_floor_50mms.json)

125 mm 独立批次通过 7,776 点虚拟往返与同样点数的零运动预演，零运动前向最窄提交准备余量 30.90 ms。现场确认后，右臂完成一轮 7,776 次实机提交，用时 235.03 s，左臂保持。编码器重建的整臂水平／向下／向上位移上界为 182.34／82.49／174.53 mm，实测 J5／J6／J7 最大偏移为 58.001°／44.495°／43.862°。按实际提交间隔计算，前向 TCP、单关节峰值分别为 46.52 mm/s、19.64°/s。回位 TCP／最大单关节误差为 0.086 mm／0.015°，连续验稳 305 ms。 [R2 零运动](../reports/teleop_long_diagnosis_20261207_211846/r2_axis125_scoped_readonly/result.json) · [R2 截期余量](../reports/teleop_long_diagnosis_20261207_211846/r2_axis125_scoped_readonly/deadline_budget.json) · [R2 实机及回位](../reports/teleop_long_diagnosis_20261207_211846/r2_axis125_scoped_live/result.json) · [R2 逐轴余量](../reports/teleop_long_diagnosis_20261207_211846/r2_axis125_scoped_live/axis_guard_and_return.json) · [编码器扫掠](../reports/teleop_long_diagnosis_20261207_211846/r2_axis125_scoped_live/encoder_mesh_sweep.json)

R2 对原 1:1 参考的实测平移／转角 RMS 为 2.74 mm／1.46°，平移峰值为 9.61 mm。下发到反馈的平移和转角估计滞后均为 20 ms，终点驻留最大余移 0.004 mm。前向最长提交间隔 33.39 ms，完整往返零超期。50 Hz、七点三阶 Savitzky–Golay 下的 TCP 线／角与关节向量跃度 p95 分别为 13,078.33 mm/s³、44.36 rad/s³、68.84 rad/s³。 [R2 实测与 100 mm 计划同轴图](../reports/teleop_long_diagnosis_20261207_211846/r2_axis125_measured_original_phase.png) · [R2 详细指标](../reports/teleop_long_diagnosis_20261207_211846/r2_axis125_scoped_live/phase_aligned_metrics.json) · [R2 整轮时间轴](../reports/teleop_long_diagnosis_20261207_211846/r2_axis125_scoped_live_plots/can0.png)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_research_batch.py prepare-qualified "$work/r2_axis125_scoped_qualification" \
  --propose-workspace --output reports/R2逐轴半径125批次
python scripts/quest_research_batch.py run reports/R2逐轴半径125批次 --output reports/R2逐轴半径125零运动
```

### 八条全程限速实机汇总

每条采用最后一次已核对回位的完整实机。八条共 49,010 次真机目标提交，零超期，前向零次超过 40 ms 的提交间隔。全部在各自的工作范围和速度限制下完成，双臂最后由编码器核对为起点 HOLD。平移／转角误差按每轮排定的 1:1 Quest 相位和主机 50 Hz 时间轴对齐。下发到反馈的平移／转角滞后八条均为 20／20 ms，估计分辨率为 20 ms。 [八条回放、统计与原始日志索引](../reports/teleop_long_diagnosis_20261207_211846/eight_rate_limited_physical_acceptance.json)

| 轨迹 | 原录制／计划动作段 | 实测平移／转角 RMS | 最长前向提交间隔 | 终点驻留余移 | 回位 TCP／最大单关节误差 |
| --- | ---: | ---: | ---: | ---: | ---: |
| L1 | 2.23／55.42 s | 2.09 mm／0.31° | 31.65 ms | 0.057 mm | 0.144 mm／0.013° |
| L2 | 2.39／62.56 s | 1.90 mm／3.46° | 31.10 ms | 0.067 mm | 0.123 mm／0.011° |
| L3 | 3.59／34.94 s | 1.51 mm／0.98° | 29.33 ms | 0.101 mm | 0.120 mm／0.009° |
| L4 | 2.72／23.92 s | 1.78 mm／0.70° | 29.10 ms | 0.274 mm | 0.229 mm／0.017° |
| R1 | 2.55／70.16 s | 1.51 mm／0.88° | 30.34 ms | 0.021 mm | 0.117 mm／0.013° |
| R2 | 2.47／68.06 s | 2.74 mm／1.46° | 33.39 ms | 0.004 mm | 0.086 mm／0.015° |
| R3 | 3.60／52.14 s | 1.31 mm／0.81° | 29.95 ms | 0.031 mm | 0.051 mm／0.015° |
| R4 | 2.71／45.94 s | 3.08 mm／0.94° | 29.69 ms | 0.023 mm | 0.128 mm／0.019° |

这些实测量覆盖重新计时后的单臂回放。实时手持动作、原速输入下的跟踪和同时驱动双臂的体验仍需各自的实机验证。

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_research_batch.py prepare-qualified "$work/l2_axis_scoped_qualification" \
  --output reports/L2逐轴批次
python scripts/quest_research_batch.py run reports/L2逐轴批次 --output reports/L2逐轴零运动
python scripts/quest_research_batch.py prepare-qualified "$work/r2_axis_scoped_qualification" \
  --output reports/R2逐轴批次
python scripts/quest_research_batch.py run reports/R2逐轴批次 --output reports/R2逐轴零运动
```

### 双臂并发的 CPU 分配与后台审计

用两段原速双手持键窗口交替运行两版预演，保持 50 Hz 控制、每臂三次 IK、0.01° 前导余量和同一批 Quest 序号，读取两臂实时编码器。CPU 试验将两臂分别分配到物理 P 核 4、6 和 12、14，逐进程验证 CPU 掩码。审计试验沿用默认调度，把已序列化的日志交给有序队列，文件由后台写入，日志时序和序号在入队前确定。 [CPU 配对记录](../reports/teleop_long_diagnosis_20261207_211846/dual_worker_affinity_readonly/comparison.json) · [独立 USB 录制复测](../reports/teleop_long_diagnosis_20261207_211846/dual_worker_affinity_holdout/comparison.json) · [后台审计配对记录](../reports/teleop_long_diagnosis_20261207_211846/dual_queued_audit_readonly/comparison.json)

| 对照 | 完整配对 | 窗口内候选间隔 >40 ms | 最长候选间隔 | 收帧到候选 p95 配对差，左／右 | 同帧出点时差 p95 的中位数 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 分核，原八条所在窗口 | 6 | 11 → 8 | 143.24 → 67.77 ms | −0.33／−0.79 ms | 9.62 → 9.91 ms |
| 分核，独立 USB 录制 | 4 | 2 → 2 | 68.25 → 72.98 ms | −0.12／+1.55 ms | 6.73 → 8.46 ms |
| 后台审计，原八条所在窗口 | 4 | 7 → 6 | 47.34 → 49.92 ms | +0.55／−0.10 ms | 8.12 → 9.65 ms |
| 后台审计，独立 USB 录制 | 6 | 1 → 0 | 43.05 → 36.65 ms | +0.84／+1.32 ms | 11.85 → 8.05 ms |

143.24 ms 的间隔与右臂逐行写调用重叠 94.87 ms，也与控制线程等审计锁重叠 91.56 ms。墙钟区间互相重叠，也可能包含线程被切走的时间。后台审计把每轮锁等待 p95 的中位数由约 0.15 ms 降到 0.005 ms。后台审计最慢间隔中的右臂规划重叠 25.66 ms。 [分核对照图](../reports/teleop_long_diagnosis_20261207_211846/dual_worker_affinity_plots/host_pause.png) · [后台审计整窗对照图](../reports/teleop_long_diagnosis_20261207_211846/dual_queued_audit_plots/host_pause.png) · [后台审计独立录制对照图](../reports/teleop_long_diagnosis_20261207_211846/dual_queued_audit_holdout_plots/host_pause.png) · [后台审计阶段分布](../reports/teleop_long_diagnosis_20261207_211846/dual_queued_audit_stage_review.json) · [后台审计独立录制复测](../reports/teleop_long_diagnosis_20261207_211846/dual_queued_audit_holdout/comparison.json)

按原八条的标注范围重新统计，后台审计的 16 对全部覆盖。超过 40 ms 的候选间隔从两次降到零次，最长从 47.34 降到 38.20 ms。以共同 Quest 序号比较，候选相对 1:1 映射目标的平移／转角 RMSE 的逐段中位数由 156.47 mm／25.22° 变为 165.26 mm／24.28°。此处编码器静止，数值反映该模式下的候选目标和可达性约束。候选跃度沿原单调时钟在 50 Hz 以七点三阶 Savitzky–Golay 估计，跨重锚或超过 40 ms 的间隔先分段。TCP 线跃度 p95 的逐段中位数由 145,101 降到 143,154 mm/s³，关节向量跃度由 692.67 增到 702.90 rad/s³。交互入口继续使用默认调度与逐行审计。 [八条候选误差、跃度和节拍](../reports/teleop_long_diagnosis_20261207_211846/dual_queued_audit_eight_clips.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_raw_preview.py "$work/reader_event_replay_source" \
  --bimanual-window 1091030:1092073 --bimanual-window 1092194:1094749 \
  --pre-roll-s 2 --compare worker-affinity --worker-cpus can1:4,6 --worker-cpus can0:12,14 \
  --repeats 3 --output reports/双臂分核预演
python scripts/quest_raw_preview.py "$work/reader_event_replay_source" \
  --bimanual-window 1091030:1092073 --bimanual-window 1092194:1094749 \
  --pre-roll-s 2 --compare queued-audit --repeats 2 --output reports/双臂后台审计预演
python scripts/quest_raw_preview.py data/quest_20261207_072533_3vie1wad \
  --bimanual-window 446661:446953 --bimanual-window 459909:460197 \
  --pre-roll-s 2 --compare queued-audit --repeats 3 --output reports/独立录制后台审计预演
python scripts/quest_host_pause_report.py reports/双臂后台审计预演 \
  --output reports/双臂后台审计阶段.json
python scripts/quest_cadence_report.py reports/双臂后台审计预演 "$work/eight_inferred_trajectories.json" \
  --variants line-audit queued-audit --output reports/双臂后台审计八条.json
```

四个批次的 80 份工作进程清单都记录零运动输出。独立录制复测结束时，两臂各七轴的编码器读数与各自回位 HOLD 记录相差最多 0.003°。

### 同一时刻双手动作的小范围筛选与预演

从原始同步帧中取两段两手同时持键且追踪有效的窗口。保留 1:1 位移，按共同 Quest 时钟重定时，从已复核的左右 HOLD 逐段模拟现有连续 IK。序号 1092229–1092249 在八倍时间尺度下得到 97 个 50 Hz 候选，动作段约 1.92 s。左／右 TCP 分别离起点最多 16.62／15.52 mm，计划线速度峰值均约 42.48 mm/s，平移 RMSE 为 0.69／0.96 mm。用双臂起始网格间隙扣除各自全部网格的最大位移，模型间隙下界为 248.41 mm。该筛选使用标定网格和锁定的起始姿态，双臂现场线缆、实时反馈、同启同停及回位仍需在双臂回放入口独立核验。 [原始帧筛选](../reports/teleop_long_diagnosis_20261207_211846/dual_original_overlap_pilot_windows.json) · [双臂模型扫掠和起点](../reports/teleop_long_diagnosis_20261207_211846/dual_original_overlap_pilot_geometry.json)

为核对现有双臂 Reader 的同步接手，另从这 21 帧生成 1.92 s 的约 90 Hz 零运动输入。头显和头显相对的握持位姿分别做线性平移与 SLERP 插值，并加入可核对的同时按下、静止和松键时刻。两个审计模式各做两轮，四个窗口均完整覆盖，零规划超期、零运动帧。最长候选间隔从 37.82 降到 31.12 ms，两个模式均无超过 40 ms 的间隔。两臂末次编码器与各自 HOLD 的最大偏差为 0.002°。这是重新定时的同步接手预演。 [派生帧的时钟和来源摘要](../reports/teleop_long_diagnosis_20261207_211846/dual_original_overlap_pilot_retimed90/smoothness_capture.json) · [双臂预演结果](../reports/teleop_long_diagnosis_20261207_211846/dual_original_overlap_pilot_zero_motion/result.json) · [候选间隔同轴图](../reports/teleop_long_diagnosis_20261207_211846/dual_original_overlap_pilot_plots/host_pause.png)

`quest_bimanual_pilot.py` 保留共同 Quest 时钟、源文件摘要、两臂各自的已验证 HOLD 和完整候选关节序列。最新 HOLD 版本在 50 Hz 时钟上有 117 个前向点（含 0.4 s 终点驻留）和 233 个共钟回程点。回程沿前向关节序列反向取样，用共同的五次时间曲线缓启动和结束，并逐步复检关节、TCP 限速与采样加速度。左／右前向平移 RMS 为 0.78／1.31 mm，峰值 TCP 速度均约 42.48 mm/s。模型按两条完整路径的网格位移分别扣减，得到允许任意时相的双臂网格间隙下界 247.27 mm。使用相同的归档 HOLD 重算，两臂往返目标逐项一致。 [共钟往返关节序列](../reports/teleop_long_diagnosis_20261207_211846/bimanual_pilot_shared_clock_verified.json) · [派生输入的常规双臂零运动复核](../reports/teleop_long_diagnosis_20261207_211846/bimanual_pilot_device_zero/comparison.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_bimanual_pilot.py data/quest_20261207_211846_5phza_7_ \
  --window 1092229 1092249 --scale 8 \
  --left-hold "$work/l2_axis_scoped_live/01_01_can1/manifest.json" \
  --right-hold "$work/reclock_R2_live/01_01_can0/manifest.json" \
  --output reports/双臂短程共钟资格.json
```

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_raw_preview.py "$work/dual_original_overlap_pilot_retimed90" \
  --bimanual-window 1000:1173 --pre-roll-s 2 --compare queued-audit --repeats 2 \
  --output reports/双臂同时接手预演
```

### 双臂共钟往返的只读核验

`quest_bimanual_preview.py` 校验录制摘要、当前 HOLD、安装标定、路径端点和两臂网格间隙。只读连接使用归档 HOLD 记录的固件解析配置，CAN 过滤器仅接收反馈。两臂各自连续通过 0.30 s 起点核对后，根据同一主机单调时钟每 20 ms 调度。每个时点先读两侧反馈，逐步校核双方目标，再重读驱动、夹爪和编码器反馈。两侧均通过且用时小于 40 ms 时写一条成对候选日志。任一侧异常停止整轮，初末均核对机械臂停在各自 HOLD。实际运动闭环的反馈前导、双臂 CAN 提交和运动回位仍需另行验收。

第二段采用 Quest 序号 1094629–1094664。保持 1:1 空间映射并使用八倍时间尺度。50 Hz 路径有 181 个前向点和 361 个回程点。左／右计划 TCP 半径为 21.20／8.01 mm，速度峰值为 35.60／12.75 mm/s，平移 RMS 为 0.40／0.12 mm。两臂计划扫掠之间的模型间隙下界为 251.64 mm。 [第二段共钟关节计划](../reports/teleop_long_diagnosis_20261207_211846/bimanual_pilot_independent_overlap.json)

| 原录制 Quest 序号 | 轮数与共钟时点 | 共钟 tick 到双方就绪 p95 | 最长就绪间隔 | 两侧编码器样本时差 p95 |
| --- | ---: | --- | --- | --- |
| 1092229–1092249 | 4 × 349 | 15.04 → 5.22 ms | 35.92 → 24.43 ms | 3.51 → 3.48 ms |
| 1094629–1094664 | 4 × 541 | 14.79 → 5.20 ms | 37.79 → 24.54 ms | 3.48 → 3.55 ms |

每段按完整网格、相邻证明、相邻证明、完整网格的顺序各检查两轮。p95 取每种配置两轮各自 p95 的中位数。时差为来自 CAN 回报的最新关节数据时刻之差，包含本机读取时相。每段四轮候选关节序列的 SHA-256 相同。八轮共 3,560 个成对时点，CAN 发送记录为空，停在 HOLD 时单关节最大读数偏差为 0.008°。模型几何核验和固定编码器预演使用相同往返目标。 [第一段结果](../reports/teleop_long_diagnosis_20261207_211846/bimanual_shared_clock_can_final/result.json) · [第一段同轴图](../reports/teleop_long_diagnosis_20261207_211846/bimanual_shared_clock_plot/bimanual_preview.png) · [第二段结果](../reports/teleop_long_diagnosis_20261207_211846/bimanual_independent_overlap_can_final/result.json) · [第二段同轴图](../reports/teleop_long_diagnosis_20261207_211846/bimanual_independent_overlap_plot/bimanual_preview.png)

运行中以 `SIGINT` 测试共钟预演停止。349 个计划时点中保留了停止信号前就绪的 5 对，最后一对就绪到信号相隔 1.01 ms。信号后 9.13 ms 写入两臂共用的联锁记录。本机保留故障日志并结束批次。自动化测试分别注入一侧过期、编码器时间倒退、起点漂移、截期超时和人工停止，各故障时点都保持双臂候选成对记录。 [停止时间记录](../reports/teleop_long_diagnosis_20261207_211846/bimanual_shared_clock_stop_final/stop_probe.json) · [联锁记录](../reports/teleop_long_diagnosis_20261207_211846/bimanual_shared_clock_stop_final/motion_inhibited.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_bimanual_pilot.py data/quest_20261207_211846_5phza_7_ \
  --window 1094629 1094664 --scale 8 --output reports/双臂第二段共钟资格.json
python scripts/quest_bimanual_preview.py "$work/bimanual_pilot_shared_clock_verified.json" \
  --geometry compare --repeats 2 --output reports/双臂共钟往返零运动核验
```

在有 Matplotlib 的环境中可生成同轴图。

```bash
python scripts/quest_timing_report.py reports/双臂共钟往返零运动核验 \
  --bimanual-preview --output reports/双臂共钟往返时序图
```

### 实测反馈拟合后的双臂共钟仿真

`quest_bimanual_response.py` 使用 L1–L4、R1–R4 八条完整实机的 MOVE_J 提交时间和编码器时间。整条前向轨迹留一验证，每条录制权重相同。比较同一臂共用一组参数与每个关节单独拟合的延迟加一阶响应。左／右共用参数的留出关节 RMS 为 0.038°／0.085°，逐轴拟合为 0.042°／0.090°，所以两臂都采用每臂共用参数。全量前向拟合得到左／右延迟均为 20 ms，时间常数为 10／15 ms。随后用未参与拟合的八条原路回程核验，左臂单轮 RMS 为 0.014–0.022°，右臂为 0.019–0.023°。 [八条实机拟合及留出结果](../reports/teleop_long_diagnosis_20261207_211846/bimanual_physical_eight_validated_response_fit.json)

仿真使用上一节两段实际零运动留存的 50 Hz 共钟与两侧编码器可用时刻，并按两路串行提交估计完成时间。每臂的 SDK 时长取自八条实机的 49,010 次提交。常规模型用 p95 时长 1.317／1.186 ms，延迟灵敏度组用 p99 时长 1.820／1.619 ms 并各加 20 ms 驱动响应延迟。每个共钟候选释放前，两臂分别核对新鲜编码器、硬前导窗、关节与 TCP 路径、真实虚拟提交间隔和 40 ms 截期。转入回程前和回程后均核对两臂在端点内持续至少 0.30 s。这里的 SDK 完成、追踪、停手和回位均由模型计算，提交时长来自已完成的逐臂实机。

共用提交相位扫查保留每个关节目标及 1:1 映射，只允许候选在共钟 tick 后给定时间或更晚释放。5 ms 作为后续对照候选，两段在该相位的模拟提交间隔 p95 分别为 20.23／20.32 ms，基线分别为 21.85／22.10 ms。第一段最长间隔 24.43 → 23.52 ms，第二段 24.54 → 22.28 ms。常规模型中的 tick 到串行 SDK 完成 p95 约为 7.7 ms，两段加相位前后差均不超过 0.001 ms。采用 10 ms 可把最长间隔压至 20.00 ms，tick 到完成 p95 约为 12.50 ms。

5 ms 下，第一段左／右线跃度 p95 变化 +0.24%／−4.75%，第二段为 −6.41%／−5.06%。与调度关节目标相比的模拟 TCP 平移 RMS 增量，左／右分别为第一段 +0.019／+0.028 mm、第二段 +0.013／+0.005 mm。四个模拟停手尾移增量均在 0.001–0.031 mm。跃度使用 50 Hz、七点三阶 Savitzky–Golay，平移单位 mm/s³，关节和转腕单位 rad/s³。截掉滤波器两端各三点。图中左上点线表示采用 SDK p99 耗时并加 20 ms 驱动延迟的灵敏度组。 [相位扫查](../reports/teleop_long_diagnosis_20261207_211846/bimanual_moving_pacing_grid_extended.json) · [节拍、跃度与延迟图](../reports/teleop_long_diagnosis_20261207_211846/bimanual_moving_pacing_tradeoff.png)

相邻间隙证明版本的 64 个仿真对照共覆盖 28,480 对候选。最窄截期余量为 26.56 ms，前导占用峰值约为硬窗的 6.21%。在每轴全路径角度包络内为起点容差留出 0.25°，再以两侧相对 HOLD 的网格位移上界计算模型对臂间隙，两个片段得到 137.29／141.74 mm。该计算包含两臂任意相位和模型内的响应误差。实动净空、CAN 两路相继下发和运动中单侧故障后的共同停靠仍待现场核验。

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_bimanual_response.py fit "$work/eight_rate_limited_physical_acceptance.json" \
  --output reports/八条实机响应拟合.json
python scripts/quest_bimanual_response.py compare reports/八条实机响应拟合.json \
  "$work/bimanual_shared_clock_can_final" "$work/bimanual_independent_overlap_can_final" \
  --geometry certified --floor-ms 4 --floor-ms 5 --floor-ms 6 --floor-ms 7 \
  --floor-ms 8 --floor-ms 9 --floor-ms 10 --output reports/双臂运动响应仿真.json
```

### 双臂 SDK 提交与半组故障核验

`nero_pair_dispatch.py` 按一条 50 Hz 时钟推进两臂。出发前要求双臂在各自 HOLD 内连续稳定 0.30 s。它在第一组提交前校核两臂的目标和新鲜反馈，两组之间重新读两臂。用实机 SDK p99 时长为余下的帧组保留截期余量，发第一帧前再过时间和停止检查。每组限定为现有 `CommandGuard` 核验的四条普通 `MOVE_J` 关节目标帧。每组日志包括当时两侧编码器、尝试发送的帧、已经返回的帧以及 SDK 起止时间。回程前和最终回位都要求两臂同时落在端点误差容差内。

`quest_bimanual_sdk_trial.py` 在两套隔离的虚拟 CAN 中跑真实 NERO SDK，使用先前拟合的模型生成编码器回报。两段各做两次 0 ms、两次 5 ms，四轮次序为 A/B/B/A。共 3,560 对、28,480 条虚拟目标帧，两版每侧的有序目标载荷 SHA-256 相同。两段均完成自动回位核对。5 ms 分别让成对完成间隔 p95 的两轮中位数从 21.74／22.09 ms 降到 20.11／20.16 ms。这里的间隔使用原双臂零运动就绪时间和逐臂实机的 SDK 耗时分位数构造，物理 CAN 发送数为零。 [双臂虚拟 CAN 全批数据](../reports/teleop_long_diagnosis_20261207_211846/bimanual_virtual_sdk_dispatch_audited/result.json) · [故障同轴图](../reports/teleop_long_diagnosis_20261207_211846/bimanual_virtual_sdk_dispatch_audited/fault_timeline.png)

| 故障注入 | 停批时该时点已返回的目标帧（左／右） | 处置 |
| --- | ---: | --- |
| 剩余时间不足以提交两组 | 0／0 | 两臂此前已有目标，由新鲜编码器生成 HOLD |
| 左组后的右编码器过期 | 4／0 | 左臂发测量位姿 HOLD，右侧保留原控制状态 |
| 左组后的左臂驱动故障 | 4／0 | 右臂发测量位姿 HOLD，故障左侧交由驱动保护 |
| 左组后人工停止或 SDK 返回超期 | 4／0 | 停掉待发的右目标，双臂各发测量位姿 HOLD |
| 左组或右组传输中途失败 | 2／0 或 4／2 | 受影响的一路结果标为不确定，另一侧如果反馈正常则 HOLD |
| SDK 成功返回但右组缺末帧 | 4／3 | 右侧结果标为不确定，左侧发测量位姿 HOLD |
| 两组返回后收到停止信号 | 4／4 | 两组的完整帧记录保留，双臂 HOLD，后续时点停批 |

首个双臂实动候选为序号 1092229–1092249 的往返。名义左右 TCP 距起点最大 16.62／16.57 mm，速度峰值均约 42.48 mm/s。按前一节含起点容差的关节盒，模型整臂各方向位移的保守径向上界为左 71.67 mm、右 72.03 mm。在这个范围内仍需核实现场线缆和外部障碍、急停及实际两路 CAN 的反馈，单边写失败后的停靠以实际状态为准。 [候选计划](../reports/teleop_long_diagnosis_20261207_211846/bimanual_pilot_shared_clock_verified.json)

随后用当前两臂编码器复查同一个 349 点计划。物理 CAN 全程纯接收，两臂距各自 HOLD 的最大单关节读数差均为 0.006°。用这轮新采的就绪时钟重跑 SDK 虚拟 A/B，5 ms 版的完成间隔 p95 从 22.18 ms 降至 20.56 ms，最长间隔从 24.94 降至 21.91 ms。两轮均复核模型回位，九个故障场景再次通过。 [当前 HOLD 只读核验](../reports/teleop_long_diagnosis_20261207_211846/bimanual_dispatch_passive_recheck/result.json) · [复核时钟下的虚拟 SDK 对照](../reports/teleop_long_diagnosis_20261207_211846/bimanual_sdk_dispatch_current_hold/result.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_bimanual_sdk_trial.py "$work/bimanual_physical_eight_validated_response_fit.json" \
  "$work/bimanual_shared_clock_can_final" "$work/bimanual_independent_overlap_can_final" \
  --output reports/双臂SDK虚拟提交核验
```

### 双臂实机入口与本批范围核验

`quest_bimanual_live.py qualify` 同时锁定两路 CAN 的运动所有权，核对原始 Quest 摘要、两臂当前 HOLD、安装标定、已完成的虚拟故障试验和连接设备的固件及关节参数。四轮按 0／5／5／0 ms 顺序预演，每轮 349 对目标。除厂家只读参数查询外，预演期间使用纯接收反馈连接。所有轮都从新鲜编码器核对的双 HOLD 开始和结束。 [四轮匹配预演及范围摘要](../reports/teleop_long_diagnosis_20261207_211846/bimanual_first_live_qualification_bound/qualification.json) · [速度配置与故障的虚拟 SDK 复核](../reports/teleop_long_diagnosis_20261207_211846/bimanual_live_setup_virtual_bound/result.json)

`run` 绑定审核过的预演文件 SHA-256、实施代码、两臂 HOLD 归档、每轮相位和唯一输出目录。现场确认的范围包含双臂同时往返、两臂及线缆净空、空夹爪、有人持续看护和可立即触及的物理急停。首个短程范围每臂 TCP 半径上限 25 mm、转角 8°、TCP 速度 50 mm/s、单关节 20°/s，模型整臂扫掠保守半径左 71.7 mm、右 72.0 mm。实时逐轴限额取资格清单所列的更小关节盒，首批最大一轴 2.90°。

实机入口通过新鲜控制器状态确认两臂已经处于普通 CAN `MOVE_J` 的已使能 HOLD，随后每臂仅发一条保持原模式的限速设置，再下发目标。运行时保留独立 250 ms 进度看门狗、两路提交之间的驱动和编码器复查，以及 `quest_session.sh stop`。故障在已经尝试输出后会保留批次关停记录和仓库 STOP 标记。受影响的一路保留驱动保护，其他健康且反馈新鲜的臂按测量位姿 HOLD。全部授权轮次验证回位后才写入两臂新的 HOLD 记录。

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_bimanual_live.py qualify \
  --passive "$work/bimanual_dispatch_passive_recheck/result.json" \
  --virtual "$work/bimanual_live_setup_virtual_bound/result.json" \
  --fit "$work/bimanual_physical_eight_validated_response_fit.json" \
  --output reports/双臂匹配预演 --execute-output reports/已核实范围的双臂实机批次

# 仅在看护人明确确认本份资格文件中的完整往返范围、现场净空和急停后执行
python scripts/quest_bimanual_live.py run reports/双臂匹配预演/qualification.json \
  --site-clear --supervised --confirm-scope "现场已确认的资格文件_SHA256" \
  --output reports/已核实范围的双臂实机批次
```

批次后将每次定频目标、两路 SDK 返回及编码器读数对齐到主机单调时间。按归档的 1:1 Quest 路径和回放时钟计算跟踪误差，反馈以 50 Hz 对齐后用七点三阶 Savitzky–Golay 求导，跨超过 120 ms 的缺口分段。回放滞后包含计划提交和执行响应，计时起点是回放时钟或 SDK 返回。 [虚拟 CAN 同轴图](../reports/teleop_long_diagnosis_20261207_211846/bimanual_first_virtual_encoder_figures/paired_timing.png) · [逐臂误差、滞后和跃度](../reports/teleop_long_diagnosis_20261207_211846/bimanual_first_virtual_encoder_metrics/metrics.json)

同一段虚拟对照中，5 ms 相位将双臂提交间隔 p95 从 22.18 ms 降到 20.56 ms，最长间隔从 24.94 ms 降到 21.91 ms。共享时点到两组均返回的中位数从 6.43 ms 增到 7.50 ms，p95 均为 8.21 ms。模型左／右的计划相位平移 RMS 分别从 1.73／2.34 mm 到 1.75／2.36 mm。两轮均完整回位。该对照使用拟合的模型反馈，真机双臂的跟踪误差与顺滑度由实动批次复核。

```bash
source ./activate_quest.sh
python scripts/quest_bimanual_metrics.py reports/已核实范围的双臂实机批次 \
  --output reports/双臂实机同轴数据
env -u PYTHONPATH -u PYTHONHOME -u PYTHONNOUSERSITE -u LD_LIBRARY_PATH MPLBACKEND=Agg \
  /home/generic/miniconda3/bin/python scripts/quest_timing_report.py reports/双臂实机同轴数据 \
  --bimanual-motion --output reports/双臂实机同轴图
```

首次同步实机在 0 ms 相位完成 82 对目标。第 83 对在左组送帧之前因共同截期停批，两个目标组均为零帧。两臂各完整下发基于当时编码器的四帧 HOLD，其余三轮取消。前 82 对的双组完成间隔 p95 为 27.13 ms，最长 34.52 ms，两路 SDK 返回时间差 p95 为 4.58 ms。按回放参考计算，左／右 TCP 平移 RMS 为 1.26／1.52 mm，转角 RMS 为 0.263°／0.203°。这是已完成的前向部分。 [实际停批与原始逐帧记录](../reports/teleop_long_diagnosis_20261207_211846/bimanual_first_scoped_actual_ABBA/result.json) · [已完成部分的跟踪指标](../reports/teleop_long_diagnosis_20261207_211846/bimanual_first_actual_partial_metrics/metrics.json)

停止后纯接收核对两臂已稳在该次 HOLD，距原起点左 7.11 mm、右 4.40 mm。左右同步的低速单程方案以原 HOLD 为终点，保守整臂扫掠半径为 32.54／39.14 mm，模型对臂间隙下界为 209.31 mm。113 点通过匹配纯接收和虚拟 SDK 核对后，现场授权实际回位一次。两臂完成全部 113 对目标，软件 STOP 保留。回位后重新只读核对，TCP 距原起点左 0.021／右 0.015 mm，最大单关节偏差 0.002°／0.003°。由实际 SDK 提交时刻计算，回位的最高 TCP 速度左 9.26／右 6.51 mm/s，最高单关节速度左 1.17／右 1.54°/s。 [停止后纯接收](../reports/teleop_long_diagnosis_20261207_211846/bimanual_first_scoped_actual_ABBA/passive_feedback_after_stop.json) · [单程零运动](../reports/teleop_long_diagnosis_20261207_211846/bimanual_deadline_recovery_readonly_v2/qualification.json) · [实机回位与编码器复核](../reports/teleop_long_diagnosis_20261207_211846/bimanual_deadline_recovery_actual/return_verification.json)

故障时上一周期右组在 tick 后 38.02 ms 返回，本次右臂按实测目标位移需间隔至少 16.99 ms。旧调度让左臂也等待右臂的限速时刻，所以下一周期的共同发点最早为 35.00 ms。余下两路复核和提交预算不足，预检停批。用记录的阶段开销重放可复现第 83 对拒绝。原始位移及转腕映射仍为 1:1。对于回放时钟放慢 9–12 倍的计划，继续用共同放行时刻的 48 个时序对照均未完成。各臂按自身限速放行并共用原有的 40 ms 截期时，11 倍方案在 0／5 ms 和六种开销偏移组成的 12 个时序对照中均通过，最窄余量 14.97 ms。 [实测停批时序和对照](../reports/teleop_long_diagnosis_20261207_211846/bimanual_after_deadline_release_comparison.json)

独立单程入口在回位后仍保留原 STOP，并在运行中检查它的状态。新版资格文件绑定确认过的回位内容和唯一执行目录。只有在新鲜编码器和现场确认都匹配时才可运行。

```bash
source ./activate_quest.sh
python scripts/quest_bimanual_recovery.py prepare reports/已停双臂现场批次 \
  --output reports/双臂单程回位零运动 --execute-output reports/已确认的双臂单程回位
# 现场确认该份资格文件对应的单程范围和监督后执行
python scripts/quest_bimanual_recovery.py run reports/双臂单程回位零运动/qualification.json \
  --site-clear --supervised --confirm-scope "现场已确认的资格文件_SHA256" \
  --output reports/已确认的双臂单程回位
```

### 分臂放行的双臂实测

每臂按本侧上一组 SDK 返回时刻和 TCP、关节速度上限计算最早放行时刻。两臂仍共享 50 Hz 计划时钟和每点 40 ms 截期，提前为待发组各预留 6 ms。两组间复查两臂编码器新鲜度、驱动和停机联锁。缓存只复用完全相同编码器姿态的几何结果。

SDK 压测用两次零运动读数和六种实测阶段开销偏移。11 倍时钟的 0 ms 方案在第 131 对触发超期。12 倍时钟的 0 ms 方案完成两轮 493 点零运动往返、12 轮虚拟 SDK 往返及九类故障核验，虚拟往返最长双组返回间隔 34.67 ms。模型整臂扫掠保守半径左 71.65 mm、右 78.20 mm，模型臂间最小间隙下界 131.14 mm。本批仍限每臂 TCP 距起点 25 mm、转角 8°、TCP 50 mm/s、单关节 20°/s。 [11 倍压测](../reports/teleop_long_diagnosis_20261207_211846/bimanual_scale11_per_arm_stress_0ms/result.json) · [12 倍压测](../reports/teleop_long_diagnosis_20261207_211846/bimanual_scale12_per_arm_stress_0ms/result.json) · [匹配资格和净空](../reports/teleop_long_diagnosis_20261207_211846/bimanual_scale12_per_arm_scope_0ms/qualification.json)

现场确认后归档上次超期留下的 STOP，执行两轮 0 ms。两轮各完整发送 493 对目标，目标序列一致，均通过双臂回位，批次无新联锁。编码器间隔中位数 13.87–15.70 ms，p95 为 20.29–20.45 ms。每轮停手值测量往返转向前的驻留。反馈速度和跃度按 50 Hz 对齐后用七点三阶 Savitzky–Golay 求导。 [批次及回位日志](../reports/teleop_long_diagnosis_20261207_211846/bimanual_scale12_per_arm_actual_0ms/result.json) · [逐点时序](../reports/teleop_long_diagnosis_20261207_211846/bimanual_scale12_per_arm_actual_0ms/events.jsonl) · [跟踪、反馈与动力学](../reports/teleop_long_diagnosis_20261207_211846/bimanual_scale12_actual_0ms_verified_metrics/metrics.json) · [同轴图](../reports/teleop_long_diagnosis_20261207_211846/bimanual_scale12_actual_0ms_verified_figures/paired_timing.png)

| 双臂实测，左／右 | 第 1 轮 | 第 2 轮 |
|---|---:|---:|
| 成对提交间隔 p95／最长 | 25.02／28.90 ms | 24.36／31.11 ms |
| 成对提交截期最窄余量 | 23.88 ms | 25.05 ms |
| 超期／超过 40 ms 的停顿 | 0／0 | 0／0 |
| 按实际提交间隔计算的目标 TCP 速度峰值 | 44.75／48.09 mm/s | 35.16／44.96 mm/s |
| 按实际提交间隔计算的目标单关节速度峰值 | 4.81／5.73°/s | 3.74／5.42°/s |
| 编码器相对 1:1 回放参考的 TCP 平移 RMS | 0.99／1.12 mm | 0.95／1.05 mm |
| 编码器相对 1:1 回放参考的转角 RMS | 0.174／0.151° | 0.169／0.142° |
| 转向前驻留期间 TCP 最大位移 | 0.75／1.05 mm | 0.52／0.48 mm |
| 回位 TCP 差 | 0.043／0.015 mm | 0.012／0.013 mm |

两轮 SDK 返回到编码器响应均约 20 ms，按计划时钟起算均约 40 ms，估计粒度为 20 ms。试验保持位移和转腕 1:1，原 Quest 时钟放慢 12 倍。结果覆盖短程共钟回放的提交与反馈，整条原速实时双臂遥操还需验收。相位和时钟同时改动，因此不能从这两轮单独估计分臂放行的贡献。

在本节使用的匹配工件仍有效时，可用下列命令重建零运动资格及分析历史批次。资格将与当时两臂 HOLD 归档和唯一执行目录绑定，回位更新 HOLD 后要重做匹配预演和 SDK 证据。实动使用上一节的 `run` 命令和新资格，只在现场确认该范围后启动。

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_bimanual_live.py qualify --per-arm-release \
  --passive reports/本次双臂零运动/result.json --virtual reports/本次SDK核验/result.json \
  --fit "$work/bimanual_physical_eight_validated_response_fit.json" \
  --output reports/本次分臂放行资格 --execute-output reports/本次待确认实机批次
python scripts/quest_bimanual_metrics.py "$work/bimanual_scale12_per_arm_actual_0ms" \
  --output reports/分臂放行历史指标
```

### 缩短双臂回程前的重复驻留

在反馈确认回位的两臂 HOLD 上重建 12 倍参考计划。保留原 Quest 采样、1:1 映射、整个前向轨迹、转向前 0.40 s 驻留及其双臂反馈验稳。回程从同一关节目标开始，保留 0.12 s 相同目标作为余量，再按原顺序发送全部移动点。只省去两臂七轴同时完全相同的 60 对回程目标。前向长度 165 点，往返由 493 减到 433 点，计划时长由 9.84 减到 8.64 s。 [原计划](../reports/teleop_long_diagnosis_20261207_211846/bimanual_current_hold_scale12_reference.json) · [回程紧凑版](../reports/teleop_long_diagnosis_20261207_211846/bimanual_current_hold_scale12_compact_return.json) · [目标与参考实机反馈同轴图](../reports/teleop_long_diagnosis_20261207_211846/bimanual_compact_return_clock.png)

用上批两轮实测 SDK 日志重建全部 986 对提交时间，并对两组时钟各跑 12 个测得的时序偏移。两者均通过，最窄预检余量均为 17.35 ms，最长成对间隔均为 31.11 ms。把新版较早的回程时点投到上批反馈，在删去的驻留区间，观测 TCP 距回程起点最多 0.173 mm、最大单关节差 0.021°。该核对使用归档反馈。 [实测时序重放](../reports/teleop_long_diagnosis_20261207_211846/bimanual_compact_return_live_timing_replay.json) · [原两轮驻留反馈](../reports/teleop_long_diagnosis_20261207_211846/bimanual_compact_return_original_feedback.json)

参考及新版各通过两轮双臂纯接收核对。用更早的超期日志与这批纯接收数据做每版 12 轮虚拟 SDK 压测，全部通过回位，新版九类故障处置也通过。压测最长成对返回间隔为参考 30.83 ms、新版 29.15 ms，物理 CAN 运动帧为零。实机资格绑定当前两臂 HOLD、433 对目标和唯一输出路径。现有单臂长程及双臂短程实测结果另见之前各批次。 [参考零运动](../reports/teleop_long_diagnosis_20261207_211846/bimanual_current_hold_scale12_reference_readonly/result.json) · [新版零运动](../reports/teleop_long_diagnosis_20261207_211846/bimanual_current_hold_scale12_compact_readonly/result.json) · [SDK 压测](../reports/teleop_long_diagnosis_20261207_211846/bimanual_compact_return_matched_sdk_stress/result.json) · [新版实机范围](../reports/teleop_long_diagnosis_20261207_211846/bimanual_compact_return_qualified/qualification.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_bimanual_return_retime.py "$work/bimanual_current_hold_scale12_reference.json" \
  --output reports/回程紧凑候选.json
python scripts/quest_bimanual_deadline.py "$work/bimanual_scale12_per_arm_actual_0ms" \
  "$work/bimanual_current_hold_scale12_reference.json" reports/回程紧凑候选.json \
  --completed --output reports/回程时序重放.json
```

现场确认后，新版两轮各完成 433 对实机目标并通过回位，零超期、零次超过 40 ms 的间隔。用 SDK 两组返回时刻计算，实测往返从 9.837–9.839 s 缩到 8.638–8.642 s。以最后一个前向时点为零，用该点前最新编码器 TCP 为基准，达到 1 mm 回程位移的时间从 1.817–1.827 s 缩到 0.617–0.640 s。样本按编码器原时间戳取值。 [新版实机及回位](../reports/teleop_long_diagnosis_20261207_211846/bimanual_compact_return_actual/result.json) · [实机编码器同轴图](../reports/teleop_long_diagnosis_20261207_211846/bimanual_compact_return_physical_comparison.png)

| 双臂实测指标 | 参考两轮 | 紧凑两轮 |
|---|---:|---:|
| 相对 1:1 参考的平移 RMS | 0.95–1.12 mm | 0.98–1.18 mm |
| 相对 1:1 参考的转角 RMS | 0.142–0.174° | 0.154–0.174° |
| SDK 返回到编码器的估计滞后 | 20 ms | 20 ms |
| 成对提交间隔 p95／最长 | 24.36–25.02／31.11 ms | 25.57–25.98／29.79 ms |
| 实测成对截期最窄余量 | 23.88 ms | 21.64 ms |
| 转向前驻留内 TCP 最大位移 | 1.05 mm | 1.57 mm |
| 回位 TCP／单关节最大误差 | 0.043 mm／0.003° | 0.027 mm／0.005° |

转向前驻留使用相同的前向目标和验稳规则。所列驻留位移是各轮约 400 ms 窗口中相对第一份编码器样本的最大偏移。两批在不同时间执行，HOLD 按各次回位结果绑定，驻留位移和跟踪误差仍需更多匹配重复才能区分批次变化。 [参考实测指标](../reports/teleop_long_diagnosis_20261207_211846/bimanual_return_reference_physical_metrics/metrics.json) · [紧凑版实测指标](../reports/teleop_long_diagnosis_20261207_211846/bimanual_return_compact_physical_metrics/metrics.json)

同一套完成批次的时序回放也核查了 8–13 倍的既有计划。在 12 个偏移场景中，8–10 倍分别完成 6、8、11 个，11 倍全部完成但最窄入场余量为 9.88 ms。11 倍在此前超期日志的虚拟 SDK 压测仍有失败。本轮实机保留 12 倍动作时钟，只压缩回程驻留。 [动作时钟与实测时序扫查](../reports/teleop_long_diagnosis_20261207_211846/bimanual_completed_trace_clock_sweep.json)

另对同一段前向轨迹试验两臂共享的局部时钟。用两臂路径需求较大值重排时间，沿用 50 Hz、七轴连续插值，以及首末点和驻留。用 36／39／42 mm/s 的时钟参考速度、18°/s 逐轴参考速度、0.08／0.16／0.24 s 平滑窗口和 0.6／1.0 混合系数，共试 18 组。前向动作从 2.88 s 缩至 2.18–2.50 s，各通过 18 个实测开销偏移和计划走廊检查。左臂的三项计划跃度 p95 中增幅最大的一项增加 43%–89%，右臂增加 19%–45%，因此保留已实测的前向时钟。该结果继续使用七点三阶 Savitzky–Golay。 [前向局部时钟离线指标](../reports/teleop_long_diagnosis_20261207_211846/bimanual_local_outbound_clock_exploration.json) · [固定目标路径校验开销](../reports/teleop_long_diagnosis_20261207_211846/bimanual_static_waypoint_cpu_profile.json)

### 基于八条实机路径的局部重定时

从每条最后一次有效实机的资格及 Quest 相位取关节路径。保留进场、首末姿态和回位规则，从旧 50 Hz 时钟估计各段的速度、加速度和跃度需求。用局部最大值和高斯平滑构造时间比例，再按 50 Hz 重新采样。候选逐项复查相同速度余量、三项跃度的 p95 和峰值、相位跟踪误差、路径及限位。三项跃度分别为 TCP 线、基座坐标下 TCP 角、七轴中最大单关节跃度，使用七点三阶 Savitzky–Golay。跃度比较保留 0.1% 的统计容差。 [八条局部时钟对照](../reports/teleop_long_diagnosis_20261207_211846/reclock_accepted_v1/result.json) · [时长与终点相位图](../reports/teleop_long_diagnosis_20261207_211846/reclock_accepted_comparison.png)

L3 和 R4 的候选分别将动作段从 34.94、45.94 s 缩到 34.36、45.22 s，均通过完整往返仿真和原实机误差回灌。L1、L2、L4、R1、R3 在该轮沿用已经实测的时钟。R2 普通局部时钟将动作段从 68.06 s 缩到 63.44 s，接近终点的速度仍由原时钟决定。 [L3 反馈复核](../reports/teleop_long_diagnosis_20261207_211846/reclock_L3_screen/screen.json) · [R4 反馈复核](../reports/teleop_long_diagnosis_20261207_211846/reclock_R4_screen/screen.json)

R2 旧计划给最后 50 ms 原始输入分配了 12.85 s，期间 TCP 还移动约 3.84 mm。旧计划最后 3.06 s 的 MOVE_J 七轴字段完全相同，字段分辨率为 0.001°。新版对低速终段进一步重定时，并合并最后 80 个相同目标间隔，保留最终关节目标和原末帧相位。动作段降到 57.70 s，末 50 ms 原相位降到 6.04 s。计划平移／转角 RMSE 为 2.91 mm／1.38°，与 68.06 s 计划的相位误差差异小于 0.001 mm／0.001°。三项计划跃度 p95 分别为 45.42 mm/s³、21.98 °/s³、16.55 °/s³。终点驻留的编码器验稳仍使用现有联锁。 [终段对照](../reports/teleop_long_diagnosis_20261207_211846/reclock_accepted_terminal_coalesced/result.json)

R2 新版沿用原范围。在当前两臂 HOLD 上重查名义整臂扫掠，其水平／向下／向上上界为 182.22／82.18／174.29 mm。把旧实机的相位残差和实际提交耗时映射到新路径后，两段均通过扫掠、编码器领先量和八种耗时序列偏移检查，最窄预测提交余量为 22.51 ms。完整往返仿真核对了 6,740 点。 [R2 反馈及节拍复核](../reports/teleop_long_diagnosis_20261207_211846/reclock_R2_qualification/screen.json) · [虚拟往返](../reports/teleop_long_diagnosis_20261207_211846/reclock_R2_virtual/result.json)

R2 同批次 6,740 点零运动往返全部通过，最窄前向准备余量 30.81 ms。经现场确认，右臂完成一次全程实机，左臂保持。用编码器重建的整臂水平／向下／向上扫掠为 182.32／82.43／174.53 mm。按实际相邻提交时间计算，前向 TCP 速度峰值 37.39 mm/s、单关节速度峰值 19.46°/s。两轮分别为以下实测结果。 [零运动及截期余量](../reports/teleop_long_diagnosis_20261207_211846/reclock_R2_readonly/deadline_budget.json) · [实机批次和回位](../reports/teleop_long_diagnosis_20261207_211846/reclock_R2_live/result.json) · [编码器扫掠](../reports/teleop_long_diagnosis_20261207_211846/reclock_R2_live/encoder_mesh_sweep.json)

| R2 实测指标 | 旧时钟 | 终段紧凑版 |
| --- | ---: | ---: |
| 动作段的实际提交时间 | 68.72 s | 58.23 s |
| 原录制最后 50 ms 对应的实际提交时间 | 12.98 s | 6.10 s |
| 进场、动作和回程的提交时长 | 235.03 s | 203.67 s |
| 前向最长提交间隔 | 33.39 ms | 29.97 ms |
| 超期／超过 40 ms 的前向间隔 | 0／0 | 0／0 |
| 相对 1:1 参考的平移／转角 RMS | 2.74 mm／1.46° | 3.00 mm／1.65° |
| 下发到反馈的平移／转角滞后 | 20／20 ms | 20／20 ms |
| 终点驻留最大余移及稳定确认用时 | 0.004 mm／308 ms | 0.066 mm／318 ms |
| 回位 TCP／最大单关节误差 | 0.086 mm／0.015° | 0.102 mm／0.017° |

用双方均有覆盖的 221 个原 Quest 相位样本比较编码器跃度 p95。TCP 线跃度从 12,799 降到 12,706 mm/s³，关节向量跃度从 71.03 降到 67.90 rad/s³，TCP 角跃度从 41.87 升到 42.74 rad/s³。两次实测均用 50 Hz 对齐数据和七点三阶 Savitzky–Golay，长缺口分段处理。紧凑版用于短时回放对照，保留旧时钟作为跟踪精度基线。 [原始相位实测对照图](../reports/teleop_long_diagnosis_20261207_211846/reclock_R2_real_phase_comparison.png) · [对应相位的跃度与回位复核](../reports/teleop_long_diagnosis_20261207_211846/reclock_R2_live/paired_phase_clock_verification.json) · [新版实测原始统计](../reports/teleop_long_diagnosis_20261207_211846/reclock_R2_live/phase_aligned_metrics.json)

表中的 RMS 按回放时间取样。改用两轮共有的 222 个原 Quest 样本，每个原样本给同样权重，实测平移／转角 RMS 从 3.026 mm／1.672° 变为 3.062 mm／1.757°。另用 `--terminal-only` 保持进入录制末 50 ms 前的时钟，比较了 45 个候选。此组计划的三项跃度检验未达到原基线门槛，最低超限比例约为 10.3%，保留离线结果。 [等原相位权重的实测误差](../reports/teleop_long_diagnosis_20261207_211846/reclock_R2_live/common_quest_tracking.json) · [仅压缩末段对照](../reports/teleop_long_diagnosis_20261207_211846/reclock_R2_terminal_only_final/result.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_qualified_retime.py "$work/eight_full_size_speed_floor_50mms.json" \
  --clip R2 --compact-terminal --output reports/R2重定时离线
python scripts/quest_qualified_retime.py "$work/eight_rate_limited_physical_acceptance.json" \
  --screen-candidate reports/R2重定时离线/R2_candidate.json --output reports/R2重定时资格
python scripts/quest_research_batch.py prepare-qualified reports/R2重定时资格 \
  --propose-workspace --output reports/R2重定时批次
python scripts/quest_research_batch.py run reports/R2重定时批次 --output reports/R2重定时零运动
```

### 原速输入的任务空间加速对照

现行控制先求几何上可下发的七轴步长，再按各轴驱动加速度限制缩短步长。各轴缩短量不同，会改变本控制周期的 TCP 平移和转腕方向。本轮候选用同一时刻的雅可比，在原有加速度与目标方向形成的关节范围内重新分配各轴速度。松键和故障保持沿原流程。反向或目标到零时，新候选仍把上个方向的出量裁到当前目标的可用范围。原始位移映射仍为 1:1。

八条完整原速轨迹使用保存的 Quest 和主机到达时间，分别比较现版、0.025 和 0.075 正则权重。再用同一方法跑 16 个调参／留出动作以及独立采集的 12 个含持键停手动作。每组固定相同的起始编码器归档。长轨迹用以前移动会话拟合的延迟反馈模型，独立停手片段用短段实测拟合。控制栅格 50 Hz，跃度 p95 用七点三阶 Savitzky–Golay，TCP 线、TCP 角和关节向量的单位分别为 mm/s³、rad/s³ 和 rad/s³。延迟按速度相关性估算，分辨率 20 ms。 [完整原速对照](../reports/teleop_long_diagnosis_20261207_211846/task_ramp_full/ranking.json) · [16 个重复动作](../reports/teleop_long_diagnosis_20261207_211846/task_ramp_repeats/ranking.json) · [独立停手片段](../reports/teleop_long_diagnosis_20261207_211846/task_ramp_independent_stops/ranking.json)

| 候选和片段 | TCP 线跃度 p95 比值中位数 | TCP 角跃度 p95 比值中位数 | 关节跃度 p95 比值中位数 | 触发误差、滞后或停手门槛 |
| --- | ---: | ---: | ---: | ---: |
| 全量分配，完整八条 | 0.806 | 0.947 | 0.912 | 1／8 |
| 分配 25%，完整八条 | 0.932 | 1.007 | 0.986 | 1／8 |
| 分配 25%，同批 16 个重复动作 | 0.934 | 0.966 | 0.995 | 4／16 |
| 分配 25%，独立 12 个停手动作 | 0.840 | 0.910 | 0.943 | 1／12 |
| 平移和转角分别约束，完整八条 | 0.794 | 0.973 | 0.960 | 1／8 |

全量分配的 0.025 正则在八条完整记录上的平移 RMSE 变化中位数为 −6.97 mm，左臂 L2 增加 8.04 mm。把候选和现有出量按 25% 混合后，完整八条的平移 RMSE 变化中位数为 −3.36 mm，L3 的转角误差触发门槛。该混合在独立停手记录的六个留出动作中全部通过，调参动作中有一项终点转角超限。每周期分别约束平移和转角的线性化残差时，完整 L2 的平移 RMSE 仍增加 6.03 mm。留出结果支持继续使用生产入口的现行加速策略。 [八条加约束对照](../reports/teleop_long_diagnosis_20261207_211846/task_ramp_guarded_full/ranking.json) · [同批重复动作](../reports/teleop_long_diagnosis_20261207_211846/task_ramp_guarded_repeats/ranking.json) · [独立停手片段](../reports/teleop_long_diagnosis_20261207_211846/task_ramp_guarded_stops/ranking.json)

用真实编码器做双臂零运动对照。原录制的两个长窗口和独立 USB 录制的两个窗口各做两轮，交替运行现版和 25% 混合版，32 份进程清单均记录零运动帧。两版均覆盖各自的原始输入，混合版仅在预演 CLI 可选。独立复测结束时左／右编码器和各自现有回位 HOLD 最大差为 0.004°／0.002°。 [长窗口记录](../reports/teleop_long_diagnosis_20261207_211846/task_ramp_dual_readonly/comparison.json) · [独立录制](../reports/teleop_long_diagnosis_20261207_211846/task_ramp_dual_independent/comparison.json) · [L3 原速位姿同轴图](../reports/teleop_long_diagnosis_20261207_211846/task_ramp_guarded_full_plots/003_can1.png)

| 双臂零运动范围 | >40 ms 候选间隔数 | 最长候选间隔 | 收帧到候选 p95 配对差，左／右 | 候选超期 |
| --- | ---: | ---: | ---: | ---: |
| 八条所在的两个长窗口 | 3 → 3 | 44.21 → 59.13 ms | +0.03／−0.32 ms | 0 → 1 |
| 独立 USB 录制 | 0 → 0 | 36.46 → 36.59 ms | +0.18／−0.93 ms | 0 → 0 |

仅统计八条标注动作本身，两版的 16 次动作窗口均完整覆盖。超过 40 ms 的候选间隔由 3 次降到 0 次，最长由 44.12 ms 降至 39.70 ms。混合版的超期落在长窗口中标注动作以外的部分。 [八条逐段零运动核对](../reports/teleop_long_diagnosis_20261207_211846/task_ramp_dual_eight_clips.json)

长窗口中，逆解后至几何复检前的线程 CPU p95 中位数从左／右 0.059／0.068 ms 增至 0.514／0.453 ms。独立录制阶段增加量分别为 0.716／0.595 ms。长窗最大间隔与两侧规划及日志写入均有重叠。 [长窗口阶段分布](../reports/teleop_long_diagnosis_20261207_211846/task_ramp_dual_stages.json) · [独立录制阶段分布](../reports/teleop_long_diagnosis_20261207_211846/task_ramp_dual_independent_stages.json) · [最长间隔同轴图](../reports/teleop_long_diagnosis_20261207_211846/task_ramp_dual_stage_plots/host_pause.png)

唯一超期对应左臂 Quest 序号 1092750。该次规划墙钟为 19.18 ms，其中候选路径验证占线程 CPU 13.78 ms，逆解后的步长及加速处理占 0.14 ms。从最新编码器的几何复检开始到超期判定又过了 15.81 ms，最终耗用 42.10 ms，编码器领先量仍在范围内。 [超期周期事件](../reports/teleop_long_diagnosis_20261207_211846/task_ramp_dual_readonly/02_can1_1092194_task-ramp-25/events.jsonl)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/auto_research_teleop.py data/quest_20261207_211846_5phza_7_ \
  --clips "$work/eight_inferred_trajectories.json" --start-poses "$work/current_start_task_ramp.json" \
  --response-fit "$work/historical_long_response_fit.json" --candidate current \
  --candidate task-ramp-blend-25 --candidate task-ramp-separate-errors --output reports/原速加速离线对照
python scripts/quest_research_rank.py reports/原速加速离线对照 --output reports/原速加速离线对照/ranking.json
python scripts/quest_raw_preview.py "$work/reader_event_replay_source" \
  --bimanual-window 1091030:1092073 --bimanual-window 1092194:1094749 \
  --pre-roll-s 2 --compare task-ramp --repeats 2 --output reports/双臂加速零运动对照
python scripts/quest_raw_preview.py data/quest_20261207_072533_3vie1wad \
  --bimanual-window 446661:446953 --bimanual-window 459909:460197 \
  --pre-roll-s 2 --compare task-ramp --repeats 2 --output reports/独立双臂加速零运动对照
python scripts/quest_host_pause_report.py reports/双臂加速零运动对照 --output reports/双臂加速时序.json
```

### HOLD 附近复用逐对几何间隙

从两侧连杆到共同祖先的非共享关节计算网格点位移上界。每个关节的上界系数由关节轴到该网格最远点的保守半径给出。任意两次该关节角之差的绝对值乘以半径，可界定该关节带来的网格位移。对每个自碰撞对，只有当两侧位移上界之和小于 HOLD 处的测得间隙扣除 0.25 mm 数值余量时，才复用该处的几何结果。其他情况继续调用该碰撞对的精确检查。编码器和目标的角限位、步间路径采样、前导、松键和故障联锁继续采用原有判断。

第一轮在控制周期内刷新逐对距离时，八条原速离线回放的 1,117 个控制点与常规网格检查结果逐点相同。相邻连杆全范围证明的规划 p95 跨片段为 0.56–0.82 ms，周期内刷新距离为 1.48–3.55 ms。后续预演将逐对距离测量放在启动时的 HOLD 核对。预演两版共同使用已有相邻连杆全范围证明，每轮分别检查保留的各对。 [周期内距离刷新试验](../reports/teleop_long_diagnosis_20261207_211846/clearance_reuse_eight/identical_targets.json)

在两版都使用相邻连杆全范围证明的情况下，原录制长窗口与独立 USB 录制各有四对完整的双臂零运动结果。两组均无超过 40 ms 的候选间隔或候选超期。长窗口最长候选间隔由 37.07 降至 34.81 ms，收帧到候选 p95 的左／右配对差中位数为 +0.45／+0.41 ms。独立录制最长候选间隔由 32.15 降至 31.10 ms，收帧到候选 p95 的左／右配对差中位数为 −0.14／−0.40 ms。 [长窗口首轮对照](../reports/teleop_long_diagnosis_20261207_211846/clearance_at_hold_dual/comparison.json) · [独立录制首轮对照](../reports/teleop_long_diagnosis_20261207_211846/clearance_at_hold_independent/comparison.json)

仅用启动 HOLD 间隙、保留全部碰撞对，另与生产的完整网格基线对照。八条离线回放的 1,117 个点逐项核对了 Quest 序号、单调时间、七轴目标、投影和候选状态，均与基线相同。该策略的规划 p95 跨片段为 5.82–7.12 ms，完整网格基线为 5.71–6.80 ms。相邻连杆证明与 HOLD 复用组合的 1,117 点也与完整网格基线相同。 [仅用 HOLD 的逐点复核](../reports/teleop_long_diagnosis_20261207_211846/clearance_at_hold_full_eight/ranking.json) · [组合策略的逐点复核](../reports/teleop_long_diagnosis_20261207_211846/clearance_at_hold_eight/ranking.json)

| 完整网格与仅用 HOLD 复用的对照 | 完整配对 | >40 ms 候选间隔数 | 最长候选间隔 | 目标超期 |
| --- | ---: | ---: | ---: | ---: |
| 两个原速长窗口 | 2 | 0 → 2 | 39.93 → 63.58 ms | 0 → 1 |
| 独立 USB 录制 | 4 | 0 → 1 | 39.70 → 47.39 ms | 0 → 0 |

长窗中，最耗时的相邻网格对有 31,148／37,590 次仍要执行精确判交。长窗候选路径验证的线程 CPU p95 中位数，左／右由 7.94／7.71 ms 增至 8.70／8.32 ms。两个对照合计 56 份工作进程清单均记录零运动帧。独立录制结束后左／右实测编码器与各自回位 HOLD 最大差为 0.004°／0.001°。HOLD 间隙复用保留为零运动选项。相邻连杆全范围证明可用于常规 `device` 跟随的可选配置，以及通过匹配预演和现场确认的有限回放。 [预演总表及逐对回退计数](../reports/teleop_long_diagnosis_20261207_211846/clearance_at_hold_ab_summary.json) · [完整网格的最长间隔同轴图](../reports/teleop_long_diagnosis_20261207_211846/clearance_at_hold_full_dual_plots/host_pause.png) · [八条标注动作的零运动覆盖](../reports/teleop_long_diagnosis_20261207_211846/clearance_at_hold_full_eight_zero.json)

从八条已实测的往返各均匀抽取 128 点，复检日志中运动编码器姿态到已下发目标的关节段，共 1,024 组。每组检查两端角限位和几何，并按单关节不超过 0.02 rad 的间隔检查内部点。四种模式判定逐点一致。逐条线程 CPU p95 的中位数分别为完整网格 1.323 ms、仅用 HOLD 复用 1.347 ms、仅用相邻连杆全范围证明 0.015 ms、两种证明叠加 0.027 ms。这是以已记录运动反馈为输入的独立几何复检耗时。 [实机编码器归档复检](../reports/teleop_long_diagnosis_20261207_211846/clearance_at_hold_moving_feedback.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/auto_research_teleop.py data/quest_20261207_211846_5phza_7_ \
  --clips "$work/eight_inferred_trajectories.json" --start-poses "$work/current_start_task_ramp.json" \
  --response-fit "$work/historical_long_response_fit.json" --candidate current \
  --candidate certified-adjacent-clearance --candidate reused-clearance --candidate hold-clearance-only \
  --output reports/HOLD间隙离线对照
python scripts/quest_research_rank.py reports/HOLD间隙离线对照 --require-identical-targets \
  --output reports/HOLD间隙离线对照/ranking.json
python scripts/quest_raw_preview.py "$work/reader_event_replay_source" \
  --bimanual-window 1091030:1092073 --bimanual-window 1092194:1094749 \
  --pre-roll-s 2 --compare clearance-reuse --repeats 2 --output reports/双臂HOLD间隙零运动对照
python scripts/quest_raw_preview.py data/quest_20261207_072533_3vie1wad \
  --bimanual-window 446661:446953 --bimanual-window 459909:460197 \
  --pre-roll-s 2 --compare hold-clearance --repeats 2 --output reports/独立完整网格零运动对照
python scripts/quest_host_pause_report.py reports/双臂HOLD间隙零运动对照 --output reports/双臂HOLD间隙时序.json
```

### 原速手柄滤波与反向对照

现版先取每帧位移和转角的绝对量，再平滑得到带宽估计。测试先平滑带方向的三维速度再取模，避免两次反向抖动持续抬高截止频率。角速度统一在头显坐标系计算，位姿仍沿 SO(3) 最短转角插值。参考 One Euro 按时间戳与带符号导数调带宽的做法。另比较精确一阶指数更新、逐 Quest 帧滤波、只改变转腕带宽，以及在即时速度、平滑速度和当前误差同向时，补偿等效 3／6 ms 的滤波落后。补偿逐帧受限于已经收到的位姿，无需缓存未来帧。最低／最高频率为 6／22 Hz，候选按表降低最低频率，速度估计截止频率为 6 Hz。静态位移映射为 1:1。 [One Euro 论文与调参说明](https://gery.casiez.net/1euro/) · [参考源码](https://raw.githubusercontent.com/casiez/OneEuroFilter/main/cpp/OneEuroFilter.cpp)

用相同的 HOLD 起点、Quest 采样及主机接收间隔对照八条整段、16 个带调参与留出标记的重复动作和独立 USB 录制中 12 个含持键停手片段。保留 50 Hz 输出栅格。动态指标为七点三阶 Savitzky–Golay 导数。纯输入版本没有额外排队，整体延迟仍受 IK、速度投影和执行响应影响。以下跃度为逐条 p95 与现版的比值中位数，单位依次为 mm/s³、rad/s³ 和 rad/s³。 [第一轮时间戳对照](../reports/teleop_long_diagnosis_20261207_211846/one_euro_timestamp_full/ranking.json) · [同向补偿对照](../reports/teleop_long_diagnosis_20261207_211846/one_euro_advance_full/ranking.json) · [单改转腕对照](../reports/teleop_long_diagnosis_20261207_211846/one_euro_wrist_full/ranking.json)

| 候选 | 完整八条的 TCP 线／角／关节跃度比值 | 超出误差或时延门槛，整段／重复／停手 |
| --- | ---: | ---: |
| 带符号速度，最低 6 Hz | 0.998／0.995／1.008 | 0／1／0 |
| 精确指数更新 | 1.012／1.065／1.050 | 3／7／7 |
| 带符号速度，最低 4 Hz | 1.011／0.977／0.999 | 0／0／1 |
| 同向补偿 3 ms | 0.996／1.109／1.021 | 1／1／5 |
| 同向补偿 6 ms | 0.999／1.085／1.022 | 2／1／5 |
| 仅转腕，最低 5 Hz | 0.999／0.992／1.002 | 0／0／1 |

双模态 4 Hz 在 12 个停手片段的角跃度 p95 比值中位数为 0.935，但右臂调参片段 19786 的停手位置误差由 7.970 增至 8.777 mm。仅转腕 5 Hz 通过八条整段和 16 个重复动作的误差及延迟检查，但左臂独立留出片段 18856 的停手末端转角误差由 3.04 增至 3.70°。同向补偿 6 ms 在独立停手片段中最大增加 1.36 mm 尾移。现行跟随继续使用既有滤波。 [同向补偿的摆动和反向相位](../reports/teleop_long_diagnosis_20261207_211846/one_euro_advance_stops/phases.json) · [单改转腕的留出与停手结果](../reports/teleop_long_diagnosis_20261207_211846/one_euro_wrist_stops/ranking.json) · [L2 同轴对照图](../reports/teleop_long_diagnosis_20261207_211846/one_euro_advance_full_plots/002_can1.png)

八条标注动作的原始时长为 2.23–3.60 s。只按录制空间步长和 50 mm/s 的试验速度上限计算，最短需 8.01–32.01 s，各条有 90.1%–99.6% 的原始平移间隔超过该上限。这个差距在送入在线滤波器之前就已存在，可和控制额外产生的误差、拖尾分别测量。 [逐条物理速度核算](../reports/teleop_long_diagnosis_20261207_211846/eight_full_size_speed_floor_50mms.json)

在相同样本间隔逐段取平移耗时下界和转腕耗时下界的较大值，再加总。转腕用 SO(3) 最短角度，并用七轴允许速度之和给 TCP 角速度取一个宽松上界。在 50 mm/s 和 20°/s 单关节限额下，L2、R2 至少需 9.36、8.97 s。强行使用原节拍，即使允许整体移时，至少有一个样本的角误差分别达 64.20°、56.13°。即使用于离线比较的 80 mm/s 和 25°/s，最短仍是 6.38、6.09 s，原节拍角误差下界仍为 57.79°、50.45°。这些计算允许七个关节的角速度朝同一方向叠加，且未计加速度、逆解和净空。 [八条原速平移与转腕的联合下界](../reports/teleop_long_diagnosis_20261207_211846/eight_native_combined_motion_bounds.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/auto_research_teleop.py data/quest_20261207_211846_5phza_7_ \
  --clips "$work/eight_inferred_trajectories.json" --start-poses "$work/current_start_task_ramp.json" \
  --response-fit "$work/historical_long_response_fit.json" --candidate current \
  --candidate grip-signed-speed-4hz --candidate grip-signed-advance-3ms \
  --candidate grip-signed-advance-6ms --candidate grip-signed-wrist-5hz --output reports/原速手柄滤波离线
python scripts/quest_research_rank.py reports/原速手柄滤波离线 --output reports/原速手柄滤波离线/ranking.json
python scripts/quest_geometry_screen.py reports/原速手柄滤波离线 --motion-bounds-only \
  --output reports/原速平移与转腕下界.json
```

### 长轨迹原速方向对照与固定相位平滑

原速在线候选在原有关节加速盒内，按任务空间线速度、角速度的各自方向重新分配七轴速度。弱、强两种权重分别为 30% 和 70%。再分别比较增加局部平移和转角误差约束，以及只在连续两个周期平移 ≥35 mm/s、转腕 ≥20°/s、方向夹角余弦 ≥0.8 时才启用的版本。所有候选依次用八条原速、16 条重复和 12 条独立停手记录比较，沿用录下的 Quest 与主机时间，候选只使用已到达的帧。 [原速对照](../reports/teleop_long_diagnosis_20261207_211846/online_direction_ramp_full/ranking.json) · [局部误差约束](../reports/teleop_long_diagnosis_20261207_211846/online_direction_guard_full/ranking.json) · [仅连续复合动作](../reports/teleop_long_diagnosis_20261207_211846/online_direction_mixed_full/ranking.json)

| 原速候选 | 八条完整动作的 TCP 线／角／关节跃度 p95 比值中位数 | 超出门槛，整段／重复／停手 |
|---|---:|---:|
| 方向分配 30% | 0.801／0.943／0.952 | 5／5／6 |
| 方向分配 70% | 0.663／0.831／0.823 | 6／9／8 |
| 误差约束 30% | 0.875／1.016／1.018 | 2／3／5 |
| 仅连续复合动作 30% | 0.940／1.044／1.016 | 1／2／0 |

仅连续复合动作的 30% 版通过独立 12 条停手片段，完整 L4 仍超出平移和转角误差门槛。该方向分配仍作为离线候选。`--all-offline-phases` 在所有长轨迹中用固定阈值识别起步、首次反向和复合运动，输出原片段 ID、起始序号和共同 50 Hz 评分时窗。 [重复动作阶段](../reports/teleop_long_diagnosis_20261207_211846/online_direction_mixed_repeats/phases.json) · [独立停手统计](../reports/teleop_long_diagnosis_20261207_211846/online_direction_mixed_stops/ranking.json)

对八条已通过限速实机的关节路径，另在完全相同的 50 Hz 时钟和 Quest 相位求解三阶差分平滑。进场、动作首尾各四点及往返回位逻辑按原路径保留。试验比较原有关节范围内的候选，必要时保留接近速度上限和新跃度峰值附近的原始采样。所有候选复核按真实 FK 得到的速度、几何、原 1:1 参考误差，以及 TCP 线、TCP 角和最大单轴跃度。R2 采用已实测的 57.70 s 紧凑时钟作为参考。 [八条原计划与候选](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_speed_reserved/all_eight_plan_comparison.json) · [八条计划对照图](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_speed_reserved/all_eight_fixed_phase_jerk.png) · [L2 同轴图](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_speed_reserved/L2_fixed_phase_comparison.png)

| 路径 | 保持的动作时长 | 计划 TCP 线／角／最大单轴跃度 p95 降幅 |
|---|---:|---:|
| L1 | 55.42 s | 13.2%／31.2%／16.9% |
| L2 | 62.56 s | 88.9%／81.2%／83.5% |
| L3 | 34.94 s | 63.1%／58.1%／47.2% |
| L4 | 23.92 s | 38.6%／28.0%／19.4% |
| R1 | 70.16 s | 13.1%／4.9%／4.5% |
| R2 | 57.70 s | 11.7%／11.2%／11.0% |
| R3 | 52.14 s | 31.6%／25.9%／22.9% |
| R4 | 45.94 s | 29.0%／27.0%／26.1% |

L4 和 R2 的固定网格耗时回灌产生假超期。按实际执行器在迟醒后重新排定下一时点的规则，用原日志重建两轮提交时间，最大复建误差分别为 0.000005 ms 和 0.000002 ms。新轨迹用同一批开销按八个偏移重放，前向最窄余量分别为 10.86 ms 和 14.03 ms，最长前向间隔分别为 29.10 ms 和 29.97 ms。仍保留固定网格压力数据供对照，执行入口的速度、反馈、联锁和截期使用原检查。 [真实时钟及偏移重放](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_stateful_timing.json)

八条均通过整段反馈回灌和虚拟往返，共核对 47,974 点，L2 另完成 7,690 点纯接收核对。对原 L2 实机记录，同一编码器 TCP 线跃度 p95 用 50 Hz 七点三阶 Savitzky–Golay 为 10,892 mm/s³。离线零相位低通到 8、4、2 Hz 时分别为 4,628、605、96 mm/s³。上表是计划轨迹数据，实机 A/B 须按相同采样和滤波口径分别核对。 [L2 反馈回灌](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_best_L2_screen/screen.json) · [L2 零运动日志](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_best_L2_readonly/result.json) · [实机跃度随测量带宽变化](../reports/teleop_long_diagnosis_20261207_211846/L2_physical_jerk_by_measurement_bandwidth.json)

现场确认后，L2 新版完成 7,690 次实机目标提交并通过自动回位，前向无超期或超过 40 ms 的间隔。前向最长间隔 30.68 ms，按实际下发间隔计算的 TCP 和单轴目标速度峰值为 25.45 mm/s、18.91°/s。相同 1:1 跟踪口径下，旧版和新版平移 RMS 分别为 1.9000、1.9005 mm，转角 RMS 3.4609、3.4614°，SDK 返回到反馈滞后均约 20 ms。转向前驻留余移由 0.067 降到 0.053 mm，稳定确认用时由 301 增到 307 ms。新版回位误差为 0.142 mm、0.012°。 [实机回位记录](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_best_L2_actual/result.json) · [两次实测数据](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_L2_physical_comparison.json) · [实测同轴图](../reports/teleop_long_diagnosis_20261207_211846/L2_fixed_phase_physical_comparison.png)

| 编码器分析带宽 | TCP 线跃度 p95 | TCP 角跃度 p95 | 关节向量跃度 p95 |
|---|---:|---:|---:|
| 2 Hz | 95.6 → 77.3 mm/s³ | 0.762 → 0.515 rad/s³ | 0.648 → 0.446 rad/s³ |
| 4 Hz | 605.3 → 551.4 mm/s³ | 3.565 → 3.209 rad/s³ | 3.229 → 2.965 rad/s³ |
| 8 Hz | 4,628.0 → 4,952.3 mm/s³ | 22.068 → 19.451 rad/s³ | 25.055 → 23.488 rad/s³ |
| 仅七点求导 | 10,892.1 → 11,385.9 mm/s³ | 40.263 → 36.380 rad/s³ | 60.974 → 57.102 rad/s³ |

当前一对完整实测显示三项低频跃度下降，8 Hz 和七点求导口径下的 TCP 线跃度上升。每个带宽都使用相同的 50 Hz 连续片段，额外低通只用于分析。七条其他候选仍需实机确认。用 `quest_research_metrics.py --full-path-qualification` 能重算同相位误差及多个测量带宽下的物理跃度。 [旧版同相位指标](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_L2_physical_reference_metrics.json) · [新版同相位指标](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_L2_physical_candidate_metrics.json)

原速界限也按允许误差重新计算。对任意两个按原顺序的 Quest 样本，从它们的平移距离和最短转角分别减去两倍的容差，取速度限制要求的较长间隔。全程最短时间至少等于路径中能累加这些间隔的最长序列。在 TCP 50 mm/s、单轴 20°/s 下，允许 5 mm 和 5° 时，八条所需时间下界为 6.65–29.47 s。允许 20 mm 和 10° 时仍为 4.37–26.60 s，八条原始时长为 2.23–3.60 s。若直接使用原时钟，仅从平移速度就可推出八条各自的峰值位置误差至少 35.1–189.3 mm。这些下界允许乐观的角速度与任意整体时移，未计加速度、姿态走廊或净空。 [八条容差与原速误差界](../reports/teleop_long_diagnosis_20261207_211846/eight_native_pose_tolerance_bounds.json) · [必要时长和误差下界图](../reports/teleop_long_diagnosis_20261207_211846/eight_native_pose_tolerance_bounds.png)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_qualified_retime.py "$work/fixed_phase_source_clocks.json" \
  --smooth-fixed-clock --output reports/八条固定相位平滑
python scripts/quest_qualified_retime.py "$work/fixed_phase_physical_matches.json" \
  --screen-candidate reports/八条固定相位平滑/L2_candidate.json --output reports/L2反馈回灌
python scripts/quest_research_batch.py prepare-qualified reports/L2反馈回灌 --output reports/L2平滑批次
python scripts/quest_research_batch.py run reports/L2平滑批次 --output reports/L2平滑零运动往返
python scripts/quest_geometry_screen.py "$work/online_direction_mixed_full" --motion-bounds-only \
  --output reports/八条原速容差界.json
```

#### L3、R3 固定相位实机对照

L3、R3 分别通过 3,910 和 5,704 点零运动往返。经现场确认，先左臂 L3 再右臂 R3 各完成一轮实机，另一臂保持。两轮共提交 9,614 个目标，均核对回位，前向零次超过 40 ms、零超期。成对分析校验原始 Quest 位姿和计划相位的摘要，并仅在两个实机都覆盖的原始 Quest 样本上比较误差。 [L3 实机](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_best_L3_actual/result.json) · [R3 实机](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_best_R3_actual/result.json) · [同轴对照图](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_fixed_phase_physical_comparison.png)

| 实测 | L3 旧版 → 新版 | R3 旧版 → 新版 |
|---|---:|---:|
| 共同相位样本 | 322／323 | 323／324 |
| 平移／转角 RMS | 1.526 mm／1.015° → 1.520 mm／1.035° | 1.066 mm／0.784° → 1.072 mm／0.797° |
| 前向最长提交间隔 | 29.32 → 28.15 ms | 29.95 → 29.82 ms |
| 平移／角反馈估计滞后 | 20／20 → 20／40 ms | 20／20 → 20／20 ms |
| 转向前驻留期间的最大位移 | 0.101 → 0.136 mm | 0.031 → 0.039 mm |
| 回位 TCP／最大单关节误差 | 0.120 mm／0.009° → 0.098 mm／0.008° | 0.051 mm／0.015° → 0.051 mm／0.012° |
| 2 Hz 实测 TCP 线／角／关节向量跃度 p95 变化 | −40.9%／−42.2%／−39.6% | −13.1%／−21.3%／−19.0% |
| 4 Hz 实测三项跃度 p95 变化 | −11.5%／−16.1%／−17.0% | −4.5%／−6.5%／−3.2% |
| 仅七点求导的三项跃度 p95 变化 | −2.6%／−2.6%／−1.9% | +1.6%／+7.8%／+6.3% |

两条的低频跃度均下降，R3 的仅七点求导口径三项均上升。L3 的转角反馈滞后增加一个 20 ms 估计步长。这是每条各一对实机数据，尚需重复试验区分版本变化和批次波动。L2 同样使用公共 Quest 样本重算后，215 个样本的平移／转角 RMS 从 1.815 mm／3.186° 变为 1.813 mm／3.186°。 [L3 配对数据](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_L3_matched_comparison.json) · [R3 配对数据](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_R3_matched_comparison.json) · [L2 公共相位数据](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_L2_matched_comparison.json)

另把进场从延迟估计中去掉，在同一支撑区间内插值扫描 SDK 返回到编码器的时差。按平移／转角顺序，L2 从 50／30 ms 变为 55／25 ms，L3 从 15／30 ms 变为 25／25 ms，R3 从 15／30 ms 变为 15／20 ms。扫描步长为 5 ms，数据仍来自 50 Hz 对齐和原反馈到达时刻。只看动作段与含进场的整段估计会得到不同结果，暂以两种口径并列记录。 [动作段时差扫描](../reports/teleop_long_diagnosis_20261207_211846/fixed_phase_action_delay_scan.json)

#### 平滑后局部提速

在八条固定相位平滑路径上再比较局部重定时。沿用原实机路径的限速、几何、跟踪误差上限和终点限制。每项计划跃度 p95 的预算取原实机计划与固定相位平滑计划对应值的几何平均，保留一部分平滑收益再比较时长。六条通过离线计划筛选。持续使用原空间 1:1 参考，按原 Quest 相位评分。 [局部提速对照](../reports/teleop_long_diagnosis_20261207_211846/retime_after_fixed_phase_smoothing/result.json)

| 路径 | 原动作时长 → 提速计划 | 相对原计划 TCP 线／角／最大单轴跃度 p95 降幅 |
|---|---:|---:|
| L1 | 55.42 → 52.76 s | 8.9%／27.1%／11.8% |
| L2 | 62.56 → 47.82 s | 70.3%／59.2%／62.3% |
| L3 | 34.94 → 33.40 s | 55.9%／51.0%／39.6% |
| R2 | 57.70 → 55.86 s | 9.1%／6.8%／5.8% |
| R3 | 52.14 → 47.06 s | 22.3%／16.1%／16.3% |
| R4 | 45.94 → 43.82 s | 17.5%／14.8%／15.3% |

L2 的 47.82 s 版通过原实机时序和反馈回灌，八种耗时偏移的最窄前向／回程提交余量为 24.53／25.76 ms。模型整臂扫掠为水平 186.14 mm、向下 60.75 mm、向上 186.43 mm。6,216 个往返点通过仿真和零运动核对，前向零运动准备余量最窄 32.34 ms。对照版在相同 CAN 通道的实际提交尾段最长 6.75 ms。 [L2 提速反馈回灌](../reports/teleop_long_diagnosis_20261207_211846/retime_after_fixed_phase_L2_screen/screen.json) · [零运动结果](../reports/teleop_long_diagnosis_20261207_211846/retime_after_fixed_phase_L2_readonly/result.json) · [预演截期余量](../reports/teleop_long_diagnosis_20261207_211846/retime_after_fixed_phase_L2_readonly/preview_budget.json)

经现场确认，L2 提速版执行一次实机往返。6,216 次提交均完成，前向零次超过 40 ms，整轮零超期，编码器核验回位。动作用时取进场结束后的首末 MOVE_J 提交时差，往返取整轮首末提交时差。三列跟踪误差均用共同覆盖的 215／216 个原始 Quest 样本计算。图内误差用各轮 50 Hz 回放网格计算，评估提速差异时使用下表的共同样本值。 [实机批次](../reports/teleop_long_diagnosis_20261207_211846/retime_after_fixed_phase_L2_actual/result.json) · [L2 同轴图](../reports/teleop_long_diagnosis_20261207_211846/L2_retimed_physical_comparison.png)

| L2 实测 | 原计划 | 固定相位平滑 | 平滑后提速 |
|---|---:|---:|---:|
| 动作／整轮往返提交时长 | 63.11／232.37 s | 63.05／232.23 s | 48.22／187.79 s |
| 公共 Quest 样本平移／转角 RMS | 1.815 mm／3.186° | 1.813 mm／3.186° | 1.865 mm／3.233° |
| 前向最长提交间隔 | 31.10 ms | 30.68 ms | 29.16 ms |
| 动作段 SDK 到编码器估计时差，平移／转角 | 50／30 ms | 55／25 ms | 45／25 ms |
| 终点驻留最大位移／确认收敛 | 0.067 mm／301 ms | 0.053 mm／307 ms | 0.051 mm／305 ms |
| 回位 TCP／最大单关节误差 | 0.123 mm／0.011° | 0.142 mm／0.012° | 0.108 mm／0.010° |
| 2 Hz TCP 线跃度 p95，mm/s³ | 95.62 | 77.29 | 97.21 |
| 2 Hz TCP 角／关节向量跃度 p95，rad/s³ | 0.762／0.648 | 0.515／0.446 | 0.786／0.689 |

提速使动作实测缩短 23.5%。相对固定相位平滑版，编码器三项跃度 p95 在 2 Hz 下增加 25.8%／52.6%／54.5%，在 4 Hz 下增加 4.7%／8.2%／7.1%，在 8 Hz 下增加 25.0%／29.0%／22.5%。回程使用独立慢速节拍，提速轮回程最长提交间隔为 51.89 ms。L2 保留固定相位平滑为顺滑度优先选择。提速轮留作速度与顺滑度的对照，单靠计划跃度预算无法预测实机跃度。 [提速对照固定相位版](../reports/teleop_long_diagnosis_20261207_211846/retime_after_fixed_phase_L2_speed_comparison.json) · [提速对照原计划](../reports/teleop_long_diagnosis_20261207_211846/retime_after_fixed_phase_L2_vs_original.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_qualified_retime.py "$work/fixed_phase_source_clocks.json" \
  --retime-smoothed-index "$work/full_fixed_phase_speed_reserved/all_eight_plan_comparison.json" \
  --output reports/固定相位平滑后提速
python scripts/quest_research_metrics.py "$work/full_fixed_phase_R3_candidate_metrics.json" \
  --fixed-phase-reference "$work/full_fixed_phase_R3_reference_matched_metrics.json" \
  --output reports/R3共同相位实测对照.json
python scripts/quest_research_metrics.py "$work/retime_after_fixed_phase_L2_actual_metrics.json" \
  --retimed-phase-reference "$work/retime_after_fixed_phase_L2_comparison_reference.json" \
  --output reports/L2提速共同相位对照.json
```

#### L4 固定相位实机对照

L4 固定相位版已用两臂实测起点完成 3,370 点零运动往返，清单中 CAN 运动帧为零。前向准备结束到截期的最窄区间为 31.57 ms，原同侧实机提交尾段最长 7.15 ms。名义整臂模型扫掠为水平 131.00 mm、向下 60.73 mm、向上 158.02 mm。 [L4 零运动往返](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_best_L4_readonly/result.json) · [L4 截期余量](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_best_L4_readonly/preview_budget.json)

现场确认后，左臂完成 3,370 次实机提交，整轮首末提交间隔 102.36 s。前向零次超过 40 ms，整轮零超期，编码器核对回位。共享 244／245 个原 Quest 样本的平移 RMS 从 1.756 增至 1.797 mm，转角 RMS 从 0.787 增至 0.792°，平移峰值从 3.386 降到 3.124 mm。动作段 SDK 到编码器的插值时差估计从平移／转角 20／25 ms 增至 30／30 ms。前向最长提交间隔从 29.10 降到 27.93 ms，终点驻留最大位移从 0.274 降到 0.272 mm，收敛确认从 317 降到 306 ms。新版回位误差为 0.229 mm、最大单关节 0.019°。 [L4 实机](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_best_L4_actual/result.json) · [L4 同轴图](../reports/teleop_long_diagnosis_20261207_211846/L4_fixed_phase_physical_comparison.png)

实测 TCP 线、TCP 角和关节向量跃度 p95 在 2 Hz 下分别下降 12.8%、8.4%、9.7%，在 4 Hz 下分别下降 4.3%、5.1%、6.5%，8 Hz 下的降幅为 0.3%–1.0%。仅七点求导时，TCP 线和角分别下降 3.1%、5.8%，关节向量增加 0.1%。2 Hz 下每项均有 8／10 个共同 Quest 窗口下降。保留固定相位版供下一轮复验。 [L4 实测配对与分段数据](../reports/teleop_long_diagnosis_20261207_211846/L4_fixed_phase_local_jerk_comparison.json)

#### 原始 CAN 与 SDK 快照的多带宽核对

用两批已有的单臂 R3 子段实机比较原始 CAN 和 SDK 快照，共八轮。先按四组各自约 200 Hz 的 SocketCAN 内核收帧时间插值重建关节向量，两种测量再用共同 50 Hz 的连续时窗和相同滤波求导。表内为每轮 `|SDK p95 / 原始 CAN p95 − 1|` 的中位数。2 Hz 各项单轮最大差为 5.01%／2.94%／4.75%。原始 CAN 结果可检查快照时间对高带宽跃度的影响，绝对差异只代表这批实机子段。 [逐轮与中位数对照图](../reports/teleop_long_diagnosis_20261207_211846/native_can_sdk_jerk_bandwidth.png) · [第一批逐轮结果](../reports/teleop_long_diagnosis_20261207_211846/fixed_joint_can0_capture_live/native_multiband.json) · [第二批逐轮结果](../reports/teleop_long_diagnosis_20261207_211846/fixed_joint_can0_interior_live/native_multiband.json)

| 50 Hz 分析滤波 | TCP 线跃度 | TCP 角跃度 | 关节向量跃度 |
|---|---:|---:|---:|
| 2 Hz | 1.79% | 1.73% | 1.37% |
| 4 Hz | 3.24% | 2.21% | 1.71% |
| 8 Hz | 19.74% | 9.30% | 8.65% |
| 仅七点求导 | 20.39% | 14.91% | 20.38% |

`quest_joint_can_capture.py` 可在批准的实机批次开始前单独启动接收。使用 `--capture` 和 `--batch` 可离线分析存档，`--start-index` 可取相应资格文件的 `test_start_tick` 以去掉进场。两臂各做了三秒接收核对，四个组每组收到 600–601 帧。 [左臂接收核对](../reports/teleop_long_diagnosis_20261207_211846/fixed_phase_capture_probe_can1.jsonl) · [右臂接收核对](../reports/teleop_long_diagnosis_20261207_211846/fixed_phase_capture_probe_can0.jsonl)

#### L1 固定相位实机与原始 CAN 核对

L1 固定相位版完成 6,584 点零运动往返，前向最窄准备余量为 32.76 ms。现场确认后，实机往返提交同样 6,584 点，用时 198.90 s，零超期，前向零次超过 40 ms，左臂自动回位。L1、R1、R2、R4 候选与各自已完成的真机基线，均核对为同一份原始 Quest 位姿、排定相位和序号。 [L1 预演](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_best_L1_readonly/result.json) · [L1 截期核对](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_best_L1_readonly/preview_budget.json) · [L1 实机](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_best_L1_actual/result.json)

在共有的 200／201 个原 Quest 样本上，L1 平移／转角 RMS 从 2.456 mm／0.321° 变为 2.451 mm／0.320°，平移峰值从 10.287 变为 10.367 mm。前向最长提交间隔从 31.65 降到 30.08 ms，终点驻留最大位移从 0.057 降到 0.053 mm，确认收敛从 306 增到 311 ms。按主实机日志估计，动作段 SDK 到快照的平移／转角时差仍为 15／15 ms。回位误差为 0.149 mm，最大单关节 0.013°。 [L1 同轴图](../reports/teleop_long_diagnosis_20261207_211846/L1_fixed_phase_physical_comparison.png) · [L1 共同相位实测](../reports/teleop_long_diagnosis_20261207_211846/L1_fixed_phase_local_jerk_comparison.json)

L1 两轮 SDK 快照的 TCP 线、TCP 角、关节向量跃度 p95 在 2 Hz 下分别变化 −6.5%、−4.1%、+0.6%，在 4 Hz 下分别降低 8.1%、5.4%、5.6%，在 8 Hz 下分别降低 7.5%、3.0%、10.1%。仅七点求导时分别降低 5.9%、6.7%、8.8%。这是每版一轮实机对照。

L1 的主要位置误差峰在原 Quest 相位 0.624、1.114 s 附近。两处平移计划误差分别为 9.37、10.39 mm，同相位编码器位置与理想位置相差约 9.20、10.39 mm。理想 TCP 相对回位起点的水平位移约 197 mm，对应计划约 188、187 mm。峰值已出现在受净空和关节约束的计划中，后续位置拟合对照应从这两个相位入手。 [L1 参考、计划与反馈同轴图](../reports/teleop_long_diagnosis_20261207_211846/L1_fixed_phase_physical_comparison.png)

新版并行保存四组原始 CAN 帧共 164,561 帧。动作段共同 50 Hz 连续窗有 2,794 个样本，按该窗计算，SDK 相对原始 CAN 的 2 Hz 三项跃度 p95 偏差分别为 +8.8%、+2.6%、+0.9%，8 Hz 分别为 −7.0%、−8.2%、−9.6%。对该窗共同栅格重新做 5 ms 时差扫描，两组平移／转角估计分别为 SDK 的 10／10 ms 和 CAN 的 30／30 ms。两种时间来源会影响滞后估计。旧版这轮没有原始 CAN 采集，因此跨版本的跃度变化仍按共同 SDK 口径列出。 [原始 CAN 帧](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_best_L1_native_can.jsonl) · [L1 两种反馈来源对照](../reports/teleop_long_diagnosis_20261207_211846/L1_fixed_phase_native_can_comparison.json)

R2 的固定相位预演在收到暂缓指示后结束，完成前向 3,370 点及回程 2,015 点，CAN 运动帧为零。该轮记录保留为未完成预演。 [R2 预演停批记录](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_best_R2_readonly/result.json)

#### 固定相位的局部位置误差修正

用碰撞模型的刚性腕部顶点、HOLD 和原 Quest 位姿，计算当前方向净空必然留下的平移误差。每个样本允许转角误差比现计划增加 0.30°，并把这个角度可能移动顶点的最大弦长从所需位移中扣除。该计算保留方案原有的净空预留。L1 第二个误差峰在原 Quest 相位 1.114 s，旧计划误差 10.39 mm，刚性腕部给出的下界为 8.32 mm。该下界只检查必要条件；其余连杆、关节限制和动力学仍须核查。 [L1 条件下界](../reports/teleop_long_diagnosis_20261207_211846/L1_fixed_phase_wrist_error_floor.json) · [原相位误差对照](../reports/teleop_long_diagnosis_20261207_211846/L1_peak_refinement_and_wrist_floor.png)

局部修正只从大于 3.5 mm 的计划平移误差生成。用阻尼雅可比求关节修正时，转角修正目标为零；对关节修正做时间平滑和首末渐入渐出。进场、动作首末各四点、50 Hz 输出栅格和全部原 Quest 相位原样保留。若原计划贴近关节限位，另比较该关节沿用原计划的修正。筛选按原计划的跃度峰值、2／4／8 Hz 跃度 p95、速度、关节范围和整臂预留净空检查。

L1 新候选的计划峰值由 10.39 降到 8.55 mm，平移 RMS 由 2.23 降到 1.85 mm，计划转角 RMS 仍约 0.29°。55.42 s 动作段的 2／4／8 Hz 平移跃度 p95 均下降约 13.5%，全局跃度峰值持平。模型整臂扫掠为水平 189.89 mm、向下 88.07 mm、向上 71.46 mm。回放最新 L1 实机的编码器残差和提交开销，前向和回程均无超期、扫掠越限或编码器前导越限，最窄提交余量分别为 26.09、26.73 ms。6,584 点仿真往返通过。 [L1 参数和候选](../reports/teleop_long_diagnosis_20261207_211846/l1_tapered_tracking_refinement/result.json) · [实机存档反馈复核](../reports/teleop_long_diagnosis_20261207_211846/l1_tapered_tracking_refinement_screen/screen.json) · [L1 仿真](../reports/teleop_long_diagnosis_20261207_211846/l1_tapered_tracking_refinement_virtual/result.json)

| 轨迹 | 固定相位基线的计划位置峰值 | 局部修正计划峰值 | 约束处理 |
|---|---:|---:|---|
| L1 | 10.39 mm | 8.55 mm | 现有扫掠预留 |
| R1 | 6.55 mm | 5.87 mm | 现有扫掠预留 |
| R2 | 9.10 mm | 7.89 mm | J4 沿用基线路径 |
| R4 | 12.08 mm | 11.77 mm | 修正渐入渐出，J4 沿用基线路径 |

右臂三条采用各自固定相位候选作离线基线。R2 最大计划位置误差处的刚性腕部误差下界为 0 mm。R4 的该界在全段最高为 5.63 mm，发生在另一相位。修正候选复核档案姿态下的整臂对侧间隙，对侧静止时，三条的保守间隙下界均大于 280 mm。仿真往返分别通过 R1 的 8,296 点、R2 的 6,740 点和 R4 的 5,680 点。三条仍需先以固定相位基线做实机配对，再用对应反馈复核局部修正候选。 [右臂局部修正计划](../reports/teleop_long_diagnosis_20261207_211846/right_tapered_tracking_refinement/result.json) · [R1 仿真](../reports/teleop_long_diagnosis_20261207_211846/right_tapered_tracking_refinement/R1_virtual/result.json) · [R2 仿真](../reports/teleop_long_diagnosis_20261207_211846/right_tapered_tracking_refinement/R2_virtual/result.json) · [R4 仿真](../reports/teleop_long_diagnosis_20261207_211846/right_tapered_tracking_refinement/R4_virtual/result.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_swept_motion.py "$work/full_fixed_phase_best_L1_screen" \
  --wrist-tracking-floor-deg 0.30 --output reports/L1腕部误差下界.json
python scripts/quest_qualified_retime.py "$work/fixed_phase_review_index.json" \
  --refine-fixed-clock --clip L1 --output reports/L1固定相位局部修正
python scripts/quest_qualified_retime.py "$work/fixed_phase_review_index.json" \
  --screen-candidate reports/L1固定相位局部修正/L1_candidate.json --output reports/L1局部修正反馈复核
```

#### 真机位置误差按计划、提交和反馈分解

`quest_research_metrics.py --full-path-qualification` 在动作段用共同有效的 50 Hz 连续区间，对齐 Quest 1:1 参考、排定 tick 上的计划 TCP、SDK 实际提交的 TCP 和带真实采样时间的编码器位姿。相邻两项作差，得到计划、提交时差、编码器跟踪三段误差。三段平移向量在同一时点相加为总误差，RMS 各自计算。在总峰值相位，另按总误差方向输出带正负的三段投影。编码器跟踪项同时受执行响应和测量时间影响。报告也保存实际排定时钟相对原周期时钟的累计漂移。 [八条同轴分解图](../reports/teleop_long_diagnosis_20261207_211846/eight_measured_tcp_error_components.png)

| 实机记录 | 计划 RMS | 提交时差 RMS | 编码器跟踪 RMS | 总位置 RMS |
|---|---:|---:|---:|---:|
| L1 固定相位 | 1.82 mm | 0.16 mm | 0.87 mm | 2.08 mm |
| L2 固定相位 | 1.86 mm | 0.04 mm | 0.43 mm | 1.90 mm |
| L3 固定相位 | 1.20 mm | 0.18 mm | 1.10 mm | 1.51 mm |
| L4 固定相位 | 0.32 mm | 0.53 mm | 1.36 mm | 1.83 mm |
| R1 较早限速版 | 1.27 mm | 0.14 mm | 0.74 mm | 1.51 mm |
| R2 较早限速版 | 2.82 mm | 0.05 mm | 0.66 mm | 3.00 mm |
| R3 固定相位 | 1.14 mm | 0.12 mm | 0.72 mm | 1.30 mm |
| R4 较早限速版 | 2.83 mm | 0.20 mm | 1.04 mm | 3.08 mm |

L1 在原相位 1.114 s 的总峰值约 10.36 mm，其中计划投影 10.35 mm；R4 较早实机在 0.354 s 的总峰值约 12.11 mm，其中计划投影 11.98 mm。L4 在 0.108 s 的总峰值约 3.26 mm，三段投影分别为 0.28、1.07、1.91 mm。L1、R4 优先检查几何拟合，L4 优先检查出点与反馈时序。 [L1 分量原数](../reports/teleop_long_diagnosis_20261207_211846/L1_measured_fixed_phase_error_components.json) · [L4 分量原数](../reports/teleop_long_diagnosis_20261207_211846/L4_measured_fixed_phase_error_components.json) · [R4 分量原数](../reports/teleop_long_diagnosis_20261207_211846/R4_measured_fixed_phase_error_components.json)

L4 另用同一组有效网格把归档编码器轨迹向较早的参考时点对齐。前半段在 0–60 ms、间隔 5 ms 的扫描中选出 50 ms；将该值用于后半段，平移 RMS 从 1.66 降至 0.71 mm，转角 RMS 从 0.65 降至 0.38°。这是归档轨迹对时基偏移的敏感度，下一次验证应保留原始 CAN 时间戳以分开反馈时间来源和真实执行响应。 [L4 前后半段时差扫描](../reports/teleop_long_diagnosis_20261207_211846/L4_fixed_phase_feedback_clock_sensitivity.json)

用较早实机档案拟合左臂响应，再使用新版 L4 的实际提交和读数时间评估回放补偿。关节插值提前 12 ms，首末各四点保持原值，0.45 s 内渐入渐出。固定同一 50 Hz 时钟与原始 Quest 相位，模型的平移／转角 RMS 由 1.98 mm／0.66° 降到 1.54 mm／0.55°。响应模型额外增加或减少 10 ms 延迟时，两项仍下降。同期归档编码器的基线为 1.83 mm／0.71°，计划自身的平移 RMS 由 0.34 增至 0.55 mm。候选通过速度、2／4／8 Hz 跃度、整臂扫掠和归档反馈回灌。该提前量需要预知后续回放点，适用于已录轨迹，仍需零运动和实机复测。 [离线试验及参数](../reports/teleop_long_diagnosis_20261207_211846/L4_fixed_phase_lead_experiment.json) · [复现脚本](../reports/teleop_long_diagnosis_20261207_211846/l4_fixed_phase_lead_experiment.py)

#### R2 固定相位实机与局部修正反馈复核

按现场确认的 125 mm 单批 TCP 半径和逐轴范围，R2 从头完成 6,740 点零运动预演，前向最小准备余量为 31.36 ms。随后固定相位版完成 6,740 次实机提交，用时 203.59 s，零超期，前向无超过 40 ms 的提交间隔。编码器和模型重建的整臂水平／向下／向上扫掠上界为 182.35／82.45／174.53 mm，前向实际提交的 TCP／最大单关节速度峰值为 44.40 mm/s、19.53°/s。右臂复核回位，TCP／最大单关节误差为 0.078 mm／0.012°。 [R2 预演](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_best_R2_readonly_retry/result.json) · [截期余量](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_best_R2_readonly_retry/preview_budget.json) · [R2 实机](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_best_R2_actual/result.json) · [编码器扫掠](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_best_R2_actual/encoder_mesh_sweep.json)

两轮动作的排定时长均为 57.70 s。按共同覆盖的 222／223 个原 Quest 样本，平移／转角 RMS 从 3.062 mm／1.757° 变为 3.077 mm／1.770°。前向最长提交间隔从 29.97 降至 29.16 ms，停手后最大余移从 0.066 降至 0.060 mm，确认收敛从 318 缩至 313 ms。SDK 到编码器的平移／转角时差估计从 20／20 ms 变为 20／25 ms。 [R2 真机配对指标](../reports/teleop_long_diagnosis_20261207_211846/R2_fixed_phase_local_jerk_comparison.json) · [R2 同轴图](../reports/teleop_long_diagnosis_20261207_211846/R2_fixed_phase_physical_comparison.png)

| 50 Hz 分析滤波 | TCP 线跃度 p95 变化 | TCP 角跃度 p95 变化 | 关节向量跃度 p95 变化 |
|---|---:|---:|---:|
| 2 Hz | −0.2% | −8.2% | −8.6% |
| 4 Hz | +7.0% | −10.8% | −5.7% |
| 8 Hz | +3.1% | −8.9% | −4.4% |
| 仅七点求导 | −2.9% | −5.4% | −0.7% |

此次并行保存四组原始 CAN 帧 168,368 帧。共同 50 Hz 动作窗包含 2,909 个样本，SDK 快照与原始 CAN 的时差扫描均为平移／转角 30／30 ms。两种方式的 TCP 位置差 p95 为 0.258 mm。新版动作在原相位 0.692 s 的总峰值约 9.62 mm，其中计划方向投影为 9.05 mm。 [CAN 原始帧](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_best_R2_native_can.jsonl) · [CAN 对齐报告](../reports/teleop_long_diagnosis_20261207_211846/R2_fixed_phase_native_can_comparison.json)

保留原 Quest 相位、工作范围和速度的 R2 局部修正候选，计划峰值由 9.10 降至 7.89 mm。用这轮真机逐点残差和实际提交开销离线复核后，前向／回程最小余量为 13.08／26.89 ms，扫掠和反馈前导均无超限，6,740 点仿真往返通过。下一阶段需该候选自己的零运动预演和实机配对。 [R2 局部修正反馈复核](../reports/teleop_long_diagnosis_20261207_211846/r2_tapered_tracking_refinement_screen/screen.json) · [候选仿真](../reports/teleop_long_diagnosis_20261207_211846/r2_tapered_tracking_refinement_virtual/result.json)

#### 八条完整固定相位实机对照

R1、R4 补齐最后两条完整实机配对。分别通过 8,296 和 5,680 点零运动往返，前向最窄准备余量为 32.72 和 33.68 ms。现场确认后，两条各实机一轮，全部完成并核对回位。前向均零次超过 40 ms，往返均零超期。右臂 can0 执行，左臂保持。 [R1 预演](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_best_R1_readonly/result.json) · [R4 预演](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_best_R4_readonly/result.json) · [R1 实机](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_best_R1_actual/result.json) · [R4 实机](../reports/teleop_long_diagnosis_20261207_211846/full_fixed_phase_best_R4_actual/result.json)

| 固定相位新版 | R1 | R4 |
|---|---:|---:|
| 排定动作／整轮首末提交时长 | 70.16／250.53 s | 45.94／171.43 s |
| 编码器模型扫掠上界，水平／向下／向上 | 186.44／86.08／94.01 mm | 186.22／86.71／279.26 mm |
| 前向提交 TCP／最大单轴速度峰值 | 48.67 mm/s／10.94°/s | 42.58 mm/s／7.00°/s |
| 前向最长提交间隔，较早版 → 平滑版 | 30.34 → 31.64 ms | 29.69 → 28.03 ms |
| 动作段 SDK 到反馈平移／转角时差扫描，较早版 → 平滑版 | 15／25 → 20／25 ms | 30／25 → 20／15 ms |
| 终点驻留最大余移，较早版 → 平滑版 | 0.021 → 0.047 mm | 0.023 → 0.030 mm |
| 确认收敛，较早版 → 平滑版 | 308 → 312 ms | 308 → 308 ms |
| 回位 TCP／最大单关节误差 | 0.113 mm／0.014° | 0.109 mm／0.015° |

R1 在 4 Hz 下三项编码器跃度 p95 增加 7.4%／1.2%／4.6%，8 Hz 下变化 −0.5%／+5.2%／+0.03%。R4 在 4 Hz 下下降 7.4%／6.0%／9.5%，8 Hz 下增加 11.5%／7.0%／5.1%。顺序为 TCP 线跃度、TCP 角跃度和关节跃度向量。R4 约 12.11 mm 的同轴总峰值出现在原录制约 0.354 s，计划方向投影约占 12.00 mm。R1 的同轴总峰值 6.63 mm 中，计划投影约 6.55 mm。这两处应优先改善轨迹拟合。 [R1 配对数据](../reports/teleop_long_diagnosis_20261207_211846/R1_fixed_phase_local_jerk_comparison.json) · [R1 同轴图](../reports/teleop_long_diagnosis_20261207_211846/R1_fixed_phase_physical_comparison.png) · [R4 配对数据](../reports/teleop_long_diagnosis_20261207_211846/R4_fixed_phase_local_jerk_comparison.json) · [R4 同轴图](../reports/teleop_long_diagnosis_20261207_211846/R4_fixed_phase_physical_comparison.png)

R1／R4 分别保存 206,117／142,557 帧原始 CAN，动作段共同连续窗为 3,537／2,311 个 50 Hz 样本。SDK 快照与原始 CAN 的 TCP 位置差 p95 为 0.217／0.262 mm。共同窗内的平移／转角时差，R1 为 SDK 10／30 ms 与 CAN 30／30 ms，R4 的两种来源均为 30／30 ms。全动作 SDK 配对和 CAN 共同时窗使用不同反馈时间封装，单轮 5–10 ms 时差变化应保留为扫描结果。 [R1 CAN 对照](../reports/teleop_long_diagnosis_20261207_211846/R1_fixed_phase_native_can_comparison.json) · [R4 CAN 对照](../reports/teleop_long_diagnosis_20261207_211846/R4_fixed_phase_native_can_comparison.json)

R4 新版同一次实机上，原始 CAN 算出的 8 Hz 三项跃度 p95 比 SDK 快照低 9.4%／7.9%／11.9%。较早版缺同口径原始 CAN，8 Hz 的跨版本变化需用双轮原始时间戳复核。按计划转角误差再放宽 0.30°，R1 在最大计划误差相位的刚性腕部位移误差下界为 1.06 mm，R4 为 0 mm。该估计只约束腕部扫掠，关节限位、整臂避碰、速度和跃度仍需逐项满足。 [R1 腕部误差下界](../reports/teleop_long_diagnosis_20261207_211846/R1_fixed_phase_wrist_floor_030.json) · [R4 腕部误差下界](../reports/teleop_long_diagnosis_20261207_211846/R4_fixed_phase_wrist_floor_030.json)

八条固定相位新版共完成 47,974 次往返提交，逐点核对为零超期，前向最长间隔为 31.64 ms。下表按 50 Hz 编码器同轴网格计算 p95。跃度用 2 Hz 四阶零相位 Butterworth 与七点三阶 Savitzky–Golay，线量单位 mm/s³，角量和关节向量单位 rad/s³。跟踪误差按两轮共同覆盖的原始 Quest 样本计算。每条都核对同一原始位姿、计划相位和排定动作时长，保留实机回位记录。各组仍是单轮配对。 [八条实机档案索引](../reports/teleop_long_diagnosis_20261207_211846/fixed_phase_review_all_eight_physical_index.json) · [录制分段](../reports/teleop_long_diagnosis_20261207_211846/eight_inferred_trajectories.json) · [原始 Quest 采集](../data/quest_20261207_211846_5phza_7_/session.json)

| 动作 | TCP 线／角／关节跃度 p95 变化 | 位置／转角 RMS，较早版 → 平滑版 |
|---|---:|---:|
| L1 | −6.5%／−4.1%／+0.6% | 2.456 mm／0.321° → 2.451 mm／0.320° |
| L2 | −19.2%／−32.4%／−31.2% | 1.815 mm／3.186° → 1.813 mm／3.186° |
| L3 | −40.9%／−42.2%／−39.6% | 1.526 mm／1.015° → 1.520 mm／1.035° |
| L4 | −12.8%／−8.4%／−9.7% | 1.756 mm／0.787° → 1.797 mm／0.792° |
| R1 | −2.5%／+0.3%／+3.5% | 1.589 mm／0.902° → 1.584 mm／0.899° |
| R2 | −0.2%／−8.2%／−8.6% | 3.062 mm／1.757° → 3.077 mm／1.770° |
| R3 | −13.1%／−21.3%／−19.0% | 1.066 mm／0.784° → 1.072 mm／0.797° |
| R4 | −20.2%／−18.5%／−20.5% | 3.708 mm／1.094° → 3.672 mm／1.091° |

这批在原空间 1:1 参考下完成限速整段回放。原录制动作仅 2.23–3.60 s，在本批速度限额下，即使允许 20 mm／10° 的跟踪容差，逐条物理时长下界仍为 4.37–26.60 s。完整原速在线和双臂同时长程遥操仍待验收。 [速度与容差下界](../reports/teleop_long_diagnosis_20261207_211846/eight_native_pose_tolerance_bounds.json)

用本轮逐点编码器误差和实测开销回灌 R1、R4 的局部位置修正。计划峰值分别由 6.55 降到 5.87 mm、由 12.08 降到 11.77 mm，保持原 Quest 相位和排定动作时长。R1 前向／回程最窄提交余量为 26.32／26.89 ms，R4 为 25.76／27.96 ms。两条的保守对侧间隙均大于 280 mm，反馈回灌零扫掠和前导越限，并通过各自的完整仿真往返。 [R1 回灌](../reports/teleop_long_diagnosis_20261207_211846/r1_tapered_tracking_refinement_screen/screen.json) · [R4 回灌](../reports/teleop_long_diagnosis_20261207_211846/r4_tapered_tracking_refinement_screen/screen.json) · [R1 仿真](../reports/teleop_long_diagnosis_20261207_211846/r1_tapered_tracking_refinement_screened_virtual/result.json) · [R4 仿真](../reports/teleop_long_diagnosis_20261207_211846/r4_tapered_tracking_refinement_screened_virtual/result.json)

局部修正版分别完成 8,296 和 5,680 点零运动往返，前向最窄准备余量为 32.86 和 32.45 ms。两臂 HOLD 仍分别指向最后一轮已核对回位的实机。局部修正收益待根据新路径的现场确认进行实机复验。 [R1 修正预演](../reports/teleop_long_diagnosis_20261207_211846/r1_tapered_tracking_refinement_readonly/result.json) · [R4 修正预演](../reports/teleop_long_diagnosis_20261207_211846/r4_tapered_tracking_refinement_readonly/result.json)

#### 按原录制重复动作验证实测顺滑度

从八条实机新旧配对中按原 Quest 序号还原 16 个重复动作。序号窗口为左闭右开，逐样本核对与实机对照使用的是同一份 Quest 时钟。每轮先在自身 50 Hz 物理时钟上计算跃度，再将结果对齐到两轮共同覆盖的原录制样本。各重复分开统计，当前仍来自每版一次完整实机往返。 [原始标记](../reports/teleop_long_diagnosis_20261207_211846/eight_inferred_repeats.json)

| 带宽 | TCP 线／角／关节跃度 p95 下降的动作数 | 三项都下降的动作数 |
|---|---:|---:|
| 2 Hz | 11／13／11 | 9／16 |
| 4 Hz | 10／11／13 | 7／16 |
| 8 Hz | 8／5／6 | 0／16 |

2 Hz 下，L2、L3、R3、R4 的两遍动作都在三项上下降。R1 两遍的 TCP 线跃度分别增加 4.8%、10.2%，R2 增加 1.8%、7.0%。按共同原始样本比较，16 个动作中最大的平移／转角 RMS 增量分别为 0.109 mm／0.036°。R4 的两遍 8 Hz 线跃度分别增加 9.2% 和 19.4%，下一轮可用两版原始 CAN 直接核对。 [R1 逐遍数据](../reports/teleop_long_diagnosis_20261207_211846/recorded_repeat_physical_comparison/R1.json) · [R2 逐遍数据](../reports/teleop_long_diagnosis_20261207_211846/recorded_repeat_physical_comparison/R2.json) · [R4 逐遍数据](../reports/teleop_long_diagnosis_20261207_211846/recorded_repeat_physical_comparison/R4.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
for clip in R1 R4; do
  python scripts/quest_research_metrics.py "$work/full_fixed_phase_best_${clip}_actual" \
    --full-path-qualification "$work/full_fixed_phase_best_${clip}_screen" \
    --output "reports/${clip}_复核指标.json"
  python scripts/quest_research_metrics.py "reports/${clip}_复核指标.json" \
    --fixed-phase-reference "$work/${clip}_measured_fixed_phase_error_components.json" \
    --repeat-labels "$work/eight_inferred_repeats.json" --quest-session data/quest_20261207_211846_5phza_7_ \
    --output "reports/${clip}_复核配对.json"
done
PYTHONPATH="$PWD/scripts${PYTHONPATH:+:$PYTHONPATH}" python "$work/l4_fixed_phase_lead_experiment.py"
```

#### 高频约束与双臂完整路径预筛

把固定相位平滑的筛选扩展到 2／4／8 Hz，要求三个带宽各自的三项计划跃度 p95 均保留在原预算内，同时检查峰值、速度和位姿误差。R1、R2、R4 的候选相比现用固定相位版，九项计划 p95 分别降低 2.7%–7.7%、3.6%–10.2%、7.1%–9.2%。三条通过各自实机档案的反馈与提交开销回灌，以及完整仿真往返。候选仍需零运动和实机配对。 [参数与候选](../reports/teleop_long_diagnosis_20261207_211846/right_repeat_multiband_fixed_clock/result.json) · [R1 仿真](../reports/teleop_long_diagnosis_20261207_211846/right_repeat_multiband_fixed_clock/R1_virtual/result.json) · [R2 仿真](../reports/teleop_long_diagnosis_20261207_211846/right_repeat_multiband_fixed_clock/R2_virtual/result.json) · [R4 仿真](../reports/teleop_long_diagnosis_20261207_211846/right_repeat_multiband_fixed_clock/R4_virtual/result.json)

依据双臂安装模型，把八条已验证单臂路径的目标和编码器逐点关节插值统一到支架坐标。逐网格计算相对两臂起始 HOLD 的扫掠上界，再从该网格对的起始距离扣除两侧扫掠。原录制两臂共有 23,443 个序号，Quest 采样时间逐个一致。四组有同时动作的窗口中，L1/R1、L2/R2、L3/R3 保守间隙下界分别为 40.45、14.87、40.98 mm，L4/R4 下界为 −24.75 mm，现有预筛无法证明后者有正间隙。若各臂的局部 Quest 相位均保持不快于已实机的计划，同一相位时钟的动作时长下界分别为 123.71、73.72、54.23、57.14 s。共同原录制部分最长的是 L3/R3，共 3.50 s。结果覆盖模型和已记录轨迹的插值，实际同步反馈、外物和线缆仍需核验。 [16 个组合的扫掠与时钟预筛](../reports/teleop_long_diagnosis_20261207_211846/full_route_dual_independent_phase_screen.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_qualified_retime.py "$work/fixed_phase_review_all_eight_physical_index.json" \
  --smooth-fixed-clock --preserve-smoothed-bands --clip R1 --clip R2 --clip R4 \
  --output reports/右臂固定相位多带宽筛选
python scripts/quest_bimanual_full_screen.py "$work/fixed_phase_review_all_eight_physical_index.json" \
  --session data/quest_20261207_211846_5phza_7_ --labels "$work/eight_inferred_trajectories.json" \
  --output reports/完整路径双臂预筛.json
```

用 `--pair L3 R3` 可生成一对离线共钟目标。两臂沿各自已验证的关节路径前进，按照共同原 Quest 时间定相位，在 50 Hz 时钟上检查关节增量、加速度、TCP 速度和整臂扫掠。54.24 s 的最快共钟在共有的原样本上，使右臂最差带宽跃度 p95 比归档路径高 35.6%。将共钟伸缩至 62.38 s 后，两臂的 TCP 线、角和最大单轴跃度 p95 在 2／4／8 Hz 均下降。8 Hz 下左臂下降 71.4%／55.6%／65.0%，右臂下降 26.1%／28.2%／13.8%。这部分降幅包含放慢时钟的影响。 [最快候选](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_full_synchronized_offline.json) · [共钟多带宽筛选](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_multiband_synchronized_offline.json)

62.38 s 版的前向目标峰值 TCP 速度为左／右 32.64／23.97 mm/s，最大单关节 13.00／9.50°/s。网格的独立相位间隙下界为 41.24 mm，适用于本次模型轨迹和起点。该输出仅作前向离线分析，完整同时回位、真实编码器、线缆和现场联锁尚待核验。现有实机双臂入口已验证的范围是每臂 TCP 距起点 25 mm。 [共钟同轴图](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_multiband_synchronized_offline.png)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_bimanual_full_screen.py "$work/fixed_phase_review_all_eight_physical_index.json" \
  --session data/quest_20261207_211846_5phza_7_ --labels "$work/eight_inferred_trajectories.json" \
  --pair L3 R3 --output reports/L3_R3_共钟多带宽筛选.json
```

#### L3/R3 完整往返与纯接收预演

共钟候选先用已归档的原轨迹重新核对每个关节目标。当前左／右 HOLD 和原起点的最大单关节差为 0.014°／0.012°，TCP 差为 0.136／0.072 mm。两臂经 0.60 s 五次曲线接回原进场点，动作末端驻留 0.80 s，按同一时钟沿进场和动作路径反向返回各自当前 HOLD。完整往返包含 10,220 对 50 Hz 目标，名义时长 204.38 s。TCP 距起点的共同检查上限为 175 mm，速度仍限 TCP 50 mm/s、单关节 20°/s。 [完整往返计划](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_full_roundtrip_passive_plan.json)

整臂扫掠的水平／向下／向上上界为左 171.71／72.16／92.51 mm，右 186.18／86.20／173.88 mm。对每个网格对分别用起始距离扣除各自最大位移，任意相对相位的名义间隙下界为 41.40 mm。把完整往返各网格的凸包投影到支架坐标轴，并计入相邻目标之间的关节弧长余量，最窄的末端网格对在横向仍相隔 164.86 mm。该界针对模型目标及其关节插值。完整路径的独立关节角盒仍无法证明实机分离，当前计划入口限纯接收预演和虚拟 SDK。 [支架坐标整臂扫掠](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_full_roundtrip_envelope.json) · [侧向同轴图](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_full_roundtrip_envelope.png)

旧预检用全臂最大扫掠扣除所有网格对中最小的起始距离，在连接 CAN 前拒绝计划。纯接收入口现可独立重算逐网格扫掠盒。匹配预演完成 10,220 对目标，两臂均没有发送或发送尝试，起止 HOLD 实测核对通过。50 Hz 预演的双臂候选准备时间 p95／最长为 5.05／9.06 ms，候选间隔 p95／最长为 21.68／26.91 ms。左／右编码器样本年龄 p95 为 7.27／7.88 ms，静止关节最大偏移为 0.008°／0.006°。 [旧预检记录](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_full_roundtrip_passive/result.json) · [完整纯接收往返](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_full_roundtrip_matched_passive/result.json)

用本轮纯接收时序配合八条单臂实机辨识的响应模型，0 和 6 ms 提交相位分别通过标称场景及增加 20 ms 反馈延迟的场景。四种情形均完成 10,220 对目标并通过 300 ms 回位验稳。把模拟关节误差换算为网格偏移后，扫掠盒间隙下界为 110.57–128.70 mm，覆盖模型样点及其关节线性插值。标称 6 ms 版使成对提交间隔 p95 从 21.68 降至 20.00 ms，计划到模拟编码器的右臂滞后估计从 40 增至 60 ms，左臂仍为 40 ms。延迟估计的分辨率为 20 ms。 [同批时序与反馈仿真](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_full_roundtrip_matched_response.json)

隔离虚拟 CAN 的 0／5 ms 两轮都完成全程往返，每轮每臂得到 40,880 条目标帧，两轮载荷摘要一致。九类停批注入均验证通过，覆盖反馈超龄、驱动故障、急停、超期、不完整 CAN 帧组及 SDK 短返回。模型余量和虚拟故障结果为全程实机提供准备证据，仍需可核验的实时双臂包络保护和现场验证。 [完整虚拟 SDK 往返与故障](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_full_roundtrip_virtual_sdk/result.json)

在预定前向和回程的最大单关节步进处另做六次虚拟故障注入，对应第 640 和第 7,141 对目标。右臂反馈过期时跳过右臂提交，右臂发送不完整时保留实发帧组及故障，两个情形均仅左臂得到 HOLD。两臂提交后触发 STOP 时，两臂均得到 HOLD。六次都在注入拍停批，未继续回放。 [在动故障注入和保持结果](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_full_roundtrip_active_faults/result.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_bimanual_full_roundtrip.py "$work/L3_R3_multiband_synchronized_offline.json" \
  --labels "$work/eight_inferred_trajectories.json" --output reports/L3_R3_往返计划.json
python scripts/quest_bimanual_full_roundtrip.py reports/L3_R3_往返计划.json \
  --inspect-envelope --output reports/L3_R3_网格包络.json
python scripts/quest_bimanual_preview.py reports/L3_R3_往返计划.json \
  --geometry certified --output reports/L3_R3_纯接收预演
python scripts/quest_bimanual_response.py compare "$work/bimanual_physical_eight_validated_response_fit.json" \
  reports/L3_R3_纯接收预演 --geometry certified --floor-ms 6 \
  --swept-envelope reports/L3_R3_网格包络.json --output reports/L3_R3_反馈仿真.json
python scripts/quest_bimanual_sdk_trial.py "$work/bimanual_physical_eight_validated_response_fit.json" \
  reports/L3_R3_纯接收预演 --full-route-analysis --output reports/L3_R3_虚拟SDK
python scripts/quest_bimanual_sdk_trial.py "$work/bimanual_physical_eight_validated_response_fit.json" \
  reports/L3_R3_纯接收预演 --full-route-analysis --active-faults-only --output reports/L3_R3_在动故障虚拟SDK
```

#### L3/R3 逐拍网格保护与长程准入

逐拍检查沿用两条单臂路线的方向停止限额。支架横向以 −32.46 mm 和 49.96 mm 为左、右两臂的边界，保留 82.43 mm 的模型间隔。对实测编码器、目标以及连接两者的关节线段检查整臂网格。线段检查用到网格顶点相对端点弦的二阶运动上界，覆盖检查点之间的插值。两个 CAN 组开始前都重新核对反馈年龄，第一帧截止时刻取编码器过期和组发送预算两者中较早的值。两次带保护的虚拟往返均结束回位，线段方向限额最小余量约为左 8.35 mm、右 8.76 mm。 [带保护的虚拟往返](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_envelope_guard_virtual_sdk/result.json)

第一次带保护的纯接收往返，把实机静止编码器和虚拟运动中的两个提交门同时用于计时。候选准备 p95／最长为 17.07／31.89 ms。沿用单臂实机记录的两组 SDK 最大用时 7.92 和 4.06 ms 后，余量无法覆盖整个往返。同一时序下虚拟提交在第 403 拍提前停批，该拍目标帧发送数为零。随后在启动阶段逐段验证固定目标，运行时只复用完全相同的目标点与有向线段，逐次读取反馈，几何复用只接受同一角度向量。 [原纯接收耗时](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_envelope_guard_passive/result.json) · [截期停批](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_envelope_guard_measured_clock_sdk/result.json)

完整长程准入须显式绑定网格包络、同批次网格保护预演、同一计划的虚拟 SDK 往返、实际设备限额、两路当前 HOLD 和 CPU 亲和性。首批实机资格使用一次 0 ms 共钟回放。独立短程入口仍使用原关节盒和原配对轮次。

固定目标几何复用配合绑定物理 P 核 4、12 后，重新完成 10,220 拍纯接收验收。候选准备 p95 为 12.32 ms，最长为 17.37 ms。计入 11.98 ms 的两路 SDK 总预算后，整轮最窄余量为 10.65 ms。候选准备完成间隔最长从 41.00 降到 30.87 ms。此对照同时更改了目标几何复用和 CPU 亲和性。 [优化后的纯接收往返](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_cached_guard_passive/result.json) · [同轴节拍图](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_cached_guard_timing.png)

优化后时序的两轮虚拟 SDK 均完成 10,220 对目标并核对回位。采用两臂实测最大 SDK 用时留作提交预算后，九类基准故障和六次在动故障验证均通过。真实控制器的匹配资格预演使用 0 ms 相位完成一轮，前后 HOLD 核验通过，测得准备 p95／最长为 13.10／20.08 ms，计入 SDK 预算的最窄余量为 7.95 ms。 [优化匹配虚拟往返](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_cached_guard_matched_sdk/result.json) · [在动故障](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_cached_guard_active_faults/result.json) · [实机资格](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_cached_guard_qualify/qualification.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
fit="$work/bimanual_physical_eight_validated_response_fit.json"
envelope="$work/L3_R3_full_roundtrip_envelope.json"
taskset -c 4,12 python scripts/quest_bimanual_preview.py "$work/L3_R3_full_roundtrip_passive_plan.json" \
  --geometry certified --mesh-envelope "$envelope" --virtual-feedback "$work/L3_R3_envelope_guard_virtual_sdk/result.json" \
  --output reports/L3_R3_带保护预演
python scripts/quest_bimanual_sdk_trial.py "$fit" reports/L3_R3_带保护预演 \
  --full-route-analysis --mesh-envelope "$envelope" --output reports/L3_R3_配对虚拟SDK
taskset -c 4,12 python scripts/quest_bimanual_live.py qualify \
  --passive reports/L3_R3_带保护预演/result.json --virtual reports/L3_R3_配对虚拟SDK/result.json \
  --fit "$fit" --mesh-envelope "$envelope" --execute-output reports/L3_R3_实机 \
  --output reports/L3_R3_实机资格
```

#### L3/R3 首次完整双臂实动

按匹配资格执行 0 ms 共钟相位一轮，完成 10,220 对目标和 81,760 条目标 CAN 帧，两臂各有一次速度设置。首末成对提交相隔 204.37 s，零超期、零次提交间隔超过 40 ms。成对提交间隔 p95／最长为 28.55／38.93 ms，完成提交的最窄截期余量为 10.71 ms，进入第一帧门的最窄余量为 7.18 ms。两臂末端驻留后同步回程，编码器核对回位并更新两份 HOLD。 [实机日志和回位资格](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_cached_guard_live/result.json) · [同轴对照图](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_cached_guard_physical_figures/paired_timing.png)

| 实测口径 | L3 左臂 can1 | R3 右臂 can0 |
| --- | ---: | ---: |
| 原 Quest 1:1 参考的活动段位置／转角 RMS | 1.324 mm／0.876° | 1.293 mm／0.812° |
| 下发目标的整轮位置／转角 RMS | 0.430 mm／0.179° | 0.447 mm／0.209° |
| 提交到原始 CAN 反馈的平移／转角时差估计 | 10／30 ms | 30／25 ms |
| 回程前驻留内最大 TCP 位移 | 0.033 mm | 0.199 mm |
| 回位 TCP／最大单关节误差 | 0.005 mm／0.005° | 0.038 mm／0.004° |
| 实机整臂线段最小方向余量 | 8.16 mm | 8.57 mm |

两臂分别采集 179,913 帧原始关节反馈，组间隔中位数约 5.0 ms。按每臂原录制活动相位划窗，原始 CAN 重建到 50 Hz 后，以零相位四阶 Butterworth 配合七点三阶 Savitzky–Golay 估计跃度。8 Hz 下左／右的 TCP 线跃度 p95 为 6,555／6,824 mm/s³，角跃度为 18.22／24.17 rad/s³，关节跃度为 22.35／27.74 rad/s³。时差扫描按 5 ms 插值步长给出。 [实机指标](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_cached_guard_physical_metrics/metrics.json) · [左臂原始 CAN 指标](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_cached_guard_can1_physical_native_metrics.json) · [右臂原始 CAN 指标](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_cached_guard_can0_physical_native_metrics.json)

用实机日志离线重建了每一拍成对提交时刻。首组前准备和两组间的反馈及几何检查，对提交间隔方差的协方差归因分别为 68.3% 和 23.6%。以实测耗时作保守回灌，固定 4 或 6 ms 相位在原排列中保持 28.55 ms 的 p95，同时压缩截期余量。8 和 10 ms 的试验相位均未通过全程回灌。保留已实测的 0 ms，后续优先核对两处几何和反馈开销。 [实机时序复建与相位扫查](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_guarded_real_pacing_comparison.json)

#### L3/R3 编码器网格位移证书

用首次双臂实动的 10,220 对目标和两处提交门记录的编码器角度，依次重放直接网格检查和位移证书检查。证书只从刚做过完整几何检查的姿态计算顶点位移上界。各方向的检查余量扣除该上界，证书覆盖不足或插值余量不足时重新求精确网格。碰撞检测、编码器读取、反馈年龄限额和两臂方向限额保持原值。 [旧实机同轨几何回灌](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_margin_certificate_benchmark.json)

在同一物理 P 核对同一批角度测量，几何计算 p95 从 1.655 降至 0.482 ms，最长从 3.125 降至 1.951 ms。左／右完整网格求值次数从 21,403／23,409 降至 863／512，另有 13／6 次线段检查回退到直接几何。这里计时覆盖几何检查，实机 CAN 提交时间和宿主等待在独立往返上验证。证书报告的余量是保守下界。用实际位置对照最窄几何净空时，采用同批角度直接网格求值的口径。

用 `python scripts/quest_bimanual_envelope.py reports/teleop_long_diagnosis_20261207_211846/L3_R3_cached_guard_live --output reports/L3_R3_网格计算对照.json` 可复算。实机复验前用两臂最新的回位档案重建进场和回程，按原 Quest 时间重算的活动段保持一致。

新计划的纯接收时序测试完成 10,220 对目标。两组预演均使用 P 核 4、12，同一活动段目标和两路虚拟编码器提交门。启用位移证书后，候选准备 p95 从 12.32 降至 2.35 ms，最长从 17.37 降至 11.64 ms，准备完成间隔 p95 从 23.84 降至 20.77 ms。以各臂单臂实机 SDK 最大用时留预算，最窄剩余时间为 16.38 ms。 [带证书的完整预演](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_margin_certificate_guard_passive/result.json) · [同轴准备时序图](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_margin_certificate_passive_comparison.png)

#### L3/R3 位移证书实机对照

沿用 50 Hz、0 ms 分臂相位、相同的 3,120 对活动段关节目标和原 Quest 相位。新版从上轮核对后的 HOLD 接入，进出场起点随实测姿态重建。两轮各完成 10,220 对目标，首末提交都约 204.38 s，均无超期及超过 40 ms 的间隔。两臂实时完整网格求值合计从 58,449 降至 1,366 次。以新版同一批编码器角度重算完整网格，左／右整臂线段最小方向余量分别为 8.19／8.60 mm。新版回位的 TCP／最大单关节误差为左臂 0.026 mm／0.005°、右臂 0.017 mm／0.003°。 [匹配实机资格](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_margin_certificate_qualify/qualification.json) · [实机批次与回位](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_margin_certificate_live/result.json) · [精确几何复算](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_margin_certificate_physical_envelope_recheck.json)

| 实测项 | 完整网格 | 位移证书 |
| --- | ---: | ---: |
| 成对提交间隔 p95／最长 | 28.55／38.93 ms | 25.36／32.78 ms |
| 调度到两臂提交完成 p95 | 16.90 ms | 12.58 ms |
| 完成提交最窄截期余量 | 10.71 ms | 22.27 ms |
| 左右 SDK 返回时差 p95 | 4.30 ms | 4.73 ms |
| L3 原 1:1 参考位置／转角 RMS | 1.324 mm／0.876° | 1.308 mm／0.866° |
| R3 原 1:1 参考位置／转角 RMS | 1.293 mm／0.812° | 1.273 mm／0.797° |
| L3 原始 CAN 平移／转角时差估计 | 10／30 ms | 10／30 ms |
| R3 原始 CAN 平移／转角时差估计 | 30／25 ms | 30／30 ms |
| L3／R3 回程前驻留内最大 TCP 位移 | 0.033／0.199 mm | 0.088／0.244 mm |

原始关节 CAN 帧组间隔中位数约 5 ms。沿用共同活动相位、50 Hz 重采样和同一求导滤波，8 Hz 下 R3 的 TCP 线跃度 p95 下降 6.1%（6,824 至 6,408 mm/s³），角跃度下降 16.6%（24.17 至 20.14 rad/s³），关节跃度下降 12.5%（27.74 至 24.27 rad/s³）。L3 同组三项变化均小于 1%。2 Hz 下两臂线跃度分别增加 2.8% 和 2.3%，R3 关节跃度增加 7.9%。表中的反馈时差采用 5 ms 插值步长，从 SDK 返回算起。本对照验证了限速回放的提交时序和原始反馈，原速现场遥操的端到端时差另行验证。 [实机指标对照](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_margin_certificate_physical_comparison.json) · [同轴图](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_margin_certificate_physical_figures/paired_timing.png) · [左臂原始 CAN](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_margin_certificate_can1_native.jsonl) · [右臂原始 CAN](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_margin_certificate_can0_native.jsonl)

同一批实机也按原 Quest 样本等权比较。先在各自 50 Hz 实测时间轴求导，再用排定的录制相位映射到共同原始样本。共有左 321 个、右 322 个样本。8 Hz 下，L3 的 TCP 线／角／关节跃度 p95 分别变化 +5.0%／−0.4%／+2.6%，R3 分别变化 −2.2%／−16.7%／−0.8%。同一轮的 50 Hz 时间权重和原始样本权重会给出不同的 p95，调速对照使用原始样本权重。另按相同相位分解计划、提交时间与编码器误差，L3／R3 的提交时间分量位置 RMS 为 0.113／0.179 mm。 [L3 原样本对照](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_margin_certificate_can1_matched_quest_phase_native.json) · [R3 原样本对照](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_margin_certificate_can0_matched_quest_phase_native.json) · [三段误差及逐相位反馈](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_margin_certificate_source_phase_tracking/metrics.json)

#### 其余双臂组合的整段离线检查

以已验收的单臂轨迹为输入，用每个连杆在支架坐标下的包围盒同时覆盖计划和原实机编码器插值。L1/R1、L2/R2、L4/R4 的整臂横向分隔下界分别为 126.73、198.94、199.94 mm。评估覆盖各自已归档的网格轨迹和任意相对相位。 [现场坐标扫掠对照](../reports/teleop_long_diagnosis_20261207_211846/other_long_pairs_independent_stage_screen.json)

保留录制中的双手相对时间后，L2/R2 的共同手持时段为 2.36 s，已找到 79.26 s 的限速共钟动作。L4/R4 的共同手持时段为 1.45 s，已找到 60.00 s 的共钟动作。两组的计划跃度均通过原版 2／4／8 Hz 门槛。L2/R2 左右腕轴范围和 TCP 半径采用各自既有资格，R4 延续本臂 285 mm TCP 半径和向上 300 mm 软件停止阈值。以上为离线结果。 [L2/R2 共钟计划](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_multiband_synchronized_offline.json) · [L4/R4 共钟计划](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_multiband_synchronized_offline.json)

L4/R4 已生成 10,757 对目标的完整离线往返，最小支架扫掠盒间隔为 199.94 mm。R4 计划向上扫掠上界 278.97 mm。L2/R2 在沿用各臂不同的七轴和 TCP 限额时，完成 14,168 对目标、283.34 s 的离线往返检查，其中左／右 TCP 离起点最大 204.63／123.26 mm，左／右最大腕轴偏移 58.02／58.13°。L2/R2 的双臂实机资格需绑定两份逐轴限额。L1/R1 保留 0.10 s 的原同时持键段后，共钟动作段为 142.28 s。 [L4/R4 完整计划](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_full_roundtrip_passive_plan.json) · [L2/R2 逐轴往返分析](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_per_arm_full_roundtrip_analysis.json) · [L1/R1 共钟计划](../reports/teleop_long_diagnosis_20261207_211846/L1_R1_multiband_synchronized_offline.json)

L4/R4 从 L3/R3 实机回位后登记的 HOLD 重新生成进场与回程，活动段关节目标和原始相位逐点一致。完整纯接收预演通过 10,757 对目标，两臂发送与发送尝试均为零。50 Hz 候选准备 p95 为 4.60 ms，最长 10.61 ms，候选间隔 p95 为 21.72 ms，最长 29.48 ms。固定支架坐标下的名义整臂扫掠盒间距下界为 199.94 mm。新版左／右整臂向上扫掠上界为 158.13／278.96 mm。 [按最新 HOLD 的往返](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_margin_certificate_plan.json) · [名义扫掠盒](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_margin_certificate_envelope.json) · [纯接收往返](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_margin_certificate_passive/result.json)

L4/R4 的回程单独做了两类离线对照。均匀缩放原路的 1.5 倍试验把回程从 142.88 缩至 107.16 s，左臂最大带宽 p95 比值达到 2.16，未通过跃度门槛。另一版把 R4 回程开头的 2,127 个完全相同目标移到回位后的 HOLD。按计划 FK，R4 回程首次移动 1 mm 的时间从 43.34 s 提前到 0.80 s。0.8 s 同步驻留、所有移动目标及相邻节拍逐点保留。独立相位整臂扫掠盒间隔仍为 199.94 mm。 [均匀回程时钟试验](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_uniform_return_offline_screen.json) · [移除前缀等待计划](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_independent_holds_offline_plan.json) · [回程同轴图](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_independent_holds_offline.png)

同时裁去中途完全相同的目标后，双臂计划回程由 142.88 缩至 110.36 s，每段中途 HOLD 仍保留至少 300 ms。以同一组移动目标比较，两臂 2／4／8 Hz 线、角和关节跃度 p95 的最大增幅为 0.77%，峰值单关节加速度保持一致。通过整段碰撞、速度、加速度和独立相位扫掠盒复核。优化回程需要独立的匹配预演和实机复测。 [紧凑回程计划](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_compact_return_offline_plan.json) · [同目标动力学对照](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_compact_return_offline_dynamics.json) · [扫掠盒](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_compact_return_offline_envelope.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_bimanual_return_retime.py "$work/L4_R4_margin_certificate_plan.json" \
  --independent-holds --trim-intermediate-holds --output reports/L4_R4_分臂回程计划.json
python scripts/quest_bimanual_full_roundtrip.py reports/L4_R4_分臂回程计划.json \
  --inspect-envelope --output reports/L4_R4_分臂回程包络.json
```

L3/R3 回程另行试验了均匀伸缩原关节路径，前向目标、转向前驻留及双臂验稳规则固定。按 1.5 倍时间倒放的计划回程为 101.80 s，原五次曲线回程为 135.72 s。超过 1 mm 的首次回程位移，左／右由回程开始后 25.46／13.36 s 提前到 4.98／0.84 s。逐点速度、加速度和几何检查通过，在共同回程路径位置上比较的多带宽跃度 p95 最大比值为 0.933。本轮实机几何证书对照仍用原回程，均匀伸缩版本留作独立复验。 [回程离线筛选](../reports/teleop_long_diagnosis_20261207_211846/L3_R3_uniform_return_offline_screen.json)

L1/R1 完整离线往返包含 23,390 对目标，支架横向扫掠盒间隔下界为 161.69 mm。两臂计划整臂水平／向下／向上扫掠为 189.96／87.96／71.52 mm 和 186.84／86.16／93.72 mm。采用同样的静止目标裁剪，计划回程从 311.32 缩至 197.10 s。以上计划以 L4/R4 复测前的 HOLD 为起点，实机资格预演前需按新 HOLD 重新接续。 [L1/R1 初步完整往返](../reports/teleop_long_diagnosis_20261207_211846/L1_R1_margin_certificate_preliminary_plan.json) · [L1/R1 紧凑回程](../reports/teleop_long_diagnosis_20261207_211846/L1_R1_compact_return_preliminary_plan.json)

#### L4/R4 首次完整双臂实动

两轮隔离虚拟 SDK 分别完成 10,757 对目标，九类起始故障和六类在动故障测试通过。绑定双臂当前 HOLD 和旧回程的实机资格预演完成同样点数，候选准备 p95 为 1.80 ms，最长 25.97 ms，计入两组预留 SDK 用时后最窄余量 2.05 ms。0 ms 相位实机首末提交相隔 215.12 s，完成 10,757 对目标，零次超期、零次超过 40 ms 的间隔，成对提交间隔 p95／最长为 21.82／29.78 ms，最窄完成余量 23.13 ms。两臂均通过回位复核，保存各自新的 HOLD。 [在动故障验证](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_margin_certificate_active_faults/result.json) · [实机资格](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_margin_certificate_qualify/qualification.json) · [实机日志](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_margin_certificate_live/result.json) · [实机同轴图](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_margin_certificate_physical_figures/paired_timing.png)

| 实测口径 | L4 左臂 can1 | R4 右臂 can0 |
| --- | ---: | ---: |
| 单臂到双臂的共有原 Quest 样本 | 243 | 243 |
| 单臂到双臂的位置 RMS | 1.801 → 1.159 mm | 3.672 → 3.664 mm |
| 单臂到双臂的转角 RMS | 0.794 → 0.632° | 1.091 → 1.089° |
| 单臂到双臂的位置峰值 | 3.124 → 3.677 mm | 12.084 → 12.072 mm |
| 双臂 SDK 返回到原始反馈的平移／转角时差 | 30／50 ms | 30／30 ms |
| 双臂回程前驻留最大 TCP 位移 | 0.295 mm | 0.011 mm |
| 双臂实机回程开始至首次移动 1 mm | 9.94 s | 43.38 s |
| 双臂回位 TCP／最大单关节误差 | 0.014 mm／0.002° | 0.033 mm／0.003° |

两臂各记录 185,057 帧原始关节 CAN，时间扫描用 5 ms 插值步长。R4 的 242 个共有样本按 2 Hz 分析，双臂版 TCP 线／角和关节向量跃度 p95 分别下降 11.3%／2.8%／6.1%。8 Hz 下线跃度下降 1.0%，角和关节向量跃度分别增加 4.9%、6.4%。双臂使用各自原始相位的共钟时序，两组活动时长不同。R4 实机位置峰值处，计划、提交时差与编码器跟踪沿总误差方向的分量约为 12.015、0.005 和 0.095 mm。活动段的后续改进优先检查该原始相位的几何与计划误差。 [共同原样本跟踪](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_margin_certificate_single_vs_paired_tracking.json) · [R4 原始 CAN 跃度对照](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_margin_certificate_R4_single_vs_paired_native.json) · [左臂原始 CAN](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_margin_certificate_can1_native.jsonl) · [右臂原始 CAN](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_margin_certificate_can0_native.jsonl)

按 500 对目标的连续窗拆分时序，前 170 s 的成对提交间隔 p95 为 20.31–20.59 ms，之后回程为 24.10–25.81 ms。第一组提交前和两组间检查分别占整轮间隔方差的 42.4% 和 22.8%。用本轮实际测得的检查和 SDK 耗时，紧凑回程在 0 ms 下的六个时间偏移回灌均通过，最窄模拟截期余量为 17.75 ms。4／6 ms 相位在同一回灌中使余量分别缩小 4／6 ms，最长间隔保持 29.78 ms。紧凑回程的首轮匹配预演沿用 0 ms。 [分窗时序](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_physical_clock_windows.json) · [实机耗时回灌](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_physical_clock_replay.json)

#### L4/R4 紧凑回程截期停批与原路回位

紧凑回程的 9,131 对目标通过带保护的纯接收预演、两轮隔离虚拟往返、九类基准故障和六类在动故障。实机资格预演的候选准备 p95／最长为 6.31／15.37 ms，计入两组 SDK 预算后最窄余量 12.65 ms。首次启动采集时 CAN `0x262` 在套接字队列中先到，采集进程在运动入场前退出。采集器现在同时按标准帧类型和关节帧 ID 检查收到的帧。两侧重新就绪后实机提交 713 对目标，第 714 对在发帧前被截期联锁拦截。左右各核对四帧 HOLD，并锁存软件 STOP。 [实机资格](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_compact_return_after_live_qualify/qualification.json) · [采集启动日志](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_compact_return_after_live_can0_native.log) · [停批日志](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_compact_return_after_live_live/result.json)

第 713 对右臂 SDK 返回比其排定时刻晚 33.45 ms。第 714 对右臂需要 14.74 ms 的最小提交间隔，最早放行时刻变为其排定时刻后 28.19 ms。共享放行加上两臂 11.98 ms 预算超过 40 ms 截期 0.17 ms。此前完整基准在第 713 对右臂返回只晚 1.44 ms。末八对的右臂编码器提交门年龄为 3.22–9.96 ms，原故障记录的本拍 `transfers` 为空。使用故障前 713 对的阶段耗时回灌，同一原路径只改成分臂放行时，六个偏移均出现截期停止。 [截期同轴图](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_compact_incident_timing.png) · [故障时间轴和回灌](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_compact_return_speed_pacing_incident_analysis.json) · [故障右臂原始 CAN](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_compact_return_after_live_can0_native_retry.jsonl)

五秒被动复核每臂各取得 237 个新样本，距各自记录的故障 HOLD 最大关节差为左 0.007°、右 0.006°。从故障 HOLD 到最后已下发点的 TCP 桥接距离约为左 0.027 mm、右 1.316 mm，随后按已下发的前向点逐段倒序回位。回位沿用原方向和支架横向联锁，TCP／单关节限速为 10 mm/s／5°/s。5,006 对目标的匹配零运动与三类在动虚拟故障验证通过后，实机完成 100.09 s 单程，零超期。左右实测下发峰值速度为 6.30／8.86 mm/s，回位误差为 0.037／0.036 mm，最大单关节误差为 0.004／0.006°。STOP 文件签名保持一致。 [被动编码器核对](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_compact_return_after_live_live/passive_feedback_after_stop.json) · [回位资格](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_compact_return_after_live_retrace_readonly/qualification.json) · [回位实测](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_compact_return_after_live_retrace_live/verified_return_metrics.json)

把故障时序用于速度余量比较，全局时间放慢到 1.5 倍时，两种放行方式各通过六个偏移。把计划逐点所需的最小提交间隔控制在约 14 ms，局部伸缩使运动前段由 71.44 增至 74.42 s，回程由 110.36 增至 110.38 s。配合分臂放行时通过六个偏移，最窄模拟截期余量 9.21 ms。13 ms 版前段 77.54 s，最窄余量 14.61 ms。两版需通过精确路径几何、匹配零运动和实机验证。 [全局速度余量比较](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_incident_guarded_pacing_reserve_screen.json) · [局部速度余量比较](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_incident_local_speed_reserve_screen.json)

#### L4/R4 局部步进速度余量

在故障回位后的编码器 HOLD 重建 L4/R4 往返。分开重采样进场、录制活动段和回程，保留 0.8 s 转向驻留、原路径端点和 Quest 相位。重新计算实际 FK 步进和碰撞几何后，14 ms 版共 9,282 对、185.62 s，最大逐点最低提交间隔 13.999 ms，模型支架横向间隔下界 199.94 mm。把停批前实际测得的两次提交门间隔和两个 SDK 用时逐拍回灌，在相同的 40 ms 截期和 7.92／6 ms SDK 预算下，六个偏移均完成了隔离虚拟往返。该试验使用假定的 2.0／0.8／0.8 ms 零运动准备与检查用时，实机准入使用匹配的纯接收时序。 [14 ms 计划](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_pacing_after_retrace_14ms_plan.json) · [六种故障时序偏移](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_pacing_after_retrace_14ms_offline_per_arm_sdk/result.json)

按两轮都覆盖的原 Quest 样本重算 50 Hz 计划跃度。8 Hz 下 L4 的 TCP 线／角和最大单关节跃度 p95 分别下降 39.0%／36.2%／36.9%，R4 分别变化 −1.2%／−2.6%／+5.7%。两臂的位置 RMS 变化均低于 0.001 mm。 [同相位计划对照](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_pacing_after_retrace_14ms_matched_active_offline.json)

带移动反馈回灌的匹配纯接收完成全部 9,282 对候选，准备到两臂检查完成的 p95 为 6.19 ms，最长 14.81 ms。拆分的准备、第一道门和第二道门 p95 分别为 2.06、1.89 和 2.10 ms。用该次实际测时重算虚拟 SDK，分臂放行在六个故障时序偏移均完成 9,282 对目标，最长虚拟成对间隔为 34.18 ms。九类基准故障与六类在动故障均通过。13 ms 版也已通过几何编译，计划多 3.52 s。相较 14 ms，8 Hz 下 L4 三项计划跃度 p95 均下降约 10%–15%，R4 最大单轴下降 6.17%、TCP 线跃度增加 6.63%。 [匹配纯接收](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_pacing_after_retrace_14ms_guard_passive/result.json) · [匹配虚拟 SDK](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_pacing_after_retrace_14ms_matched_virtual/result.json) · [13 与 14 ms 计划对照](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_pacing_after_retrace_13ms_vs_14ms_offline.json)

14 ms 版完成全部 9,282 对实机目标，两臂均复核回位。和首轮完整双臂回放相比，首末提交从 215.12 s 缩至 185.62 s，少 29.50 s。两轮均零超期、零次超过 40 ms。成对间隔 p95 从 21.82 增至 25.29 ms，最长从 29.78 增至 36.52 ms。新版左／右回位 TCP 误差为 0.029／0.033 mm，最大单关节误差为 0.003／0.006°。R4 从进入回程到编码器位姿离转向驻留位置首次超过 1 mm 的时间由 43.38 s 缩至 0.84 s，L4 约为 9.93 s。该指标衡量自动回程的静止等待。 [资格](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_pacing_after_retrace_14ms_qualify/qualification.json) · [实机](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_pacing_after_retrace_14ms_live/result.json) · [整轮同轴图](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_pacing_after_retrace_14ms_physical_figures/paired_timing.png)

每臂按两轮共同覆盖的 243 个原 Quest 样本比较。L4 平移／转角 RMS 从 1.159 mm／0.632° 降至 0.968 mm／0.543°，平移峰值从 3.68 降至 1.96 mm。R4 平移／转角 RMS 从 3.664 mm／1.089° 变为 3.692 mm／1.094°，峰值仍约 12.08 mm。用原始 CAN 在 50 Hz 栅格上做七点三次 Savitzky–Golay 求导和四阶零相位 Butterworth 滤波，L4 在 2 Hz 的 TCP 线／角及关节向量跃度 p95 分别下降 29.1%／18.9%／20.8%。三项单位分别为 mm/s³、rad/s³、rad/s³。8 Hz 下 L4 三项变化为 +2.4%／+3.2%／−8.8%，R4 为 +8.1%／+4.5%／+7.8%。SDK 返回至原始编码器的平移／转角时差估计在 L4 从 30／50 ms 变为 30／30 ms，R4 两版均为 30／30 ms。全程 50 Hz、1:1 路径按限速重定时，时差估计的起点为 SDK 返回。 [完整指标](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_pacing_after_retrace_14ms_physical_comparison.json) · [相位同轴图](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_pacing_after_retrace_14ms_physical_comparison.png) · [左路原始 CAN](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_pacing_after_retrace_14ms_can1_native.jsonl) · [右路原始 CAN](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_pacing_after_retrace_14ms_can0_native.jsonl)

两版各有一轮。14 ms 版作为往返更快且 L4 低频更平顺的实测候选。R4 高频指标仍以首轮完整双臂回放为比较基准，后续在同一路径上验证提交节拍。

14 ms 版在原 Quest 相位约 0.355 s 的 R4 平移峰值为 12.11 mm。沿总误差方向分解，计划、提交时差和编码器跟踪分别贡献 12.027、0.004、0.083 mm。该峰值仍需从路径约束与规划处理，后续下发节拍对照单独考察高频跃度。 [同轴误差分解](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_pacing_after_retrace_14ms_physical_metrics/metrics.json)

保持 14 ms 版目标不变，在已测右臂安全检查耗时之后模拟等待到周期内 12 ms 再提交。用原始反馈年龄和 SDK 预算检查六个相位偏移，六个均通过，最窄截止余量 5.85 ms。右臂指令的 8 Hz TCP 线跃度 p95 由 2,814 降到 608 mm/s³。旧版实机的同项指令指标约为 212 mm/s³。改用 13 ms 路径时，右臂 12 ms 放行的模拟值为 530 mm/s³，最窄余量 12.53 ms。该仿真在零等待设置下逐点重建实测返回时刻，可用于筛选下发时钟。编码器效果和等待期间的实时反馈及联锁检查仍需验证。 [放行位置与余量](../reports/teleop_long_diagnosis_20261207_211846/L4_R4_pacing_after_retrace_14ms_after_guard_dispatch_screen.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
run="$work/L4_R4_pacing_after_retrace_14ms"
python scripts/quest_bimanual_deadline.py "${run}_live" "${run}_plan.json" \
  "$work/L4_R4_pacing_after_retrace_13ms_plan.json" --completed \
  --after-guard-floor-ms 0 8 --after-guard-floor-ms 0 12 --after-guard-floor-ms 0 16 \
  --output reports/L4_R4_after_guard_schedule_compare.json
```

#### L2/R2 共钟逐臂范围

L2/R2 双臂计划复制已完成单臂往返的两份现场确认，逐臂绑定原资格、原始起点、已执行计划与确认摘要。左／右 TCP 半径分别为 300／125 mm。两臂 J1–J4 各限 30°，左 J5–J7 限 60°／40°／60°，右限 60°／46°／47°。预检及逐拍保护同时核对新 HOLD 和原资格起点。紧凑回程使计划从 188.36 缩至 165.96 s，完整 13,048 对目标已通过隔离虚拟往返和前向／回程六类在动故障。零运动需从最新归档 HOLD 重新接续。 [逐臂计划](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_wrist_scoped_compact_preliminary_plan.json) · [隔离虚拟结果](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_wrist_scoped_compact_staged_virtual/result.json)

从复核后的双臂 HOLD 重建的首轮纯接收在 11,246 对候选后停止，左臂七关节驱动帧的墙钟报告年龄同时达到 645–647 ms，控制器和夹爪仍在 3 ms 内。距上一个完整候选约 19.3 ms；首次停批时未同步记录墙钟变化。双臂检查改用同一帧在接收时映射的单调时钟计算反馈年龄，仍使用 200 ms 启动与运行保护。注入墙钟跳变的测试验证新鲜驱动帧继续有效，并在单调时钟上达到原超龄门槛时拦截。重跑完成 13,048 对候选，零发送和发送尝试，初末 HOLD 核对通过，成对候选间隔 p95／最长为 21.99／27.73 ms。同期双路原始驱动帧最长间隔为 117.09／118.44 ms，未观察到 50 ms 以上的墙钟突变。 [首轮停批](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_wrist_scoped_after_retrace_passive/result.json) · [完整只读回放](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_wrist_scoped_after_retrace_passive_clock_checked/result.json) · [原始接收时钟](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_wrist_scoped_after_retrace_passive_feedback_clock_summary.json)

匹配本次完整纯接收后，L2/R2 两轮隔离虚拟 SDK 均完成 13,048 对目标，九类故障逻辑通过。另用 L4/R4 完整轮与停批轮的测得开销，对 L2/R2 和 L1/R1 做时序交叉回灌。故障时序下两组分臂放行各通过六个偏移，最窄模拟余量分别为 12.85 和 11.10 ms。共享放行在该时序下两组均出现截期停止。该结果用于选择各组后续匹配资格的放行方式。 [L2/R2 匹配虚拟往返](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_wrist_scoped_after_retrace_seed_virtual_clock_checked/result.json) · [另外两组时序回灌](../reports/teleop_long_diagnosis_20261207_211846/L1_R1_L2_R2_shared_pacing_stress_offline.json)

再回灌 L4/R4 14 ms 版最新实机耗时后，L2/R2 原分臂计划通过六个偏移，最小模拟余量为 12.13 ms。L1/R1 原分臂计划通过四个偏移，需要先增加局部速度余量。L2/R2 从这次实机回位后的 HOLD 重建，计划仍为 13,048 对目标。 [最新物理时序交叉回灌](../reports/teleop_long_diagnosis_20261207_211846/L1_R1_L2_R2_cross_replay_latest_physical_cost.json) · [最新起点往返计划](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_wrist_scoped_after_per_arm_L4_plan.json)

更新起点后的第二次纯接收完整通过 13,048 对，发送及发送尝试均为零，起止 HOLD 核对通过。隔离 SDK 随后在第 16 对拦住右臂首帧。它使用的右臂 J2 参考为 1.4876052079985869 rad，按 SDK 运算顺序换算恰好是 85233.5 个千分之一度，舍入为 85234，旧守卫受浮点运算顺序影响预期 85233。扫描整条更新路径只找到这一处差异。守卫现采用与 SDK 相同的运算顺序并保留精确帧载荷校验，原关节路径保持原样。 [最新起点只读核对](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_wrist_scoped_after_per_arm_L4_passive_retry/result.json) · [隔离 SDK 拦截证据](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_wrist_scoped_after_per_arm_L4_seed_virtual/result.json)

修正后同一计划完成两轮各 13,048 对隔离 SDK 往返，九类故障处置通过。 [修正后隔离 SDK](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_wrist_scoped_after_per_arm_L4_encoding_seed_virtual/result.json)

带移动反馈的匹配零运动和六个偏移的 13,048 对虚拟往返均通过，九项基准与六项在动故障处置通过。现场资格的最慢准备耗时为 17.69 ms，计入两臂 SDK 预算后剩余 8.39 ms。 [匹配零运动](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_wrist_scoped_after_per_arm_L4_guard_passive/result.json) · [匹配虚拟验证](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_wrist_scoped_after_per_arm_L4_matched_virtual/result.json) · [现场资格](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_wrist_scoped_after_per_arm_L4_qualify/qualification.json)

实机提交 3,101 对后在前向首道检查触发截期联锁。最慢已提交成对间隔为 39.31 ms。被拒拍在周期开始后 26.157 ms 完成首道检查，晚于为两组 SDK 预留 13.92 ms 后的允许时刻 0.077 ms。该拍两侧发送尝试为零，双臂执行 HOLD 并锁存 STOP。左／右 TCP 距原试验起点 179.42／77.45 mm，距最后实发目标 0.085／0.074 mm。被动复核每臂 246 个新样本，距记录 HOLD 最大单关节差均为 0.006°。 [停批记录](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_wrist_scoped_after_per_arm_L4_live/result.json) · [首道检查时序](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_wrist_scoped_after_per_arm_L4_pre_submit_gate_diagnosis.json) · [被动反馈复核](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_wrist_scoped_after_per_arm_L4_live/passive_feedback_after_stop.json)

单程回位入口核对首道检查已超过截期预算、该拍无任何 SDK 转交、已下发前缀和两路 HOLD 均有完整记录。回位反向使用已下发目标，继续从原双臂及各自单臂验收起点核对逐轴与 TCP 边界。现场开始时单独核对事故 HOLD，原网格边界保留，实际速度上限为 TCP 10 mm/s 和单关节 5°/s。 [回位实现](../scripts/quest_bimanual_recovery.py)

低速回位通过 15,505 对零运动及实机单程，实机首末提交相隔 310.09 s，最长间隔 33.54 ms，零超期。实发目标按提交间隔计算的 TCP 峰值左／右为 7.54／8.81 mm/s，最大单关节峰值为 4.51／4.62°/s。末态复核左／右 TCP 距原起点 0.004／0.057 mm，最大单关节差 0.003／0.007°。原 STOP 的文件签名一致。 [回位资格](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_wrist_scoped_after_per_arm_L4_retrace_readonly/qualification.json) · [真机回位](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_wrist_scoped_after_per_arm_L4_retrace_actual/verified_return_metrics.json)

后续双臂审计逐拍记录唤醒、初次反馈检查、路径准备和各臂下发前的反馈复核与截止时刻。即使首道检查超期且没有 SDK 转交，停批记录也保留已完成的阶段，供进一步区分主机唤醒、路径检查和最新反馈校验的耗时。

500 µs 量级的几何复算和现场纯接收把两部分开销分开测量。将两道检查记录的实际移动编码器和已提交目标按 A/B/B/A 复算，共 3,101 对。预存精确目标网格余量把两轮几何总耗时 p95 从 0.518–0.529 ms 降至 0.502–0.503 ms，首道检查 p95 从 0.139–0.141 ms 增至 0.378–0.380 ms。运行配置继续使用原动态证书。保持原 STOP 和当前 HOLD，再按 50 Hz 每拍各读取两臂三次作纯接收对照，18,606 次读取均完成，最慢一拍 2.294 ms，两路发送及发送尝试为零。该对照覆盖静止的真实 CAN 反馈。移动几何、SDK 提交和线程竞争同时出现时的停顿仍需用分段审计定位。 [网格复算](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_recorded_prefix_mesh_cache_ab.json) · [纯接收时序](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_hold_live_receive_stage_probe.json) · [停批同轴图](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_physical_first_gate_deadline.png)

带移动反馈回灌的零运动前缀中，首道检查从规定周期起点计 p95 为 1.75 ms、最长 5.80 ms，同一段实机已提交拍为 7.08 和 20.57 ms。零运动模拟使用实机静止反馈和模型移动几何。该轮唤醒最长 3.57 ms，两道检查总墙钟耗时中未计入控制线程 CPU 的最大差为 3.25 ms。下一轮实机审计也在每段采集控制线程 CPU 时间，以便把实际计算开销和线程等待区分开。 [两类前缀分段统计](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_first_3101_shadow_stage_diagnostic.json)

完整带移动反馈回灌的零运动共 13,048 对，两路无发送和发送尝试。首道检查 p95 为 4.81 ms、最长 15.21 ms。整拍最慢的回程样本就绪用时 17.02 ms，其中检查阶段占 16.12 ms，控制线程 CPU 占 8.98 ms，两者相差 7.14 ms。这个样本的唤醒延迟为 0.13 ms。 [全程零运动](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_after_verified_retrace_guard_passive/result.json) · [最慢样本分解](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_after_verified_retrace_guard_stage_diagnostic.json)

后续现场资格在第 3,873 拍触发预算拒绝。该拍唤醒比计划时刻晚 31.107 ms，醒来后就绪耗时 0.964 ms，其中控制线程 CPU 记为 0.952 ms。整拍就绪 32.070 ms，超过保留 SDK 时段后的 26.08 ms 门槛。相邻拍也记录到 12.125 ms 的唤醒延迟。此轮零运动，原 STOP 保持锁存。 [资格审计](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_after_verified_retrace_qualify/qualification.json) · [唤醒异常重建](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_final_zero_admission_wake_outlier.json)

带网格保护的双臂回放将初次反馈和可提前计算的路径检查安排到周期前 8 ms。两道最新反馈检查和 SDK 放行仍在原计划时刻及各臂速度放行时刻之后，使用相同反馈年龄与 40 ms 截期。以现场测得的 31.107 ms 唤醒迟滞注入受控时钟，原时序在首组下发前拒绝，准备提前 8 ms 后可完成完整往返，所有发送均在原计划时刻之后。10 ms 版移动回灌零运动的前 3,101 拍中，有 3,099 拍在计划周期前完成准备，首道检查相对计划时刻的 p95 为 2.58 ms。前 3,101 拍的两道最新反馈检查都位于放行时刻之后。 [前缀测时](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_pace10_preparation_lead_prefix.json) · [调度实现](../scripts/nero_pair_dispatch.py)

基于最新实机前缀和本轮零运动阶段耗时，六种匹配虚拟时序都完成整段往返。前向、回程各四种在动故障均通过，其中首道超期用例在反馈仍新鲜时拦截两路目标，并核验两臂 HOLD。 [匹配虚拟 SDK](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_after_verified_retrace_matched_virtual/result.json)

从已核对回位的起点重建的 L2/R2 路径共 13,048 对，已完成整段纯接收和两轮完整隔离 SDK 往返。纯接收就绪时间 p95 为 4.57 ms，最长 12.67 ms，起止 HOLD 均核对通过。最新实机停批前的 3,101 对用于回灌六种时序偏移，最小模拟截止余量为 2.78 ms。需求敏感度分析显示，将最大最低步进间隔限制到 10 ms 可把该余量提升至 4.66 ms。实际重定时需重新检查扫掠，再比较顺滑度、跟踪和时差。虚拟故障验证另外在前向和回程各复现一次首道检查超预算，要求两路均未尝试发送且两臂均完成 HOLD。 [新起点纯接收](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_after_verified_retrace_passive/result.json) · [两轮隔离 SDK](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_after_verified_retrace_seed_virtual/result.json) · [步进余量敏感度](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_rebased_step_reserve_sensitivity.json)

10 ms 宽过渡版已完成整臂几何编译，最大最低步进间隔 9.9999 ms，往返计划由 260.94 s 增至 284.26 s。在刚才同一实机前缀的六种偏移中，最小模拟余量由 2.78 ms 增至 5.00 ms。对齐原始 Quest 相位后，8 Hz 下 L2 的 TCP 线跃度、角跃度和最大单关节跃度 p95 分别下降 15.5%／37.1%／28.8%，R2 分别下降 30.5%／19.3%／26.8%。两臂平移 RMS 的计划变化均小于 0.001 mm。 [10 ms 计划](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_after_verified_retrace_pace10_wide_plan.json) · [计划跃度和跟踪](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_after_verified_retrace_pace10_wide_active.json) · [同前缀 A/B](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_after_verified_retrace_pace10_latest_prefix_compare.json)

10 ms 版带保护的移动反馈回灌覆盖 14,214 对，两路发送及发送尝试均为零。14,210 对在计划周期前完成准备，两道反馈门禁提前放行为零次。整拍就绪 p95 为 4.34 ms，最长 11.40 ms。六种匹配虚拟时序均完成整段往返，前向和回程共八项在动故障按预期拦截。 [完整零运动](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_after_verified_retrace_pace10_wide_guard_passive/result.json) · [阶段计时](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_pace10_preparation_lead_full.json) · [匹配虚拟试验](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_after_verified_retrace_pace10_wide_matched_virtual/result.json)

最终现场资格覆盖 14,214 对，整拍就绪 p95 为 5.08 ms，最长 14.11 ms。实机完整执行同一计划，首末提交相隔 284.26 s，40 ms 以上停顿和提交超期均为零。成对提交间隔 p95 为 23.89 ms、最长 35.69 ms，最小截止余量 17.85 ms。左右 TCP 回位误差为 0.033／0.025 mm，两臂最大单关节误差均为 0.003°。实机共 14,199 对在计划周期前准备完成，两道反馈检查和两路 SDK 调用提前放行均为零。 [实机资格](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_after_verified_retrace_pace10_wide_qualify/qualification.json) · [实机结果](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_after_verified_retrace_pace10_wide_live/result.json) · [放行审计](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_pace10_physical_preparation_release_check.json)

两次实机各取前 3,101 对，按各自的计划时钟比较提交指标。最长成对提交间隔从 39.31 缩至 29.43 ms，首道反馈复核相对计划时刻的 p95 从 7.08 降至 3.41 ms，已提交对的最小截期余量从 9.96 增至 19.34 ms。两轮的轨迹时钟有变化，这个对照用于评价提交时序。 [分段统计](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_pace10_physical_prefix_timing_comparison.json) · [前段提交同轴图](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_pace10_physical_prefix_timing_comparison.png)

按 50 Hz 对齐后的实机编码器，L2／R2 对 1:1 目标的位置 RMS 分别为 1.72／2.61 mm，转角 RMS 为 3.06／1.34°。前转回验稳窗的最大位移为 0.037／0.032 mm。原始 CAN 单关节组到达间隔中位数约 5.00 ms。按 50 Hz 对齐、5 ms 步进扫描，两臂动作段从 SDK 返回到平移和转角反馈的估计均为 30 ms。该估计以回放时间为准，在线 Quest 运输延迟需单独测量。 [全部实机指标](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_after_verified_retrace_pace10_wide_physical_metrics/metrics.json) · [往返目标、编码器和提交同轴图](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_after_verified_retrace_pace10_wide_physical_figures/paired_timing.png) · [左臂原始 CAN 指标](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_after_verified_retrace_pace10_wide_can1_physical_native_metrics.json) · [右臂原始 CAN 指标](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_after_verified_retrace_pace10_wide_can0_physical_native_metrics.json)

R2 与此前单臂实机在 221 个相同的原始 Quest 位姿上比较。50 Hz 对齐后使用 8 Hz 零相位四阶 Butterworth 和七点三次 Savitzky–Golay，原始 CAN 线跃度 p95 从 5,583 降至 4,936 mm/s³，角跃度从 21.46 降至 16.16 rad/s³，关节向量跃度从 26.74 降至 20.87 rad/s³。位置 RMS 从 2.77 降至 2.65 mm，转角 RMS 从 1.78 降至 1.42°。R2 的动作时钟也从单臂的 57.70 s 拉长至双臂的 92.44 s，两轮的 SDK 返回到反馈时差估计均为 30 ms。跃度降幅对应各自实测时钟，需要同速复验以区分重定时的影响。 [原 Quest 相位同轴图](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_pace10_R2_source_phase_comparison.png) · [同源原始 CAN 对照](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_after_verified_retrace_pace10_wide_R2_vs_individual_native.json) · [同源位置和转角对照](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_after_verified_retrace_pace10_wide_R2_vs_individual_tracking.json)

R2 中有 62 个原始样本的平移和转动速度均超过该动作各自的中位速度。只看这些样本，8 Hz 原始 CAN 线跃度 p95 从 4,793 升至 5,408 mm/s³，角跃度与关节向量跃度分别下降 10.0% 和 19.0%。同窗指令线跃度 p95 上升 43.8%，SDK 编码器快照则下降 27.5%。位置 RMS 从 3.07 降至 2.89 mm，转角 RMS 从 1.69 降至 0.99°。混合动作线跃度继续以原始 CAN 验收。 [混合动作同源样本](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_pace10_R2_mixed_motion_phase_comparison.json)

完整实机时序重新回灌后，12 和 14 ms 两种宽过渡都通过六个模拟偏移；往返计划分别缩为 267.50 和 261.82 s。R2 混合样本的 8 Hz 计划线跃度 p95 从 8.40 增至 10.79 和 13.06 mm/s³，L2 从 6.91 增至 10.78 和 15.65 mm/s³。优先顺滑度时保留 10 ms 版。另对原 10 ms 路径试算右臂最早提交时刻，在最终守卫后等至周期 8 ms，模拟提交间隔标准差从 2.43 降至 0.95 ms。该试算保留目标并计入反馈年龄，只用于后续筛选。 [整段实机时序回灌](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_post_physical_pacing_reserved_time_comparison.json) · [混合段计划跃度](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_post_physical_pacing_mixed_motion_offline.json) · [右臂提交时刻试算](../reports/teleop_long_diagnosis_20261207_211846/L2_R2_pace10_physical_right_issue_floor_offline.json)

#### L1/R1 最新提交耗时回灌

已编译 14 ms 局部限速计划的实际最大最低提交间隔为 13.50 ms。将 L4/R4 14 ms 版实测耗时回灌后，六个偏移里仍有两个在前向拒绝。两次均落在实测时序的第 6,886 个索引，该拍左臂首道检查耗时为 9.06 ms。把最低步进间隔约束到 12 ms 的纯时序敏感度测试通过六个偏移，最窄模拟余量为 12.53 ms，下一步需用重定时后的实际关节样本复核。 [14 ms 计划的时序回灌](../reports/teleop_long_diagnosis_20261207_211846/L1_R1_compact_return_preliminary_pace14_cross_time_cost.json) · [两处拒绝与 12 ms 敏感度](../reports/teleop_long_diagnosis_20261207_211846/L1_R1_compact_return_preliminary_limiting_cost_diagnosis.json)

12 ms 默认过渡版完成几何编译，计划由 353.56 s 变为 355.92 s。用完整轮和停批轮两套实测时序分别回灌，均通过六个偏移，最窄余量分别为 12.53、13.67 ms。默认过渡使 L1 在 8 Hz 的三项计划跃度 p95 上升 8.7%／15.3%／11.8%。在同一 12 ms 上限下筛选过渡宽度，121 拍宽、20 拍高斯标准差的时序估计为 358.14 s，比默认过渡多 2.22 s。L1 在 8 Hz 的三项相对原计划下降 13.0%／17.2%／9.1%，R1 分别下降 1.6%／0.4%／1.6%。该候选需用 `--blend-window-ticks 121 --blend-sigma-ticks 20` 完整重新编译，再复验网格截期和编码器。 [12 ms 默认计划的回灌](../reports/teleop_long_diagnosis_20261207_211846/L1_R1_compact_return_preliminary_pace12_cross_time_cost.json) · [六种过渡宽度筛选](../reports/teleop_long_diagnosis_20261207_211846/L1_R1_step_reserve_blend_offline_screen.json)

宽过渡版已完成整臂和扫掠几何编译，两套时序回灌各通过六个偏移，最窄余量分别为 12.53、14.90 ms。归档版本用于离线筛选。现场回放仍从最新核对的 HOLD 重建并重新取得匹配零运动资格。 [宽过渡计划](../reports/teleop_long_diagnosis_20261207_211846/L1_R1_compact_return_preliminary_pace12_wide_plan.json) · [实测耗时回灌](../reports/teleop_long_diagnosis_20261207_211846/L1_R1_compact_return_preliminary_pace12_wide_cross_time_cost.json)

从 L2/R2 核对回位后的 HOLD 重建后，L1/R1 宽过渡版仍为 17,908 对、358.14 s，最大最低步进间隔 11.9997 ms。最新实机前缀六种时序偏移全部通过，最小模拟余量 5.17 ms。保持原 Quest 参考，L1 在 8 Hz 的三项计划跃度 p95 分别下降 13.0%／17.2%／9.1%。匹配零运动按同一设备锁排在 L2/R2 之后。 [新起点计划](../reports/teleop_long_diagnosis_20261207_211846/L1_R1_pace12_wide_after_l2_retrace_plan.json) · [计划跃度对照](../reports/teleop_long_diagnosis_20261207_211846/L1_R1_pace12_wide_after_l2_retrace_active.json) · [最新实机前缀回灌](../reports/teleop_long_diagnosis_20261207_211846/rebased_routes_latest_moving_prefix_stress.json)

试验顺序先验收 L2/R2 的 10 ms 版。L1/R1 从该实机完成并核对回位后的 HOLD 重新计算，重新完成纯接收、匹配虚拟和整段现场资格。实机入口再核对计划和资格摘要、两臂归档起点、原始 Quest 帧、1:1 增益及水平／向下／向上 195／95／195 mm 整臂停止阈值，全项通过后执行一次并采集两路原始 CAN。 [L1/R1 重建与资格脚本](../reports/teleop_long_diagnosis_20261207_211846/L1_R1_after_pace10_verified_return_pipeline.sh) · [实机与采集脚本](../reports/teleop_long_diagnosis_20261207_211846/L1_R1_after_pace10_scoped_live_pipeline.sh)

新 HOLD 的 12 ms 宽过渡版通过 17,908 对带保护零运动、六轮匹配虚拟往返和最后的现场资格。随后实机完成 17,908 对，首末提交相隔 358.13 s。成对间隔 p95 为 23.69 ms，最长 43.24 ms。两臂均核对回位，左右 TCP 误差分别为 0.025／0.011 mm，最大关节误差均为 0.003°。对原 1:1 参考的位置 RMS 为 1.64／1.34 mm，角度 RMS 为 0.291／0.869°。 [实机资格](../reports/teleop_long_diagnosis_20261207_211846/L1_R1_wide_after_L2_R2_pace10_qualify/qualification.json) · [实机结果](../reports/teleop_long_diagnosis_20261207_211846/L1_R1_wide_after_L2_R2_pace10_live/result.json) · [实测指标](../reports/teleop_long_diagnosis_20261207_211846/L1_R1_wide_after_L2_R2_pace10_physical_metrics/metrics.json) · [往返同轴图](../reports/teleop_long_diagnosis_20261207_211846/L1_R1_wide_after_L2_R2_pace10_physical_figures/paired_timing.png)

唯一超过 40 ms 的提交间隔出现在回程第 17,045 拍。该拍在原时刻前 6.30 ms 完成准备，左、右 SDK 调用分别耗时 8.18 和 6.13 ms，右侧门禁在原时刻后 20.49 ms 就绪。成对返回在原时刻后 29.15 ms，仍有 10.85 ms 截期余量。下一拍记到 18.49 ms 的准备唤醒迟滞。整轮两道门禁和 SDK 早于放行时刻均为零次。 [跨拍停顿分解](../reports/teleop_long_diagnosis_20261207_211846/L1_R1_wide_after_L2_R2_pace10_physical_pause_diagnostic.json)

采用所选单臂实机做参考，按原 Quest 样本对原始 CAN 评分。L1 的 199 个共同比较样本中，8 Hz 线／角／关节向量跃度 p95 分别变化 +9.3%／+0.6%／+5.3%。R1 的 228 个共同样本分别变化 −1.7%／−6.5%／+4.6%。两种回放时钟下的 SDK 返回至原始 CAN 时差估计，L1 均为 10／10 ms，R1 均为 30／30 ms。最终验收确认了限速往返和回位，L1/R1 双臂模式的高频变化仍随动作和指标而异。 [L1 同源原始 CAN](../reports/teleop_long_diagnosis_20261207_211846/L1_R1_wide_after_L2_R2_pace10_L1_vs_individual_native.json) · [R1 同源原始 CAN](../reports/teleop_long_diagnosis_20261207_211846/L1_R1_wide_after_L2_R2_pace10_R1_vs_individual_native.json)

#### R1 局部修正前向实测与反馈停批

右臂 R1 局部修正版提交了全部 4,148 个前向点及 889 个回程点，无逐点提交超期。回程中监督器判定静止左臂 `can1` 的聚合关节反馈缺失或超龄，停止本批，R4 尚未启动。右臂最后保持在距原起点 TCP 163.81 mm、最大单关节差 29.50° 的位置。故障前向可以用于诊断，往返验收要求核对回位。 [实机停批](../reports/teleop_long_diagnosis_20261207_211846/r1_tapered_tracking_refinement_actual/result.json) · [联锁原记录](../reports/teleop_long_diagnosis_20261207_211846/r1_tapered_tracking_refinement_actual/motion_inhibited.json)

前向按 229 个共有原 Quest 样本估计的位置 RMS 由 1.581 降到 1.459 mm，峰值由 6.59 降到 5.86 mm，转角 RMS 约 0.90°。双轮原始 CAN 按 228 个共同原 Quest 样本计算，2 Hz 下线／角／关节跃度 p95 下降 13.4%／8.1%／4.4%，8 Hz 下下降 5.3%／9.6%／3.7%，4 Hz 线跃度增加 3.7%。这些结果只覆盖已完整提交的前向。 [前向跟踪](../reports/teleop_long_diagnosis_20261207_211846/r1_tapered_tracking_refinement_interrupted_forward_metrics.json) · [双轮原始 CAN 配对](../reports/teleop_long_diagnosis_20261207_211846/r1_tapered_tracking_refinement_interrupted_forward_native_pair.json)

停批时右臂四组原始关节帧距联锁时刻为 2.06–2.74 ms。事后双路 30 s 被动检查各采 2,413 次聚合关节状态，无超龄或驱动报警。左／右关节反馈年龄 p95 为 5.14／5.48 ms，峰值为 8.00／8.44 ms。左臂另收集 35 s 原始 CAN，四组关节帧的最长间隔均不超过 10.14 ms。停批时的左臂聚合反馈记录无法区分丢帧、解析快照缺项和宿主调度延误。 [停批右臂原始 CAN](../reports/teleop_long_diagnosis_20261207_211846/r1_tapered_tracking_refinement_native_can.jsonl) · [被动反馈](../reports/teleop_long_diagnosis_20261207_211846/r1_refinement_fault_followup_feedback.jsonl) · [事后左臂原始 CAN](../reports/teleop_long_diagnosis_20261207_211846/r1_refinement_fault_followup_can1_native.jsonl)

独立回位入口核验了原批次停止标记、静止左臂的反馈联锁记录、右臂已有部分回程的批次结果和拥有的故障 HOLD。经现场对新路径授权，匹配零运动预演通过后，单次回位提交 2,101 点，首末提交间隔 42.34 s，零超期。编码器核对距原起点 TCP 0.029 mm、最大单关节 0.003°。两臂分别并行记录约 9,781 条每组关节 CAN 帧，左右组内最长间隔为 10.33 和 10.82 ms。原批次 STOP 保留。 [匹配零运动](../reports/teleop_long_diagnosis_20261207_211846/r1_tapered_tracking_refinement_recovery_peer_readonly/result.json) · [独立回位和原始 CAN 汇总](../reports/teleop_long_diagnosis_20261207_211846/r1_tapered_tracking_refinement_recovery_peer_live/verified_return_metrics.json)

在持续看护下，同一 R1 局部修正计划完成了新一轮 8,296 点零运动预演及完整实机往返。实机 250.48 s，零超期，前向最长提交间隔 29.06 ms。回位误差为 TCP 0.117 mm、最大关节 0.015°。编码器重建的水平／向下／向上扫掠上界为 187.01／86.08／94.00 mm。右臂和静止左臂同时记录原始 CAN，四组关节帧的最大组内间隔分别为 11.36 和 11.11 ms。监控联锁现记录 SDK 聚合关节样本是否缺失、超龄或时间戳无效，反馈年龄门槛保持原值。 [匹配预演](../reports/teleop_long_diagnosis_20261207_211846/r1_tapered_tracking_refinement_repeat_readonly/result.json) · [完整实机](../reports/teleop_long_diagnosis_20261207_211846/r1_tapered_tracking_refinement_repeat_live/result.json) · [实测扫掠](../reports/teleop_long_diagnosis_20261207_211846/r1_tapered_tracking_refinement_repeat_live/encoder_mesh_sweep.json)

对照此前的固定相位平滑，229 个共同 Quest 样本的位置 RMS 由 1.581 降至 1.493 mm，峰值由 6.59 降至 5.86 mm，转角 RMS 约为 0.90°。原始 CAN 对齐到 228 个共同样本，2 Hz 下 TCP 线／角／关节跃度 p95 下降 13.9%／10.4%／6.3%，8 Hz 下变化 −0.7%／+0.8%／−2.5%。提交到原始 CAN 反馈的平移／旋转时差估计两轮均为 30／30 ms。停手余移从 0.047 增至 0.057 mm，两轮确认收敛约 312 ms。完整往返回放证实位置误差及低频顺滑度收益，8 Hz 下的变化较前一次只有前向的记录更小。 [跟踪及停手配对](../reports/teleop_long_diagnosis_20261207_211846/r1_tapered_tracking_refinement_repeat_comparison.json) · [原始 CAN 配对](../reports/teleop_long_diagnosis_20261207_211846/r1_tapered_tracking_refinement_repeat_native_pair.json) · [同轴图](../reports/teleop_long_diagnosis_20261207_211846/r1_tapered_tracking_refinement_repeat_comparison.png)

#### R4 局部修正独立复测

右臂核对回起点后，R4 局部修正版重新完成 5,680 点零运动往返，前向最窄准备余量 36.03 ms。现场另行授权后，右臂 can0 完成同样点数的实机往返，右／左同时保存原始 CAN，整轮 171.64 s，零超期，前向最长提交间隔 29.44 ms。编码器模型重建的整臂扫掠上界为水平 186.24 mm、向下 86.87 mm、向上 279.50 mm。前向提交的 TCP／最大单关节速度峰值为 48.66 mm/s／8.59°/s。回位误差为 TCP 0.105 mm、最大单关节 0.015°。两臂分别采到 142,653 和 142,652 帧，四组关节帧的最大组内间隔分别为 10.68 和 13.68 ms。 [回位后重新预演](../reports/teleop_long_diagnosis_20261207_211846/r4_tapered_tracking_refinement_post_recovery_readonly/result.json) · [独立实机](../reports/teleop_long_diagnosis_20261207_211846/r4_tapered_tracking_refinement_actual/result.json) · [编码器扫掠](../reports/teleop_long_diagnosis_20261207_211846/r4_tapered_tracking_refinement_actual/encoder_mesh_sweep.json) · [右臂原始 CAN](../reports/teleop_long_diagnosis_20261207_211846/r4_tapered_tracking_refinement_native_can.jsonl) · [静止左臂原始 CAN](../reports/teleop_long_diagnosis_20261207_211846/r4_tapered_tracking_refinement_peer_native_can.jsonl)

共同的 243 个 Quest 样本上，位置 RMS 从 3.672 降至 3.638 mm，峰值从 12.08 降至 11.79 mm，转角 RMS 从 1.091 增至 1.109°。末端驻留最大余移由 0.030 增至 0.050 mm，确认收敛由 308 增至 324 ms。两次原始 CAN 分析使用同口径，提交到反馈的平移／转角时差扫描均为 30／30 ms。共同的 242 个 Quest 样本上，2 Hz 下 TCP 线／角／关节跃度 p95 分别变化 +3.1%／+4.7%／−1.5%，4 Hz 下为 +1.2%／+17.8%／+2.7%，8 Hz 下为 +9.9%／+12.9%／+22.6%。R4 的顺滑度优先回放继续用上一版固定相位平滑，其余候选按同口径复测。 [跟踪、时差和停手对照](../reports/teleop_long_diagnosis_20261207_211846/r4_tapered_tracking_refinement_actual_comparison.json) · [原始 CAN 配对](../reports/teleop_long_diagnosis_20261207_211846/r4_tapered_tracking_refinement_native_pair.json) · [同轴图](../reports/teleop_long_diagnosis_20261207_211846/r4_tapered_tracking_refinement_actual_comparison.png)

#### R4 提交节拍与路径形状分离

将两轮实际下发的目标点分别放在两套实测提交时刻与均匀 50 Hz 时钟上，使用 242 个共同原 Quest 样本进行同口径离线求导。两条路线的 8 Hz 线跃度 p95 在均匀时钟上均约为 103 mm/s³。旧、新两套提交时刻分别把两条路线的同一指标变为约 228–229 和 1,705–1,710 mm/s³。提交间隔标准差从 0.321 增至 1.806 ms。修正版实机中，初次几何检查阶段和后段反馈及几何阶段合计占提交间隔方差的约 88.5%，按各阶段耗时差分与总间隔的协方差归因。这个互换说明指令时间轴足以重现高频设定值波动，实机编码器响应用单独的复测核对。 [同相位分窗](../reports/teleop_long_diagnosis_20261207_211846/r4_tapered_tracking_refinement_phase_jerk_windows.json) · [时钟互换与分段开销](../reports/teleop_long_diagnosis_20261207_211846/R4_command_clock_and_pacing_stress.json)

回灌修正版的实测几何准备、提交尾段和速度释放下界，在同一目标路径上比较周期内 0–14 ms 等待。8 ms 候选模拟最窄截止余量为 25.09 ms，间隔标准差从 1.806 降至 1.012 ms，预计 8 Hz 线指令跃度 p95 从 1,710 降至 854 mm/s³。候选沿用上次实机的关节目标、1:1 映射、两臂起点和整臂限额，只调整前向提交时机。 [8 ms 批次计划](../reports/teleop_long_diagnosis_20261207_211846/r4_same_route_8ms_clock_proposed/batch.json)

8 ms 版完成 5,680 点零运动预演和 5,680 次真机提交。实机首末提交间隔 171.64 s，零超期，回位误差为 TCP 0.101 mm、最大关节 0.014°。两轮的 22,720 条目标 CAN 帧载荷逐帧一致。动作有效段的提交间隔标准差实测从 1.806 降至 0.843 ms，同一指令的首条 CAN 帧发送间隔标准差从 1.726 降至 0.715 ms。前向最长提交间隔从 29.44 降至 25.29 ms，控制周期开始至 SDK 提交返回的中位数由 5.674 增至 10.695 ms。 [预演余量](../reports/teleop_long_diagnosis_20261207_211846/r4_same_route_8ms_clock_readonly/preview_budget.json) · [完整实机](../reports/teleop_long_diagnosis_20261207_211846/r4_same_route_8ms_clock_live/result.json) · [时钟实测互换](../reports/teleop_long_diagnosis_20261207_211846/r4_same_route_8ms_clock_measured_crossover.json)

8 Hz 下，原始 CAN 的 TCP 线／角与关节跃度 p95 相比同路径立即提交下降 10.7%／0.6%／7.2%，指令侧下降 61.8%／56.4%／65.3%。位置 RMS 由 3.638 增至 3.686 mm，转角 RMS 由 1.109 增至 1.112°。停手余移由 0.050 降至 0.032 mm，收敛确认由 324 缩至 304 ms，提交到原始反馈的时差扫描均为 30／30 ms。与更早的固定相位平滑版比较，8 Hz 角跃度和关节跃度仍高 12.2% 和 13.8%。对于 R4 局部修正轨迹，8 ms 提交更平稳；优先限制高频角／关节跃度时，保留此前固定相位平滑。 [同路径原始 CAN 配对](../reports/teleop_long_diagnosis_20261207_211846/r4_same_route_8ms_clock_native_pair.json) · [与固定相位平滑对照](../reports/teleop_long_diagnosis_20261207_211846/r4_same_route_8ms_clock_vs_smoothing_native_pair.json) · [同轴图](../reports/teleop_long_diagnosis_20261207_211846/r4_same_route_8ms_clock_comparison.png)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_command_clock_ab.py \
  --reference "$work/full_fixed_phase_best_R4_actual" "$work/full_fixed_phase_best_R4_screen" \
  --candidate "$work/r4_tapered_tracking_refinement_actual" "$work/r4_tapered_tracking_refinement_screen" \
  --output reports/R4_提交时钟与节拍回灌.json
```

#### L1 局部位置修正实机对照

左臂 can1 先通过 6,584 点零运动往返，再完成同一点数的实机提交和编码器回位，右臂保持。首末提交相隔 198.64 s，零超期，前向提交间隔 p95 为 23.16 ms，最长 30.24 ms。回位误差为 TCP 0.136 mm、最大单关节 0.014°。编码器扫掠上界按水平／向下／向上为 190.10／88.56／71.70 mm。两臂各收到 164,237 帧原始关节 CAN，动作段每组帧间隔中位数约 5 ms。 [零运动](../reports/teleop_long_diagnosis_20261207_211846/l1_tapered_tracking_refinement_readonly/result.json) · [实机](../reports/teleop_long_diagnosis_20261207_211846/l1_tapered_tracking_refinement_live/result.json) · [编码器扫掠](../reports/teleop_long_diagnosis_20261207_211846/l1_tapered_tracking_refinement_live/encoder_mesh_sweep.json) · [左臂原始 CAN](../reports/teleop_long_diagnosis_20261207_211846/l1_tapered_tracking_refinement_native_can.jsonl) · [右臂原始 CAN](../reports/teleop_long_diagnosis_20261207_211846/l1_tapered_tracking_refinement_peer_native_can.jsonl)

两版名义动作时长均为 55.42 s。200 个共同原始 Quest 样本上，位置 RMS 从 2.451 降至 2.126 mm，峰值从 10.37 降至 8.54 mm，转角 RMS 均约 0.320°。停手余移从 0.053 增至 0.073 mm，验稳用时从 311 降至 307 ms。整段 SDK 目标到反馈的时差估计两轮均为 20／20 ms。仅看动作段时，原始 CAN 平移／转角扫描为 30／30 → 10／10 ms，同区间 SDK 快照扫描两轮均为 10／10 ms。时差扫描使用 50 Hz 对齐及 5 ms 插值步长，单轮差异尚需配对重复。 [跟踪、时差和停手配对](../reports/teleop_long_diagnosis_20261207_211846/l1_tapered_tracking_refinement_live_comparison.json) · [同轴图](../reports/teleop_long_diagnosis_20261207_211846/l1_tapered_tracking_refinement_live_comparison.png)

原始 CAN 先对齐到 50 Hz，以零相位四阶 Butterworth 和七点三阶 Savitzky–Golay 估计跃度，再映射到共有的原 Quest 样本。按 TCP 线／角／七轴范数顺序，2 Hz 的 p95 分别下降 0.9%／7.3%／7.1%，4 Hz 下降 10.2%／4.2%／2.1%，8 Hz 下降 12.8%／14.7%／5.9%。仅用七点求导时，线／角量分别增加 3.1%／1.8%，关节量下降 6.2%。L1 的局部修正版优先用于该限速回放；实际手持输入的端到端变化还需同轴采集。 [原始 CAN 逐带宽配对](../reports/teleop_long_diagnosis_20261207_211846/l1_tapered_tracking_refinement_native_pair.json)

#### R2 局部位置修正实机对照

右臂 can0 通过 6,740 点零运动往返，实机完成同一点数并核对回位，左臂保持。整轮提交时长 203.25 s，零超期，前向提交间隔 p95 为 22.54 ms，最长由 29.16 降至 27.81 ms。回位误差为 TCP 0.076 mm、最大单关节 0.012°。编码器扫掠上界为水平 182.34 mm、向下 82.94 mm、向上 174.51 mm。 [零运动](../reports/teleop_long_diagnosis_20261207_211846/r2_tapered_tracking_refinement_readonly/result.json) · [实机](../reports/teleop_long_diagnosis_20261207_211846/r2_tapered_tracking_refinement_live/result.json) · [编码器扫掠](../reports/teleop_long_diagnosis_20261207_211846/r2_tapered_tracking_refinement_live/encoder_mesh_sweep.json)

222 个共同原始 Quest 样本上，位置 RMS 从 3.077 降至 2.801 mm、峰值从 9.49 降至 8.32 mm，转角 RMS 从 1.770 降至 1.755°。停手余移从 0.060 降至 0.057 mm，验稳从 313 缩至 308 ms。前向动作中提交到原始 CAN 的时差扫描两轮均为 30／30 ms。2 Hz 下线／角／关节跃度 p95 分别下降 7.4%／10.7%／15.3%，8 Hz 下变化 −4.4%／+16.7%／−2.6%。各项沿用 L1 的采样和滤波口径。 [跟踪及停手配对](../reports/teleop_long_diagnosis_20261207_211846/r2_tapered_tracking_refinement_live_comparison.json) · [原始 CAN 配对](../reports/teleop_long_diagnosis_20261207_211846/r2_tapered_tracking_refinement_native_pair.json) · [同轴图](../reports/teleop_long_diagnosis_20261207_211846/r2_tapered_tracking_refinement_live_comparison.png)

在相同原 Quest 样本上交换两轮的提交时刻，R2 的 8 Hz 角指令跃度在均匀 50 Hz 时钟上两版均约 0.434 rad/s³，换成实测时钟后约 10.57–12.69 rad/s³。约 89% 的提交间隔方差归于两次几何与反馈检查阶段。同路径的 6 ms 周期内提交候选回灌余量约 20.92 ms，指令侧预计 8 Hz 角跃度 p95 从 10.57 降至 4.98 rad/s³。实机编码器的角跃度仍用同一次新往返核对。 [R2 形状与时钟互换](../reports/teleop_long_diagnosis_20261207_211846/r2_tapered_tracking_refinement_clock_ab.json) · [L1 同口径互换](../reports/teleop_long_diagnosis_20261207_211846/l1_tapered_tracking_refinement_clock_ab.json)

#### R2 同路径的 6 ms 提交实测

R2 局部修正版只改变前向提交相位，在 50 Hz 周期内设 6 ms 的最早提交时间。完成 6,740 点匹配零运动和同点数完整实机往返，整轮 203.54 s，零超期，回位误差为 TCP 0.072 mm、最大单关节 0.012°。前后两轮 26,960 条目标帧的载荷摘要一致。动作段提交间隔标准差从 1.347 降至 0.972 ms，前向最长间隔从 27.81 降至 26.04 ms。控制周期开始到 SDK 提交返回的中位数从 4.425 增至 8.752 ms，提交到原始 CAN 反馈的时差扫描两轮均为 30／30 ms。 [匹配预演](../reports/teleop_long_diagnosis_20261207_211846/r2_same_route_6ms_clock_readonly/result.json) · [完整实机](../reports/teleop_long_diagnosis_20261207_211846/r2_same_route_6ms_clock_live/result.json) · [载荷和节拍指标](../reports/teleop_long_diagnosis_20261207_211846/r2_same_route_6ms_clock_live_metrics.json) · [实测时钟互换](../reports/teleop_long_diagnosis_20261207_211846/r2_same_route_6ms_clock_measured_crossover.json)

对照同路径立即提交，8 Hz 原始 CAN 的 TCP 线／角／关节跃度 p95 分别下降 3.6%／17.2%／0.7%。4 Hz 的线跃度增加 5.5%，2 Hz 的关节跃度增加 7.8%。与原固定相位平滑版比较，位置 RMS 从 3.077 降至 2.767 mm，转角 RMS 约 1.77°，8 Hz 三项原始 CAN 跃度分别下降 7.8%／3.4%／3.3%，4 Hz 线跃度增加 3.6%。终段驻留在本轮编码器分辨率下无可测平移，验稳用时 307 ms。此处采用局部修正加 6 ms 的 R2 限速回放。 [同路径原始 CAN](../reports/teleop_long_diagnosis_20261207_211846/r2_same_route_6ms_clock_native_pair.json) · [对照原固定相位版](../reports/teleop_long_diagnosis_20261207_211846/r2_same_route_6ms_clock_vs_smoothing_native_pair.json) · [同轴图](../reports/teleop_long_diagnosis_20261207_211846/r2_same_route_6ms_clock_comparison.png)

`eight_selected_paced_replays.json` 保存八条限速回放的选版和完整回位证据。L1、R1 采用局部修正，R2 采用局部修正加 6 ms 提交相位，R4 继续使用固定相位平滑以优先控制高频转腕和关节跃度。改选依据包含单轮实机差异，仍需重复对照。 [八条回放索引](../reports/teleop_long_diagnosis_20261207_211846/eight_selected_paced_replays.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_research_batch.py run "$work/r2_same_route_6ms_clock_proposed" \
  --output reports/R2_6ms_重新预演
python scripts/quest_command_clock_ab.py \
  --reference "$work/r2_tapered_tracking_refinement_live" "$work/r2_tapered_tracking_refinement_screen" \
  --candidate "$work/r2_same_route_6ms_clock_live" "$work/r2_tapered_tracking_refinement_screen" \
  --output reports/R2_6ms_实测时钟再分析.json
```

#### 提速后的分段跃度与多带宽筛选

对 L2 的两轮实机记录先在各自 50 Hz 物理时钟上求跃度，再映射到共有的原 Quest 样本。用 0.30 s 原录制窗口分段，每窗共同覆盖 26–27 个样本。47.82 s 计划的实机反馈在八个窗口中，2 Hz TCP 线、角和关节向量跃度 p95 均高于固定相位平滑版。0.60–0.90 s 窗的 TCP 线跃度增加 77%，1.50–1.80 s 窗的 TCP 角和关节向量跃度分别增加 113% 和 96%。4、8 Hz 的变化随动作段而异。 [分段同轴图](../reports/teleop_long_diagnosis_20261207_211846/L2_retime_phase_jerk.png) · [共同相位逐段数据](../reports/teleop_long_diagnosis_20261207_211846/L2_retime_common_phase_jerk.json)

用同一方法复核固定相位平滑的 L3、R3。按 TCP 线、角和关节向量顺序，2 Hz 实测跃度 p95 下降的窗口数分别为 L3 的 11／10／10 和 R3 的 8／10／9，各有 12 窗。8 Hz 下 R3 的角和关节向量只有 3、2 窗下降，留作实机重复对照。 [L3 分段数据](../reports/teleop_long_diagnosis_20261207_211846/L3_fixed_phase_local_jerk_comparison.json) · [R3 分段数据](../reports/teleop_long_diagnosis_20261207_211846/R3_fixed_phase_local_jerk_comparison.json)

`--preserve-smoothed-bands` 用 50 Hz 计划信号经零相位四阶 Butterworth 和七点三阶 Savitzky–Golay，补充约束 2、4、8 Hz 下的 TCP 线、角及最大单轴跃度 p95。三种带宽同时参与局部时钟搜索，反馈回灌重新计算计划约束。审核沿用原空间 1:1 参考、终点驻留、速度、关节和几何检查。计划跃度按最大单轴计算，实测报告另列关节向量范数。该筛选比较计划输出，仍需编码器复测确认平滑度。 [L2 多带宽计划](../reports/teleop_long_diagnosis_20261207_211846/retime_multiband_L2/result.json) · [其余七条对照](../reports/teleop_long_diagnosis_20261207_211846/retime_preserving_smoothed_bands_other_seven/result.json)

| 路径 | 固定相位平滑动作时长 | 多带宽筛选动作时长 |
|---|---:|---:|
| L1 | 55.42 s | 50.94 s |
| L2 | 62.56 s | 58.68 s |
| L3 | 34.94 s | 34.12 s |
| L4 | 23.92 s | 沿用 23.92 s |
| R1 | 70.16 s | 65.02 s |
| R2 | 57.70 s | 57.02 s |
| R3 | 52.14 s | 47.28 s |
| R4 | 45.94 s | 44.50 s |

L2 新候选计划缩短 6.2%，九项带宽内的计划跃度 p95 较固定相位波形下降 1.8%–5.8%，原 Quest 参考的计划 RMS 为 1.765 mm、3.117°。反馈回灌通过，最窄前向／回程余量 24.53／25.76 ms，7,302 点通过仿真往返。 [L2 回灌](../reports/teleop_long_diagnosis_20261207_211846/retime_multiband_L2_screen/screen.json) · [L2 仿真](../reports/teleop_long_diagnosis_20261207_211846/retime_multiband_L2_virtual/result.json)

首次零运动在第 2,972 个前向点时停止。日志中批次停止文件早于拒绝事件，拒绝时距该点提交截止约 39 ms，停止来源未记录。批次留档后，用同一计划复跑通过全部 7,302 点，零运动帧，前向最窄准备余量 37.29 ms。 [首次预演](../reports/teleop_long_diagnosis_20261207_211846/retime_multiband_L2_readonly/result.json) · [复跑预演](../reports/teleop_long_diagnosis_20261207_211846/retime_multiband_L2_readonly_retry/result.json) · [复跑时序](../reports/teleop_long_diagnosis_20261207_211846/retime_multiband_L2_readonly_retry/preview_budget.json)

现场确认后，L2 多带宽版实机完成 7,302 次提交，整轮用时 220.62 s，零超期，前向零次超过 40 ms，最长间隔 29.34 ms。编码器复核回位，TCP 和最大单关节误差分别为 0.138 mm、0.013°。动作实测 59.20 s，较固定相位平滑的 63.05 s 缩短 6.1%。共同 Quest 样本的平移／转角 RMS 为 1.829 mm／3.205°，固定相位版为 1.813 mm／3.186°。动作段平移／转角时差估计从 55／25 ms 变为 55／30 ms。终点驻留尾移从 0.053 降到 0.040 mm，确认收敛从 307 增到 313 ms。 [L2 多带宽实机](../reports/teleop_long_diagnosis_20261207_211846/retime_multiband_L2_actual/result.json) · [L2 同轴图](../reports/teleop_long_diagnosis_20261207_211846/L2_multiband_physical_comparison.png)

| 基准 | 新版 2 Hz TCP 线／角／关节向量跃度 p95 变化 | 新版 8 Hz 变化 |
|---|---:|---:|
| 原计划 | −16.9%／−31.4%／−30.4% | +1.2%／+1.0%／+2.0% |
| 固定相位平滑 | +2.8%／+1.6%／+1.1% | −5.4%／+14.6%／+8.8% |
| 47.82 s 提速计划 | −18.3%／−33.5%／−34.5% | −24.3%／−11.1%／−11.2% |

相对固定相位平滑，L2 多带宽版在 2 Hz 下的三项 p95 各有 3／8 个窗口下降。保留固定相位平滑为顺滑度优先版本，多带宽版作为少约 3.85 秒动作时长的实测对照。各版目前各跑一轮。 [对固定相位](../reports/teleop_long_diagnosis_20261207_211846/retime_multiband_L2_vs_fixed.json) · [对激进提速](../reports/teleop_long_diagnosis_20261207_211846/retime_multiband_L2_vs_fast.json) · [对原计划](../reports/teleop_long_diagnosis_20261207_211846/retime_multiband_L2_vs_original.json)

L1、R1、R3 的多带宽候选也完成反馈回灌和仿真，分别通过 6,136、7,782、5,218 个往返点。 [L1 仿真](../reports/teleop_long_diagnosis_20261207_211846/retime_multiband_L1_virtual/result.json) · [R1 仿真](../reports/teleop_long_diagnosis_20261207_211846/retime_multiband_R1_virtual/result.json) · [R3 仿真](../reports/teleop_long_diagnosis_20261207_211846/retime_multiband_R3_virtual/result.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_qualified_retime.py "$work/fixed_phase_source_clocks.json" \
  --retime-smoothed-index "$work/full_fixed_phase_speed_reserved/all_eight_plan_comparison.json" \
  --preserve-smoothed-bands --output reports/八条多带宽提速
python scripts/quest_qualified_retime.py "$work/fixed_phase_physical_matches.json" \
  --screen-candidate reports/八条多带宽提速/L2_candidate.json --output reports/L2多带宽回灌
python scripts/quest_research_metrics.py "$work/L2_ret_timing_local_metrics.json" \
  --retimed-phase-reference "$work/L2_fixed_timing_local_metrics.json" \
  --output reports/L2逐段实测跃度对照.json
```

### Quest 服务的双路帧分发

浏览器帧进入同一个主机 WebSocket 后，由 HTTP NDJSON 流发给两路工作进程。现行实现让每个订阅者通过 `asyncio.to_thread` 等待帧队列。候选让 HTTP 订阅在同一服务器事件循环等待新帧，保留 180 帧历史、批次顺序、WebSocket 挑战核验及两路读取后各自的按键状态机。服务退出时唤醒等待的订阅。实际连接中发现一个独立的关闭竞态，停止工作进程若正好和打开 HTTP socket 重叠，现在会在连接返回后正常退出。 [Python 事件通知](https://docs.python.org/3.11/library/asyncio-sync.html#event) · [Tornado HTTP 流接口](https://www.tornadoweb.org/en/stable/web.html#tornado.web.RequestHandler.flush)

纯传输对照把长程录制的两个原速窗口送进真实 WebSocket 和 HTTP 服务器，用两个 `WorldReader` 收帧。每种方式每个工作进程各收 7,200 帧，浏览器位姿、设备时间、按键和追踪状态的摘要一致。本对照生成新的本机握手和主机时间戳。两路收到帧的间隔超过 40 ms 的次数合计从 6 次降到 2 次。Hub 发布到工作进程到达的逐轮 p95 中位数，左路从 3.56 到 1.90 ms，右路从 3.64 到 3.42 ms。最长发布延迟从 60.53 增至 78.31 ms，事件循环版本仍出现主机长尾。 [逐轮数据及原始读帧](../reports/teleop_long_diagnosis_20261207_211846/quest_world_same_loop_original_abba/result.json) · [线程版最长延迟同轴图](../reports/teleop_long_diagnosis_20261207_211846/quest_world_same_loop_tails/quest_stream_threaded_tail.png) · [事件循环版最长延迟同轴图](../reports/teleop_long_diagnosis_20261207_211846/quest_world_same_loop_tails/quest_stream_event-loop_tail.png)

加入真实编码器与正常规划后，两种方式都有八条标注动作各两遍完整覆盖。事件循环分发把动作内超过 40 ms 的候选间隔从 3 次降为 1 次，最长由 173.40 降至 49.05 ms。逐段候选 p95 跃度的中位数，TCP 线量由 151,655 降至 147,294 mm/s³，TCP 角量由 395.33 升至 404.87 rad/s³，关节向量由 721.98 降至 683.89 rad/s³。扩大到两个完整持键窗，超过 40 ms 的间隔从 8 次降到 4 次，候选超期仍各 2 次。收帧到候选的 p95 配对差中位数，左／右为 −0.14／+0.08 ms。 [标注动作逐段指标](../reports/teleop_long_diagnosis_20261207_211846/quest_world_stream_can_eight.json) · [完整持键窗](../reports/teleop_long_diagnosis_20261207_211846/quest_world_stream_can_readonly_original/comparison.json)

两个版本在完整持键窗的最长候选间隔分别约 173 和 113 ms。对应窗口内，发送端按原到达时刻重放的最慢偏差约 2 ms，两路控制有 73–114 ms 的审计等锁，且与 76–117 ms 的审计写入墙钟区间重叠。事件循环版本的该次超期，左右两次规划均在约 8 ms 内完成。写入墙钟时间也包含线程被切走的时间。 [时间阶段和逐条超期](../reports/teleop_long_diagnosis_20261207_211846/quest_world_stream_can_original_stages.json) · [最长停顿同轴图](../reports/teleop_long_diagnosis_20261207_211846/quest_world_stream_can_stage_figures/host_pause.png)

独立 USB 录制的两个窗口完成四对复测。两种方式均零次超过 40 ms、零超期，最长候选间隔为 34.82／37.75 ms。同一 Quest 序号的双臂候选时差 p95 中位数从 3.73 增到 5.92 ms。长程和独立录制的 32 份清单均无 CAN 运动帧。末次读数与现有回位 HOLD 比较，双臂最大单关节差均为 0.004°。在线入口继续用线程等待，同事件循环分发留作零运动选项。 [独立 USB 对照](../reports/teleop_long_diagnosis_20261207_211846/quest_world_stream_can_readonly_holdout/comparison.json) · [独立 USB 阶段耗时](../reports/teleop_long_diagnosis_20261207_211846/quest_world_stream_can_holdout_stages.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_world_stream_ab.py "$work/reader_event_replay_source" \
  --window 1091030:1092073 --window 1092194:1094749 --pairs 2 --output reports/Quest帧分发
python scripts/quest_raw_preview.py "$work/reader_event_replay_source" \
  --bimanual-window 1091030:1092073 --bimanual-window 1092194:1094749 \
  --pre-roll-s 2 --compare world-stream --repeats 2 --output reports/Quest帧分发双臂零运动
python scripts/quest_host_pause_report.py reports/Quest帧分发双臂零运动 --output reports/Quest零运动分段.json
env -u PYTHONPATH -u PYTHONHOME -u PYTHONNOUSERSITE -u LD_LIBRARY_PATH MPLBACKEND=Agg \
  /home/generic/miniconda3/bin/python scripts/quest_timing_report.py reports/Quest帧分发 \
  --world-stream --output reports/Quest帧分发同轴图
```

### 固定帧分发后的后台审计复测

将 Quest 帧分发固定为同一事件循环，在原录制的两个长窗口和独立 USB 录制的两个窗口中交替比较逐行审计及后台审计。保留原始 Quest 到达间隔、50 Hz 控制、同一规划配置和真实编码器。每组四个双臂配对均通过覆盖检查，合计 32 份清单记录零运动帧。 [原录制完整窗口](../reports/teleop_long_diagnosis_20261207_211846/same_loop_audit_can_original_final/comparison.json) · [独立 USB 完整窗口](../reports/teleop_long_diagnosis_20261207_211846/same_loop_audit_can_holdout_raw_final/comparison.json) · [八条动作逐段数据](../reports/teleop_long_diagnosis_20261207_211846/same_loop_audit_can_eight_final.json)

| 逐行审计 → 后台审计 | 原录制完整窗口 | 独立 USB 完整窗口 |
|---|---:|---:|
| 候选间隔 >40 ms | 3 → 2 | 3 → 0 |
| 最长候选间隔 | 67.63 → 45.73 ms | 76.06 → 32.96 ms |
| 候选超期 | 1 → 0 | 1 → 0 |
| 收帧到候选的 p95 配对差中位数，左／右 | −0.24／−0.53 ms | −0.49／−0.10 ms |
| 同 Quest 序号的双臂候选时差 p95 中位数 | 8.03 → 5.64 ms | 7.52 → 7.40 ms |

八条标注动作各两遍全部覆盖，两版均无超过 40 ms 的候选间隔。最长候选间隔从 39.12 降至 29.28 ms。按每条候选 p95 求中位数，TCP 线／角和关节向量跃度分别下降约 3.7%／9.6%／7.1%。此处编码器保持静止，跃度来自候选目标。完整原录制中后台审计的最长停顿仍达 45.73 ms，同窗两臂路径校验的线程 CPU 耗时约 24.75／19.96 ms。独立录制逐行版的 76.06 ms 停顿与一侧 24.43 ms 审计等锁重叠。 [原录制阶段时序](../reports/teleop_long_diagnosis_20261207_211846/same_loop_audit_can_original_stages_final.json) · [独立录制阶段时序](../reports/teleop_long_diagnosis_20261207_211846/same_loop_audit_can_holdout_stages_final.json) · [最长停顿同轴图](../reports/teleop_long_diagnosis_20261207_211846/same_loop_audit_can_holdout_figures_final/host_pause.png)

独立录制的 16 份新 `quest_frames.jsonl` 共写入 8,304 帧。每个窗口内两臂、两个日志模式和两次重复的浏览器原始负载摘要分别一致。检查逐帧连接 Quest 采样时间、该次主机到达单调时间和控制记录。原始录制仍在 `data/quest_20261207_072533_3vie1wad`。后台审计组合保留在零运动入口，下一步验证长窗的路径校验耗时及真实在线跟踪。 [原帧验证记录](../reports/teleop_long_diagnosis_20261207_211846/same_loop_audit_can_holdout_raw_final/result.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_raw_preview.py "$work/reader_event_replay_source" \
  --bimanual-window 1091030:1092073 --bimanual-window 1092194:1094749 --pre-roll-s 2 \
  --compare queued-audit --world-stream-transport event-loop --repeats 2 --output reports/原录制双臂后台审计
python scripts/quest_cadence_report.py reports/原录制双臂后台审计 "$work/eight_inferred_trajectories.json" \
  --variants line-audit queued-audit --output reports/八条后台审计逐段.json
python scripts/quest_raw_preview.py data/quest_20261207_072533_3vie1wad \
  --bimanual-window 446661:446953 --bimanual-window 459909:460197 --pre-roll-s 2 \
  --compare queued-audit --world-stream-transport event-loop --record-raw --repeats 2 \
  --output reports/独立录制双臂后台审计
```

### 后台审计固定时的路径校验开销

固定后台审计和事件循环分发，在包含 L3、L4、R3、R4 的原速长窗和独立 USB 窗口中各做两对零运动复测。唯一对照项是相邻连杆全范围间隙证明。每次启动复核 `link2_0` 和 `link3_0` 在 J3 硬限内的模型间隙下界为 0.066 mm，其余碰撞对逐点检查。16 份工作进程清单均无运动帧。原录制四条动作各两遍完整覆盖。 [原录制配对](../reports/teleop_long_diagnosis_20261207_211846/same_loop_queued_geometry_original/comparison.json) · [独立 USB 配对](../reports/teleop_long_diagnosis_20261207_211846/same_loop_queued_geometry_holdout/comparison.json)

| 完整网格 → 相邻连杆证明 | 原录制长窗 | 独立 USB 窗口 |
|---|---:|---:|
| 路径校验线程 CPU p95 的逐轮中位数，左／右 | 7.50／7.37 → 0.55／0.55 ms | 7.84／6.60 → 0.39／0.33 ms |
| 收帧到候选 p95 的配对差中位数，左／右 | −1.04／−0.80 ms | −5.47／−4.67 ms |
| 最长候选间隔 | 31.34 → 36.57 ms | 30.30 → 32.27 ms |
| 超过 40 ms 的候选间隔／超期 | 0／0 → 0／0 | 0／0 → 0／0 |

几何证明减少了校验 CPU 时间，但两个窗口的最长间隔都有所增加。结合各窗口样本量，保留该组合做零运动候选。本批覆盖候选规划，长程实时双臂仍需实机验收。 [标注动作逐段数据](../reports/teleop_long_diagnosis_20261207_211846/same_loop_queued_geometry_original/marked_comparison.json) · [长窗阶段分布](../reports/teleop_long_diagnosis_20261207_211846/same_loop_queued_geometry_original/stages.json) · [长窗同轴图](../reports/teleop_long_diagnosis_20261207_211846/same_loop_queued_geometry_original/figures/host_pause.png) · [独立窗口阶段分布](../reports/teleop_long_diagnosis_20261207_211846/same_loop_queued_geometry_holdout/stages.json)

```bash
source ./activate_quest.sh
work=reports/teleop_long_diagnosis_20261207_211846
python scripts/quest_raw_preview.py "$work/reader_event_replay_source" \
  --bimanual-window 1092194:1094749 --pre-roll-s 2 --compare adjacent-clearance \
  --fixed-audit-mode queued --world-stream-transport event-loop --repeats 2 \
  --output reports/后台审计下的几何复测
```
