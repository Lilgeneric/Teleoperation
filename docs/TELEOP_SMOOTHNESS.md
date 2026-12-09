# Quest 2 × OPEN NERO 顺滑度实验

本文保存顺滑度研究工作区的实验记录与复现命令。命令中的研究脚本和试验选项对应当时的工作区代码。文中的 `data/` 和 `reports/` 引用指向原工作站保存的录制和报告。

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

1,117 个离线控制点的 Quest 序号、时刻、七轴目标和投影状态逐点一致，各条规划耗时 p95 从 1.70–2.56 ms 降到 0.37–0.82 ms。原速双臂零运动预演覆盖八条，四个逐臂窗口的候选验证线程 CPU p95 从 6.80–7.94 ms 降到 0.59–0.63 ms。收帧到候选 p95 的配对变化中位数为左 +0.35 ms、右 +0.12 ms。常规遥操入口继续使用完整网格检查，研究批次可以显式比较两种实现。 [离线逐点核对](../reports/teleop_long_diagnosis_20261207_211846/adjacent_clearance_eight_offline/identical_targets.json) · [零运动分段 CPU](../reports/teleop_long_diagnosis_20261207_211846/adjacent_clearance_planner_review.json)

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
