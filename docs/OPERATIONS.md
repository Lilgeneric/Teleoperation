# 本机操作手册

运行目录为 `/home/generic/projects/Teleoperation`。常用命令均由 `quest_session.sh` 加载本机运行环境。代码入口、算法和厂家差异见[架构与算法说明](ARCHITECTURE.md)。

## 开机与连接

1. 给工作站与 NERO 上电，确认物理 CAN 连接。工作站重启后若 CAN 接口未启用，按下面命令恢复两路 1 Mbps 通信，然后检查驱动。
2. Quest 与工作站使用互通的 Wi-Fi。首次恢复无线 ADB 或头显重启后无线调试不可用时，把 USB 数据线接回工作站，在头显确认 USB 调试授权，再运行 `wifi`。终端显示已核验序列号后可以拔线。需要全程走线时，遥操和采集命令使用 `--transport usb`。
3. 看 `input-status`。当前浏览器尚无沉浸式追踪时，在 Quest 页面用右手柄指向「进入手柄追踪」并扣食指扳机。头显重启、浏览器退出或系统终止 WebXR 后，可能需要再点一次。当前页面追踪仍在持续时，切换本机遥操或采集通常可复用它。

```bash
cd /home/generic/projects/Teleoperation
sudo bash ./scripts/configure_can.sh can0 can1
./scripts/quest_session.sh drives
./scripts/quest_session.sh wifi
./scripts/quest_session.sh input-status
```

`wifi` 使用已登记头显并核验身份。若确认路由器给头显分配了新地址，可执行 `./scripts/quest_session.sh wifi --ip 新地址`。不要沿用旧报告里的地址。头显仍显示系统 Wi-Fi 列表时，Wi-Fi/ADB 已连通和 WebXR 已进入是两个状态，以 `input-status` 中的可见心跳、帧龄和双手状态为准。

新克隆未带本机的头显登记和历史 HOLD 记录。首次登记时通过 USB 授权，在 `./scripts/adb.sh devices` 中确认头显序列号，然后执行 `python3 ./scripts/connect_quest_wifi.py --serial 头显USB序列号`。实机入口所需的 HOLD 记录由现场验收生成或从本机备份恢复。

颈挂时，让头显前方摄像头持续看到双手柄，并保持头显相对胸口的佩戴角度。默认 `--headset-mode desktop` 会尝试唤醒显示并模拟接近状态，以便维持追踪。看到「未看到手柄」时，将双手放回视野，松开跟随键，等状态恢复后重新按下。

## 先预演，再上电跟随或采集

日常选用 `device`，两臂都采用 0 ms 提交相位和完整网格检查。需要转腕时加 `--rotation`，采集诊断时再加 `--capture-baseline`。研究回放的提交余量和重定时参数按资格文件使用。 [当前策略和维护指南](TELEOP_CODE_GUIDE.md#当前选用的遥操策略)

日常 `teleop` 和 `record` 默认跟随至模型和设备允许的范围。关节硬限位保留约 5° 余量，TCP 和单关节步进速度使用本台设备回读的上限，关节加速度仍用设备回读值。启动时会打印速度上限，实际跟随速度取决于手柄输入、当前姿态及编码器反馈。如需以本场实测起点限幅，可用 `--follow-radius-mm` 指定 5–75 mm 的 TCP 和模型连杆位移范围，或用 `--posture-window-deg` 指定单关节偏移。松开再按 X/A 会重建手柄锚点，显式设置的范围仍以同一起点为中心。遇到软件工作区边界时向回拉即可继续跟随。

运行中驱动报 `collision_status` 或 `0x70` 时，会话锁定运动并继续只读采集。若启动预检已读到报警，实动命令立即退出；可用 `--preview` 观测。工作台、线缆、夹爪开合和两臂外部净空仍需现场核对。

2026-12-09 的首次录制事故前，两臂实测 TCP 最大偏移分别约 514 mm 和 407 mm。随后用同一场的 7,226 个目标验证了首版 TCP 软限位。第二场在 75 mm TCP 限位内重现 J1 报警，随后加入模型连杆限位并把默认范围收至 30 mm。 [首版软限位回放结果](../reports/quest_device_soft_workspace_20261209.json)

第二场的 1,063 个采样在模拟编码器下重算，双侧模型连杆点最大偏移均在 30 mm 内。与旧约束相比，规划 CPU 耗时 p95 左臂由 2.61 ms 增至 3.58 ms，右臂由 1.62 ms 增至 3.39 ms。这是单拍规划耗时，实际响应与 J1 故障原因仍需现场复核。 [复现片段离线对照](../reports/quest_follow_repeat_fault_20261209.json)

排查期间，日常跟随加过 50 mm/s 和 20°/s 的应用限速。现已恢复到 [第一次 J1 报警前](../data/quest_20261209_072212_9golojkx/can1/manifest.json)的设备读回限速策略，新启动的普通采集与遥操均沿用。

开启 `--rotation` 时，快速平移靠近关节边界会降低转腕在 IK 中的权重，并在冗余方向给关节留出余量。这样可以多保留一部分手柄平移，个别姿态的转角跟踪误差会增加。位移目标仍按 1:1 计算，松键后保持。 [同输入离线对照](../reports/quest_limit_tracking_20261209/results.json)

| 动作 | 左侧 | 右侧 |
| --- | --- | --- |
| 按住跟随，松开保持 | 左 X → 左臂 `can1` | 右 A → 右臂 `can0` |
| 立即脱离跟随 | 左 Y | 右 B |
| 跟随期间控制夹爪 | 左食指扳机，第一次按打开，下一次按闭合 | 右食指扳机，第一次按打开，下一次按闭合 |

夹爪在松开食指扳机后继续到达已选开度并保持，每次切换前先松开扳机。普通跟随的夹爪目标速度上限是 1,000 mm/s，实际开合时间取决于反馈和负载。松开 X/A、按下停止键或丢失追踪时，夹爪保持当时的开度；恢复跟随后重新扣扳机才会改变开度。

先用零输出预演检查追踪、按键和模型目标。预演仍需要对应的 CAN 反馈，以便从真实关节位置计算目标。

```bash
./scripts/quest_session.sh teleop --transport wifi --arms both --preview
```

确认双臂、夹爪、线缆和计划路径净空后，在可观察机械臂并触及急停的位置启动实机。默认只跟随平移。加入 `--rotation` 后同时跟随转腕。`--arms can1` 或 `--arms can0` 可选择单臂。

```bash
cd /home/generic/projects/Teleoperation

# USB · 遥操并采集
./scripts/quest_session.sh record --transport usb --arms both --site-clear --rotation

# Wi-Fi · 遥操并采集
./scripts/quest_session.sh record --transport wifi --arms both --site-clear --rotation
```

只需遥操时，使用对应的 `teleop` 命令。两种模式都会打开监视工作台。

```bash
# USB · 仅遥操
./scripts/quest_session.sh teleop --transport usb --arms both --site-clear --rotation

# Wi-Fi · 仅遥操
./scripts/quest_session.sh teleop --transport wifi --arms both --site-clear --rotation
```

在常规 `device` 遥操或采集上加 `--certified-adjacent-clearance`，可在启动时用本机机器人模型核验相邻连杆全关节角范围内的自碰撞间隙。通过证明的网格对使用已核验的结论，其余对继续逐点检查。所有网格对均无法证明时继续使用完整网格检查。先用同一选项做零运动预演。会话 `manifest.json` 保存证书和一次性核验耗时。 [几何证明与对照数据](TELEOP_SMOOTHNESS.md#相邻连杆全范围自碰撞证明)

```bash
./scripts/quest_session.sh teleop --transport usb --arms both --preview --rotation \
  --certified-adjacent-clearance --capture-baseline
```

采集在三路相机就绪后开始，Quest 在后台接入。看到「录像继续，等待手柄追踪」时，本条会保存当前可用画面和反馈。工作台显示「输入重同步」时，可继续按住跟随键，主机收帧恢复稳定后会以当前手柄和实测末端重新接手。如果显示「等待追踪」或「等待松键」，查看头显是否仍在追踪页，将手柄放回视野，松开跟随键，等状态恢复再按下。`--keep-quest-boundary` 可沿用当前头显的边界设置。若头显边界窗口暂停 WebXR，本条录像会继续并保留输入缺口，机械臂等待有效追踪。

若提示「Quest 当前仅有方向追踪（3DoF）」，说明 Quest 浏览器当前给出的是估算位置。房间坐标系标识只用于识别会话。追踪页会等待短时丢踪自行恢复。在前台持续 12 秒收不到真实位置时，追踪页会结束失效的会话并回到「进入手柄追踪」，即使该会话从第一帧就没有位置也一样。若旧页面仍持续发送无效位置，主机会尝试重新打开一次追踪页。保持摄像头能看到光线充足的房间，必要时在头显设置中确认位置追踪已开启，然后点一次「进入手柄追踪」。头显和手柄位置恢复后，松开 X/A，再按下接手。已经开始的录像会继续。

### 工作台和切条

`teleop` 和 `record` 会自动启动或复用工作台，有桌面时会尝试打开浏览器。也可在工作站手动打开 `http://127.0.0.1:8765/`。工作台显示三路 RGB 和帧率、Quest 输入及帧龄、双臂跟随和重同步状态、末端与夹爪反馈，以及控制周期、IK、CAN 和主机收帧到提交耗时。预览与录制共用同一相机源。需要仅运行命令行时，加 `--no-dashboard` 跳过自动启动。也可单独用 `./scripts/quest_session.sh dashboard` 启动常驻工作台。

录制时可用工作台或 Quest 手柄切条。手柄操作前，**松开 X、A、Y、B**，保持头显能同时看到两个手柄。握住手柄侧面由中指操作的侧握把约 0.7 秒，动作触发后松开再操作。

| 手柄操作 | 录制结果 |
| --- | --- |
| 左手侧握把 | 保存当前条并开下一条 |
| 右手侧握把 | 将当前条标为已重录并开新条，原条仍可回看 |

两边侧握把同时捏时，先松开两边再重做。仅遥操模式没有录制条目。食指扳机在跟随中继续控制夹爪。工作台与命令行共用当前会话，也可以在另一个终端切条、重录或停止。

```bash
./scripts/quest_session.sh next
./scripts/quest_session.sh redo
./scripts/quest_session.sh stop
```

`stop`、Ctrl+C 或 Ctrl+Z 都会结束当前会话并保存，已使能手臂进入保持或继续由已触发的固件保护接管。等启动终端退出后再开始下一场。若在控制进程准备好前停止，`session.json` 的 `stopped_before_ready` 会标出提前结束的通道。若升级前的旧会话已被 Ctrl+Z 挂起，在原终端用 `jobs -l` 找到任务并用 `fg` 恢复，然后用 Ctrl+C 正常结束。结束机器人会话后，头显输入服务可以继续供下一次启动复用。长期不用时可以关闭输入服务，并用 `boundary status` 查看 Quest 开发者边界状态。若会话异常结束后仍需恢复，先结束当前会话，再运行 `boundary restore`。

```bash
./scripts/quest_session.sh input-stop
./scripts/quest_session.sh boundary status --transport wifi
./scripts/quest_session.sh boundary restore --transport wifi
```

## 使能、失能与故障排查

```bash
# 只使能并保持当前位姿。先结束遥操，保持松键并确认现场净空
./scripts/quest_session.sh enable --arms both --site-clear
./scripts/quest_session.sh drives

# 结束会话后，确认每臂均有稳定的非手持承托，再逐侧失能关节和夹爪
.venv/bin/python scripts/nero_disable.py can1 --supported --gripper
.venv/bin/python scripts/nero_disable.py can0 --supported --gripper
./scripts/quest_session.sh drives
```

| 现象 | 先检查什么 |
| --- | --- |
| 旧版本报 `[Errno 11] Resource temporarily unavailable` 或新版提示占用 | 先结束原会话并等待保存完成。若原终端显示任务已挂起，用 `fg` 恢复后按 Ctrl+C |
| `WAIT_QUEST_TIMING` / 输入重同步 | 主机收帧短时中断后出现积压，运动暂停。若 Quest 时钟、参考系和同侧按键连续，待积压消退后从实测位置自动接手，继续按住原跟随键即可 |
| `WAIT_INPUT` / `Quest input READY` / 等待松键 | 看 `input-status` 是否同时收到两只手柄，浏览器是否仍在前台。实际丢踪或长时间断流后，将手柄放回视野，松开 X/A 再按下 |
| `TARGET_LIMIT / HOLD` | 目标接近模型、设备或验向边界。将手移回可达方向，或松键后从实测姿态重新接手 |
| `motion_inhibited` / `collision_status` / `driver_error_status` | 用 `drives` 确认哪一臂、哪个关节，再按下面的碰撞锁存流程恢复 |
| `现场运动已暂停` | 本工位为指定通道保留了现场联锁。核对记录的故障和现场维修验收结果，驱动位清零后仍会显示这条状态 |
| CAN `DOWN` / `BUS-OFF` | 结束会话，核对电源和物理 CAN，再运行 `sudo bash ./scripts/configure_can.sh --restart can0 can1`，随后用 `drives` 确认反馈 |
| 采集在继续，运动被相机锁定 | 从工作台和 episode 的 manifest 查出掉线相机，核对 USB、`/dev/v4l/by-id` 和实时画面，再重新开场 |

### 失能重新摆位后仍报 `0x30`

`0x30` 表示该关节的 `collision_status` 和 `driver_error_status` 仍置位，使能位已清零。`0x70` 表示同一组报警外加使能位。失能后用 `drives` 回读，按实际状态决定是否需要单关节清错。若同一关节报警复现，停机核查接触、线缆和驱动后再验收。2026-12-09 的[复现记录](../data/quest_20261209_080712_vlkt23lz/session.json) 中，左臂 J1 报警前实测 TCP 偏移约 15 mm，模型肘部点偏移约 40 mm。

同日 [30 mm 工作区内的复现](../data/quest_20261209_084038_ox0q54hl/session.json) 发生在左手松开 X 后的 HOLD。距最后一条左臂跟随指令约 534 ms，当时模型连杆最大偏移约 18 mm。该次临时现场暂停已按操作者要求解除，解除前回读显示左臂全关节及夹爪失能、两臂驱动预检正常。若报警再次出现，以故障联锁和只读诊断为准。 [事故诊断记录](../reports/quest_can1_j1_repeat_20261209/report.json)

1. 若终端仍在录制，先运行 `./scripts/quest_session.sh stop`，等启动终端退出。双手保持松开 X/A 和扳机。
2. 从活动范围外确认故障臂稳固承托，腕部和夹爪无接触，线缆无顶压或拉紧，人员退出。运行 `drives`。如果对应臂的关节或夹爪仍使能，先按上面的失能步骤处理并回读。只有检测到孤立的单关节 `0x30` 且本臂和夹爪都已失能时，预检才会提示具体清错命令。
3. 按终端提示清一次指定关节，再运行 `drives`。下例仅对应左臂 `can1 J1`。清错使用 [AgileX SDK 的单关节错误清除接口](../pyAgxArm/docs/nero/nero_api.md#关节错误清除--clear_joint_error)，完成后回读七个关节和夹爪的失能状态。

   ```bash
   ./scripts/quest_session.sh clear-collision --arm can1 --joint 1 --supported
   ./scripts/quest_session.sh drives
   ```

4. `drives` 返回成功且两侧均显示「驱动预检正常」后，确认新的运动路径净空。若 Quest 刚重启，参考[开机与连接](#开机与连接)，看 `input-status` 是否持续显示 `left,right` 或 `right,left` 和更新的帧号。无线 ADB 核验成功表示工作站已连到头显，双手 WebXR 回传由 `input-status` 单独确认。然后重新发起双臂采集，松开 X/A，等控制端就绪后重新按下。

   ```bash
   ./scripts/quest_session.sh record --transport wifi --arms both --site-clear --rotation
   ```

如果清错后 `0x30` 仍在，或刚恢复就再次报警，保持停机并检查接触、承托、线缆及 J1 驱动故障。保存 `drives` 输出和该会话的 `can1/manifest.json` 供排查。日常开机先运行 `drives`，前一场有碰撞时先走上述流程再开拍。采集入口只读预检，由单关节恢复入口在确认现场后清报警。

`camera_a startup … frames=0` 表示该次相机尝试未收到足够的帧。后续出现「相机重试成功」并打印 `EPISODE` 说明已达到相机启动门槛。该次 [episode 清单](../data/quest_20261206_225109_j8k6lw7j/episode_0001/manifest.json) 三路各保存了 472 帧，两臂的实发示教指令均为 0，因此只用于故障观测。

## 调整映射与重新标定

- 佩戴角度显著变了时，先结束会话，运行 `./scripts/quest_session.sh align --transport wifi`。按终端提示，保持头显和左手静止，用右 B 标记一段朝立柱的前推。
- 双臂安装变了时，在两臂失能条件下运行 `./scripts/quest_session.sh calibrate --transport wifi`，按终端提示做三段动作。`config/dual_nero.xacro`、`config/quest_axes.json` 与头显安装标定分别表示不同的变换。
- 只修正已经确认反向的一条平移轴时，结束会话，在 [quest_translation.json](../config/quest_translation.json) 把对应的 `left_right`、`up_down` 或 `forward_back` 在 `1` 和 `-1` 之间切换。两臂共用这三项。先用 `--preview` 验证前后、左右、上下，再恢复实机。轴向互换应查安装标定，三个符号只控制正负。

## 记录位置和离线回看

### 顺滑度实验备查

顺滑度测试使用 [Quest × NERO 时间轴和实验说明](TELEOP_SMOOTHNESS.md)。`teleop --preview --rotation --capture-baseline` 可以在零运动条件下保存双手轨迹、控制器候选目标和 CAN 反馈。原始帧与各臂事件日志按主机单调时钟对齐。

现有八条长程录制的空间与速度筛选、对照图和复现命令见 [原始动作的速度下界与离线逆解](TELEOP_SMOOTHNESS.md#原始动作的速度下界与离线逆解)。该筛选直接使用录制时的位姿和采样时间，保留 1:1 映射。

完整真机回放使用独立的研究批次，先运行同一计划的零运动往返。已获现场确认的批次按计划限速执行并复核回位。要查看回放随原录制进度的跟踪误差，先用 `quest_research_metrics.py --full-path-qualification` 生成实测结果，再用 `quest_clearance_timeline_plot.py --physical-metrics` 叠加编码器。R1 的完整实机结果、时间伸缩和对照图见 [单批全程实机与回位](TELEOP_SMOOTHNESS.md#r1-单批全程实机与回位)。

L2、R2 的逐轴回放分别使用一个固定路径批次，现场确认记录绑定每个关节的停止阈值。编译和零运动命令见 [单批逐轴范围](TELEOP_SMOOTHNESS.md#l2r2-单批逐轴范围)。

对已经实机验证的长路径，用 `quest_qualified_retime.py` 比较同一关节路径的局部时钟，再用原实机编码器及提交耗时做离线核对。通过的候选经 `prepare-qualified` 生成独立批次，按同一批次完成零运动预演。 [八条时钟对照及 R2 实机复现](TELEOP_SMOOTHNESS.md#基于八条实机路径的局部重定时)

整段关节拟合可以用 `quest_joint_retime.py --preview-variant matched-jerk` 生成只读计划，随后用 `quest_research_batch.py simulate` 和 `run` 查看 50 Hz 候选时序、实机起始编码器和往返几何检查。标记为只读的计划不能用 `--execute` 执行。 [整段回放参数与命令](TELEOP_SMOOTHNESS.md#长程关节路径和回放时钟)

对已经完成整臂与对臂净空核验的完整路径，可用 `quest_research_batch.py prepare-qualified` 生成独立批次。批次绑定静止臂的编码器参考姿态，以及相对起始 HOLD 的整臂扫掠停止阈值。每轮检查下发候选和新鲜编码器的网格位置，触发阈值后停止该批次并按故障保持。旧批次可用于读日志或离线复现。先对新版批次运行零运动预演，随后按确认的现场范围执行并逐轮验证回位。 [全程批次复测](TELEOP_SMOOTHNESS.md#l3l4-新版全程复测) · [截期停批与回位命令](TELEOP_SMOOTHNESS.md#l3-新路径的实机复测与单程回位准备)

普通 device 遥操可用 `--right-submit-phase` 显式开启右臂 10 ms 提交相位。先用下面的命令核对追踪和松键保持，再在核对实际往返净空、空夹爪及急停可达后，以 `--site-clear` 取代 `--preview` 进入现场遥操。默认节拍为 0 ms，左臂沿用现有节拍。右 A、左 X 和 1:1 映射继续适用。现场实机遥操使用新节拍的响应仍待复测。 [相位数据与复现命令](TELEOP_SMOOTHNESS.md#原速混合动作验证)

```bash
./scripts/quest_session.sh teleop --arms can0 --preview --rotation --right-submit-phase
```

零运动参数扫查还可用 `--right-preview-submit-ms` 调整相位，或用 `--right-preview-min-submit-ms` 比较同次接手内的最小候选间隔。 [预演和源帧回放](TELEOP_SMOOTHNESS.md#实时输入提交相位预演)

用 `quest_raw_preview.py --bimanual-window` 可以把同一段原始 Quest 输入送给两个零运动工作进程，从当前编码器读数对照两臂规划节拍。`--compare worker-affinity` 和 `--compare queued-audit` 分别对照 CPU 分配和后台日志写入。 [双臂预演命令和时间轴](TELEOP_SMOOTHNESS.md#双臂并发的-cpu-分配与后台审计)

`--compare world-stream` 通过本机 Quest WebSocket 和 HTTP 服务重放原始到达间隔，对照现有线程等待和同事件循环分发。也可用 `quest_world_stream_ab.py` 在无需连接 CAN 的情况下量出两路收帧差及长间隔。 [帧分发对照与命令](TELEOP_SMOOTHNESS.md#quest-服务的双路帧分发)

比较后台审计时可用 `--world-stream-transport event-loop` 固定帧分发，配合 `--record-raw` 逐臂保存并核对同一原始 Quest 负载、设备采样时间和主机到达时间。 [固定帧分发后的后台审计复测](TELEOP_SMOOTHNESS.md#固定帧分发后的后台审计复测)

比较几何校验时，可组合 `--compare adjacent-clearance --fixed-audit-mode queued --world-stream-transport event-loop`，让两组使用相同的后台审计和帧分发。相邻连杆证书由各次预演启动时重新核对。

用 `quest_bimanual_pilot.py` 可从双方同时持键的原录制片段生成 1:1 共钟往返计划。`quest_bimanual_preview.py` 用实时编码器和 50 Hz 共钟逐点校核两臂候选。两臂保持在各自的起始 HOLD，CAN 为纯接收。按 `Ctrl+C` 结束该预演并保留日志。完整的逐臂实机回放继续使用现场确认后的研究批次入口。 [共钟计划、预演和绘图命令](TELEOP_SMOOTHNESS.md#双臂共钟往返的只读核验)

用 `quest_bimanual_response.py fit` 从已验收的逐臂实机往返拟合反馈响应，再用 `compare` 在共钟预演日志上比较候选提交相位、运动中的反馈前导和模拟回位。该入口用于离线仿真。 [拟合、相位结果和复现命令](TELEOP_SMOOTHNESS.md#实测反馈拟合后的双臂共钟仿真)

用 `quest_bimanual_sdk_trial.py` 可在隔离的虚拟 CAN 中核对 SDK 目标帧和半组故障处置。日志记录两路提交间的编码器、发送尝试、已返回的帧和停批后各臂的 HOLD 结果。 [虚拟提交与停批复现命令](TELEOP_SMOOTHNESS.md#双臂-sdk-提交与半组故障核验)

使用 `quest_bimanual_live.py qualify` 给精确的双臂共钟计划做现场匹配预演。默认资格为四轮相位对照。`--per-arm-release` 使用分臂速度放行和同一 40 ms 截期，资格为两轮 0 ms。`--inspect-latched-stop` 只供保留原 STOP 时收集零运动证据。实机 `run` 要求 STOP 已按现场授权处理，并核对资格文件、当前 HOLD、往返净空、看护与物理急停。批次中可用 `quest_session.sh stop` 或物理急停。若实际发送后触发联锁，先按停批日志核对现场姿态和故障。 [双臂实机匹配预演与执行命令](TELEOP_SMOOTHNESS.md#双臂实机入口与本批范围核验) · [分臂放行实测](TELEOP_SMOOTHNESS.md#分臂放行的双臂实测)

`quest_bimanual_return_retime.py` 可从已规划往返中去掉回程开头重复的双臂静止目标。保留转向前双臂验稳和全部移动目标，生成的新计划仍走纯接收预演、虚拟 SDK 和现场资格流程。 [双臂回程紧凑版及实测](TELEOP_SMOOTHNESS.md#缩短双臂回程前的重复驻留)

`quest_qualified_retime.py --smooth-fixed-clock` 用已有实机整段路径做固定 Quest 相位的关节平滑对照。先用 `--screen-candidate` 回灌原实机反馈和提交时序，再走 `prepare-qualified` 及匹配的零运动往返。实机后分别用 `quest_research_metrics.py --full-path-qualification` 生成新旧指标，再将新版指标 JSON 与 `--fixed-phase-reference` 指定的旧版指标配对，核对原始位姿和每个计划点的相位相同。对于回放时钟改动后的实机对照，可用 `--retimed-phase-reference` 在共有原始 Quest 样本上比较跟踪误差，并在各自物理时钟上计算反馈动力学。原速在线试验可用 `--all-offline-phases` 评分起步、反向和同时平移转腕。 [固定相位与原速试验](TELEOP_SMOOTHNESS.md#长轨迹原速方向对照与固定相位平滑)

对固定相位平滑版探索提速时，可在 `quest_qualified_retime.py --retime-smoothed-index` 加 `--preserve-smoothed-bands`，保留平滑计划在 2、4、8 Hz 下的三项跃度 p95。新版实机指标经 `--retimed-phase-reference` 配对后，会把 50 Hz 求导得到的跃度按 0.30 s 原 Quest 时间窗比较。两份指标均需用 `--full-path-qualification` 生成，才能按每窗共同覆盖的 Quest 样本配对。 [筛选与实机逐段结果](TELEOP_SMOOTHNESS.md#提速后的分段跃度与多带宽筛选)

实机时可另开 `quest_joint_can_capture.py` 纯接收四组关节帧。离线用 `--capture` 和 `--batch` 对齐成功回位的实机批次，`--start-index` 取资格文件的 `test_start_tick` 可排除进场。报告同时给出共同时间范围、50 Hz 样本数和多带宽跃度，便于核对 SDK 快照与原始 CAN 的差别。 [带宽核对与原始数据](TELEOP_SMOOTHNESS.md#原始-can-与-sdk-快照的多带宽核对)

已有完整资格记录的动作可用 `quest_swept_motion.py --wrist-tracking-floor-deg 0.30`，按每个原始 Quest 相位的计划转角误差加 0.30°，计算刚性腕部受到方向净空时的必要平移误差。若局部还有改进空间，`quest_qualified_retime.py --refine-fixed-clock` 会在相同的 Quest 相位和输出节拍下比较关节位置修正，检查完整扫掠、速度和各带宽跃度。候选带着原始资格摘要走 `--screen-candidate`；该步骤要求同一基线路径已实机往返并复核回位。 [L1 误差下界、对照和离线命令](TELEOP_SMOOTHNESS.md#固定相位的局部位置误差修正)

八条长轨迹的固定相位配对均有完整限速实机记录。比较跟踪时用两轮共同覆盖的原始 Quest 样本，比较跃度时用 50 Hz 编码器栅格和相同滤波。实机配对时可加 `--repeat-labels` 和 `--quest-session`，按原始 Quest 序号分别比较每次重录动作。更改关节轨迹后，沿用 `--screen-candidate` 和 `prepare-qualified`，对新计划重新完成零运动往返，并核对其现场确认范围后再执行。 [逐条实机结果](TELEOP_SMOOTHNESS.md#八条完整固定相位实机对照) · [逐遍验收](TELEOP_SMOOTHNESS.md#按原录制重复动作验证实测顺滑度)

实机批次沿用现场已经核实的路径净空、看护和急停条件。项目操作者已授权在这些条件和已核实范围内连续试验。每个新计划仍需匹配零运动结果和编码器起点，复用的现场范围须与批次的逐轴、TCP 和整臂限额一致。触发联锁即停批并保留日志，实际回位后再核对编码器。用 `quest_joint_can_capture.py --phase-qualification` 与 `quest_research_metrics.py --native-phase-reference` 复现局部修正前后的跨带宽对照。 [L1 实机配对](TELEOP_SMOOTHNESS.md#l1-局部位置修正实机对照)

优先版本和对应的实机回位证据见八条回放索引。R2 的优先版本在同一关节路径上使用周期内 6 ms 的提交相位，配套命令可复验零运动和分析新旧下发时钟。 [八条回放索引](../reports/teleop_long_diagnosis_20261207_211846/eight_selected_paced_replays.json) · [R2 节拍实测](TELEOP_SMOOTHNESS.md#r2-同路径的-6-ms-提交实测)

`quest_bimanual_full_screen.py --pair L3 R3` 可在同一原 Quest 时间轴上对两条完整限速路径做共钟离线筛选。用 `quest_bimanual_full_roundtrip.py` 加入当前 HOLD 接续和共钟回程，再通过纯接收入口核对完整往返与反馈时序。完整实机批次使用单独的网格保护、现场资格及同一 CPU 亲和性。实机后用 `quest_bimanual_metrics.py` 分析双臂提交和编码器。两臂的原始采集可分别用 `quest_joint_can_capture.py --paired` 在原 Quest 活动段对齐比较。 [完整往返](TELEOP_SMOOTHNESS.md#l3r3-完整往返与纯接收预演) · [逐拍网格保护](TELEOP_SMOOTHNESS.md#l3r3-逐拍网格保护与长程准入) · [L3/R3 实机结果](TELEOP_SMOOTHNESS.md#l3r3-首次完整双臂实动)

长程双臂回放可使用带网格位移证书的匹配计划，逐拍核对反馈与净空。`quest_bimanual_envelope.py` 可对已有实机日志复算完整网格与证书的耗时和余量。启用证书的计划从当前两臂 HOLD 重建接续，再使用同一带保护计划做零运动往返和实机准入。 [证书验证和复算命令](TELEOP_SMOOTHNESS.md#l3r3-编码器网格位移证书) · [L3/R3 同轨实机 A/B](TELEOP_SMOOTHNESS.md#l3r3-位移证书实机对照)

完整长程回放的原路回程可用 `quest_bimanual_return_retime.py --independent-holds --trim-intermediate-holds` 压缩重复静止目标。该入口保留各臂移动目标的次序、前向活动时钟和末端验稳，重新检查两臂任意相对相位的模型分隔。准入使用重建后的 HOLD、扫掠包络和相同计划的匹配预演。 [紧凑回程和复现命令](TELEOP_SMOOTHNESS.md#其余双臂组合的整段离线检查) · [L4/R4 基准实机](TELEOP_SMOOTHNESS.md#l4r4-首次完整双臂实动)

若紧凑计划在 40 ms 截期内容易用完速度放行余量，可用 `quest_bimanual_pacing.py 当前往返计划.json --max-step-interval-ms 14 --output 新往返计划.json` 局部重定时。用新计划重建扫掠包络和零运动证据。长程分臂放行将停批时测得的两臂 SDK 开销与匹配预演的分阶段耗时回灌，验证六个时间偏移后再运行 `quest_bimanual_live.py qualify --per-arm-release`。实机同时用 `quest_joint_can_capture.py can1 --feedback-status --output 左路.jsonl` 和对应的 `can0` 命令记录原始关节、驱动、夹爪和控制器反馈，各帧保存接收墙钟与主机单调时间。分析时使用 `--paired`。 [局部步进余量、实机结果和对照图](TELEOP_SMOOTHNESS.md#l4r4-局部步进速度余量)

完整回放通过后，两轮原始 CAN 可分别加 `quest_joint_can_capture.py --paired --paired-return`，再以 `quest_research_metrics.py 候选.json --paired-return-reference 基准.json --output 对照.json` 对齐相同的移动关节目标。分析以实际提交及反馈时钟做 50 Hz 重采样，匹配截在变更的回位桥接之前。 [回程实测和截期排查](TELEOP_SMOOTHNESS.md#l4r4-紧凑回程截期停批与原路回位)

双臂长程回放在前向提交截期联锁后，可用 `quest_bimanual_recovery.py observe 事故目录` 核对原 STOP 下的双臂编码器。符合原路回位资格时，`quest_bimanual_recovery.py prepare 事故目录 --output 零运动目录 --execute-output 回位目录` 核验事故摘要、已提交点和原网格边界。首道提交检查超期的回位资格要求被拒拍两路均无发送尝试、双臂已执行 HOLD，且原始审计的帧数与已提交前缀吻合。回位只沿已下发路径反向进行，需通过匹配预演。带逐轴范围的路径按原验收起点校验关节边界，回位速度仍限 TCP 10 mm/s、单关节 5°/s。`run` 核对资格摘要并保留同一 STOP。 [现场回位实测](TELEOP_SMOOTHNESS.md#l4r4-紧凑回程截期停批与原路回位) · [L2/R2 截期处理](TELEOP_SMOOTHNESS.md#l2r2-共钟逐臂范围)

用 `quest_bimanual_deadline.py 事故摘要.json 往返计划.json --moving-prefix --output 报告.json` 将停批前实机完成的成对下发耗时回灌到新计划的六种时序偏移。被拒拍的 SDK 耗时没有样本，由隔离虚拟 SDK 另行验证首道检查超期时的停发与双臂 HOLD。用 `quest_bimanual_envelope.py 事故目录 --include-interrupted-prefix --compare-planned-cache --output 复算.json` 对已提交前缀做网格检查耗时对照。 [L2/R2 复盘与时序证据](TELEOP_SMOOTHNESS.md#l2r2-共钟逐臂范围)

带网格保护的双臂回放在每拍原时刻前 8 ms 启动准备，最终反馈门仍在放行后读取。资格文件和虚拟审计绑定相同准备时序。若本轮使用 `--inspect-latched-stop` 保留了已回位验证的截期 STOP，实机入口可附 `--resume-recovered-stop 回位目录/verified_return_metrics.json`。该入口核验原事故、回位证据、两臂 HOLD、现场限额和资格摘要。在设备锁内完成起点检查后归档原标记，检测到后续 STOP 或故障即停止。 [准备时序与回位链](TELEOP_SMOOTHNESS.md#l2r2-共钟逐臂范围)

L2/R2 用 `quest_bimanual_full_roundtrip.py 共钟计划.json --labels 动作标签.json --wrist-scopes --output 往返计划.json` 复用两条已执行单臂的逐轴与 TCP 限额，再按完整往返入口生成扫掠包络和带保护的零运动资格。 [逐臂范围和仿真](TELEOP_SMOOTHNESS.md#l2r2-共钟逐臂范围)

对已有完整往返的速度放行故障，用 `quest_bimanual_pacing.py 原计划.json --max-step-interval-ms 14 --output 局部放慢计划.json` 增加逐点提交余量。旧计划和重定时计划都使用各自的当前 HOLD 和同一原始 Quest 输入。为长程组合资格使用 `--per-arm-release` 时，匹配虚拟 SDK 要同时验证两道门的耗时、历史提交时序和在动故障，实机仍使用同一 40 ms 截期。 [局部重定时与门间预算](TELEOP_SMOOTHNESS.md#l4r4-局部步进速度余量)

采集驱动、控制器和夹爪原始反馈时，用 `quest_joint_can_capture.py can1 --feedback-status --seconds 300 --output 原始反馈.jsonl`。该模式同时保存内核墙钟时间、接收墙钟和主机单调时间，用于区分 CAN 帧间隔与墙钟突变。 [反馈检查实测](TELEOP_SMOOTHNESS.md#l2r2-共钟逐臂范围)

现场看护方已授权连续执行时，已核实范围内的后续实机试验沿用该授权，每轮仍记录计划摘要、范围、匹配预演和回位结果。批次监督器使用原有反馈年龄门槛，联锁记录会区分 SDK 聚合关节样本缺失、超龄和异常时间戳。 [提交时钟排查](TELEOP_SMOOTHNESS.md#r4-提交节拍与路径形状分离)

已采集原始 CAN 的两轮可分别由 `quest_joint_can_capture.py --phase-qualification` 生成同源相位指标，再用 `quest_research_metrics.py --native-phase-reference` 比较。回程联锁前已完整提交的前向可用 `--interrupted-forward` 分析，结果会保留回程中断标记。单程回位用 `quest_research_recovery.py` 独立准备，`--preview-only` 生成仅供预演的计划。回程中的对侧关节反馈停批需保留原 `stop`、联锁和批次结果，回位计划绑定这些记录，并仍须通过匹配预演、现场授权和新鲜反馈检查。 [反馈停批案例](TELEOP_SMOOTHNESS.md#r1-局部修正前向实测与反馈停批)

完整双臂 `--paired` 原始 CAN 分析也输出按原 Quest 样本对齐的跃度。比较单臂和双臂的不同回放时钟时，用 `quest_research_metrics.py 候选.json --native-retimed-phase-reference 基准.json --output 对照.json`。该入口要求同一臂、相同原始位姿和时间摘要，取两轮都有反馈的原始样本。 [同源样本实机对照](TELEOP_SMOOTHNESS.md#l3r3-位移证书实机对照)

需要定位实机跟踪误差时，运行 `quest_research_metrics.py --full-path-qualification`。输出的 `action_error_components` 给出计划、提交时差和编码器跟踪三段的共同 50 Hz 样本、各自 RMS 和总峰值处的方向投影。`scheduled_time_above_nominal_ms` 记录动作段累计节拍拉长；单步 SDK 到编码器的时差用 `action_sdk_to_encoder_delay`。 [真机分量和同轴图](TELEOP_SMOOTHNESS.md#真机位置误差按计划提交和反馈分解)

`--compare task-ramp` 比较现有逐轴加速和 25% 的任务空间加速混合，沿用相同的双臂零运动联锁。 [原速输入和双臂复测](TELEOP_SMOOTHNESS.md#原速输入的任务空间加速对照)

`--compare hold-clearance` 用完整网格作基线对照启动 HOLD 间隙复用。`--compare clearance-reuse` 在两组均启用相邻连杆全范围证明后做同一对照。也可用 `quest_research_rank.py --require-identical-targets` 复核离线目标逐点相同。 [HOLD 间隙验证与零运动命令](TELEOP_SMOOTHNESS.md#hold-附近复用逐对几何间隙)

### 常规记录与回看

终端会打印会话 `SESSION` 和本条 `EPISODE`。每条保存在 `data/quest_*/episode_*` 下。已有播放器可直接打开。要验证一个新条目是否包含有效示教，查看 `manifest.json` 的 `streams_overlap`、`common_s`、`reachable_commands_in_overlap` 和 `motion_inhibited`，再检查回看里的三路画面、指令与实测反馈。

```bash
# 将下面的历史样本路径换成自己的 EPISODE 路径
./scripts/quest_session.sh replay data/quest_20261202_094815_9ieh9bek/episode_0001
```

历史样本可直接打开[回看页面](../data/quest_20261202_094815_9ieh9bek/episode_0001/replay.html)或查看[覆盖清单](../data/quest_20261202_094815_9ieh9bek/episode_0001/manifest.json)。`replay` 默认在 episode 目录生成或更新回看文件。若要保留既有产物，可加 `--output /tmp/nero-replay.html`。
