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

| 动作 | 左侧 | 右侧 |
| --- | --- | --- |
| 按住跟随，松开保持 | 左 X → 左臂 `can1` | 右 A → 右臂 `can0` |
| 立即脱离跟随 | 左 Y | 右 B |
| 跟随期间控制夹爪 | 食指捏下收爪，松开张爪 | 食指捏下收爪，松开张爪 |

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

采集在三路相机就绪后开始，Quest 在后台接入。看到「录像继续，等待手柄追踪」时，本条会保存当前可用画面和反馈。工作台显示「输入重同步」时，可继续按住跟随键，主机收帧恢复稳定后会以当前手柄和实测末端重新接手。如果显示「等待追踪」或「等待松键」，查看头显是否仍在追踪页，将手柄放回视野，松开跟随键，等状态恢复再按下。`--keep-quest-boundary` 可沿用当前头显的边界设置。若头显边界窗口暂停 WebXR，本条录像会继续并保留输入缺口，机械臂等待有效追踪。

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

`stop` 或在当前会话使用 Ctrl+C 会让已使能手臂保持。结束机器人会话后，头显输入服务可以继续供下一次启动复用。长期不用时可以关闭输入服务，并用 `boundary status` 查看 Quest 开发者边界状态。若会话异常结束后仍需恢复，先结束当前会话，再运行 `boundary restore`。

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
| `WAIT_QUEST_TIMING` / 输入重同步 | 主机收帧短时中断后出现积压，运动暂停。若 Quest 时钟、参考系和同侧按键连续，待积压消退后从实测位置自动接手，继续按住原跟随键即可 |
| `WAIT_INPUT` / `Quest input READY` / 等待松键 | 看 `input-status` 是否同时收到两只手柄，浏览器是否仍在前台。实际丢踪或长时间断流后，将手柄放回视野，松开 X/A 再按下 |
| `TARGET_LIMIT / HOLD` | 目标接近模型、设备或验向边界。将手移回可达方向，或松键后从实测姿态重新接手 |
| `motion_inhibited` / `collision_status` / `driver_error_status` | 用 `drives` 确认哪一臂、哪个关节，再按下面的碰撞锁存流程恢复 |
| CAN `DOWN` / `BUS-OFF` | 结束会话，核对电源和物理 CAN，再运行 `sudo bash ./scripts/configure_can.sh --restart can0 can1`，随后用 `drives` 确认反馈 |
| 采集在继续，运动被相机锁定 | 从工作台和 episode 的 manifest 查出掉线相机，核对 USB、`/dev/v4l/by-id` 和实时画面，再重新开场 |

### 失能重新摆位后仍报 `0x30`

`0x30` 表示该关节的 `collision_status` 和 `driver_error_status` 仍置位，使能位已清零。`0x70` 表示同一组报警外加使能位。本次 2026 年 12 月 6 日的 [运动锁定记录](../data/quest_20261206_225109_j8k6lw7j/motion_inhibited.json) 指向左臂 `can1 J1`。当天较早的 [左臂日志](../data/quest_20261206_113343_c6hd1snu/can1/manifest.json) 已记录 `J1 0x70`。失能、重新摆位和重启 Quest 都不会清除 NERO 驱动的碰撞锁存。新会话仍读到驱动报警时，双臂采集会锁定实机输出并保留观测录像。

1. 若终端仍在录制，先运行 `./scripts/quest_session.sh stop`，等启动终端退出。双手保持松开 X/A 和扳机。
2. 从活动范围外确认故障臂稳固承托，腕部和夹爪无接触，线缆无顶压或拉紧，人员退出。运行 `drives`。如果对应臂的关节或夹爪仍使能，先按上面的失能步骤处理并回读。只有检测到孤立的单关节 `0x30` 且本臂和夹爪都已失能时，预检才会提示具体清错命令。
3. 按终端提示清一次指定关节，再运行 `drives`。下例仅对应左臂 `can1 J1`。清错使用 [AgileX SDK 的单关节错误清除接口](../pyAgxArm/docs/nero/nero_api.md#关节错误清除--clear_joint_error)，完成后回读七个关节和夹爪的失能状态。

   ```bash
   ./scripts/quest_session.sh clear-collision --arm can1 --joint 1 --supported
   ./scripts/quest_session.sh drives
   ```

4. 两侧均显示「驱动预检正常」后，确认新的运动路径净空。若 Quest 刚重启，参考[开机与连接](#开机与连接)，看 `input-status` 是否持续显示 `left,right` 或 `right,left` 和更新的帧号。无线 ADB 核验成功表示工作站已连到头显，双手 WebXR 回传由 `input-status` 单独确认。然后重新发起双臂采集，松开 X/A，等控制端就绪后重新按下。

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

以下试验命令对应顺滑度研究工作区。其中采样和节拍选项及研究脚本需要该版本的控制代码。

顺滑度测试使用 [Quest × NERO 时间轴和实验说明](TELEOP_SMOOTHNESS.md)。`teleop --preview --rotation --capture-baseline` 可以在零运动条件下保存双手轨迹、控制器候选目标和 CAN 反馈。原始帧与各臂事件日志按主机单调时钟对齐。

现有八条长程录制的空间与速度筛选、对照图和复现命令见 [原始动作的速度下界与离线逆解](TELEOP_SMOOTHNESS.md#原始动作的速度下界与离线逆解)。该筛选直接使用录制时的位姿和采样时间，保留 1:1 映射。

整段关节拟合可以用 `quest_joint_retime.py --preview-variant matched-jerk` 生成只读计划，随后用 `quest_research_batch.py simulate` 和 `run` 查看 50 Hz 候选时序、实机起始编码器和往返几何检查。标记为只读的计划不能用 `--execute` 执行。 [整段回放参数与命令](TELEOP_SMOOTHNESS.md#长程关节路径和回放时钟)

对已经完成整臂与对臂净空核验的完整路径，可用 `quest_research_batch.py prepare-qualified` 生成独立批次。批次绑定静止臂的编码器参考姿态，以及相对起始 HOLD 的整臂扫掠停止阈值。每轮检查下发候选和新鲜编码器的网格位置，触发阈值后停止该批次并按故障保持。旧批次可用于读日志或离线复现。先对新版批次运行零运动预演，随后按确认的现场范围执行并逐轮验证回位。 [全程批次实测与新版复现命令](TELEOP_SMOOTHNESS.md#l3l4-首次全程真机往返)

普通 device 遥操可用 `--right-submit-phase` 显式开启右臂 10 ms 提交相位。先用下面的命令核对追踪和松键保持，再在核对实际往返净空、空夹爪及急停可达后，以 `--site-clear` 取代 `--preview` 进入现场遥操。默认节拍为 0 ms，左臂沿用现有节拍。右 A、左 X 和 1:1 映射继续适用。现场实机遥操使用新节拍的响应仍待复测。 [相位数据与复现命令](TELEOP_SMOOTHNESS.md#原速混合动作验证)

```bash
./scripts/quest_session.sh teleop --arms can0 --preview --rotation --right-submit-phase
```

零运动参数扫查还可用 `--right-preview-submit-ms` 调整相位，或用 `--right-preview-min-submit-ms` 比较同次接手内的最小候选间隔。 [预演和源帧回放](TELEOP_SMOOTHNESS.md#实时输入提交相位预演)

### 常规记录与回看

终端会打印会话 `SESSION` 和本条 `EPISODE`。每条保存在 `data/quest_*/episode_*` 下。已有播放器可直接打开。要验证一个新条目是否包含有效示教，查看 `manifest.json` 的 `streams_overlap`、`common_s`、`reachable_commands_in_overlap` 和 `motion_inhibited`，再检查回看里的三路画面、指令与实测反馈。

```bash
# 将下面的历史样本路径换成自己的 EPISODE 路径
./scripts/quest_session.sh replay data/quest_20261202_094815_9ieh9bek/episode_0001
```

历史样本可直接打开[回看页面](../data/quest_20261202_094815_9ieh9bek/episode_0001/replay.html)或查看[覆盖清单](../data/quest_20261202_094815_9ieh9bek/episode_0001/manifest.json)。`replay` 默认在 episode 目录生成或更新回看文件。若要保留既有产物，可加 `--output /tmp/nero-replay.html`。
