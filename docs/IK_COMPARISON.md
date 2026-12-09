# NERO 逆运动学实现详解

对应本机 [`main@f70f331`](https://github.com/Lilgeneric/Teleoperation/tree/f70f3313e6a364b5597629baa13c743a6d216a1f) 和 AgileX `QuestArmTeleop@145b803`。本文按源码解释运算顺序和行为，代码行号以这两个固定提交为准。更完整的项目差异见[逐功能对照](UPSTREAM_COMPARISON.md)。

## 1. 先区分四条执行路径

| 运行入口 | 使用的 IK | 用途 |
| --- | --- | --- |
| 官方 NERO 单臂／双臂 launch | `ArmIK.solve()`，Pinocchio + CasADi/IPOPT | 每个收到的目标位姿求一组关节角，经 ROS 话题交给驱动。 |
| 本机保留的 ROS 2 路线及 ROS 预演 | 同一个 `ArmIK.solve()`，有本机模型初始化补丁 | 保留原版求解，支持从实测关节出发的 ROS 零运动预演。 |
| 本机 `quest_session.sh teleop`、`record` 默认 `device` | `DeviceEnvelope.plan()`，Pinocchio 局部 Jacobian + NumPy 最小二乘，越界时用 SciPy BVLS | 每个控制周期在设备和反馈边界内求下一小步，复核后送普通 MOVE_J。 |
| 本机显式 `--profile baseline` | `Model.solve()` 的简化差分 IK，再由 `Envelope.step()` 整形 | 留作旧小范围包络对照。最多 8 次更新，单次内部关节增量峰值限制为 0.02 rad，带固定工作范围和应用层速度限制。 |

TCP 是夹爪工具中心点，FK 用关节角算 TCP 位姿，IK 用目标 TCP 位姿反求关节角。同一个六维 TCP 目标可能对应不同的七轴臂姿。两种实现都利用历史信息处理连续性，具体采用的参考量、求解约束和发送时机不同。 [官方 IK](https://github.com/agilexrobotics/QuestArmTeleop/blob/145b80360cf2c5f2e63179086d0aab2cb563826c/src/oculus_reader/scripts/arm_ik_pose_node.py) · [本机固定提交控制器](https://github.com/Lilgeneric/Teleoperation/blob/f70f3313e6a364b5597629baa13c743a6d216a1f/scripts/nero_safe_teleop.py)

```mermaid
flowchart TB
    subgraph O["官方：收到一个目标，求一组关节角"]
        direction LR
        O1["当前 TCP 目标"] --> O2["选反馈或历史解为初值"]
        O2 --> O3["IPOPT 优化整组关节"]
        O3 --> O4["ROS JointState"]
    end
    subgraph N["本机 device：每个 tick 只决定下一小步"]
        direction LR
        N1["当前 TCP 请求"] --> N2["上次指令 + 实测 + 设备限值"]
        N2 --> N3["有界差分 IK"]
        N3 --> N4["限速和路径检查"]
        N4 --> N5["复核新鲜反馈后 MOVE_J"]
        N5 --> N6["更新实测，下周期重算"]
    end
```

## 2. 官方 IPOPT 如何求解

### 建模与目标函数

1. 加载 NERO 带夹爪 URDF，用配置的锁定关节列表构造降维模型。将工具 frame `ee` 挂在 `joint7`。NERO YAML 的工具预旋为零，平移偏置为 `[0.1755, 0, -0.0235] m`。
2. 用 Pinocchio 的 CasADi 接口编出符号 FK，并令 `e(q) = log6(inverse(T(q)) · T_goal)`。前 3 个分量是 SE(3) 对数中的位置部分，后 3 个是旋转部分。有旋转误差时，位置部分一般与直接相减的位置向量不同。
3. 在关节模型上下限内，用 IPOPT 求整组关节变量 `q`。目标位姿通过代价逼近，可以留下残差。求解变量覆盖整组关节，在优化问题中没有本机那种每周期关节步幅或相对编码器领先量的硬约束。

生效值来自**官方 NERO YAML**。位置和姿态的权重乘在误差向量上再平方，另外两个权重直接乘各自的平方范数。

```text
minimize  ||2.0 · e_position||² + ||2.0 · e_orientation||²
          + 0.01 · ||q||² + 0.1 · ||q - q_history||²
subject to  q_min_URDF ≤ q ≤ q_max_URDF
IPOPT  max_iter = 50, tol = 1e-4
```

`q_history` 有两种更新来源。ROS 关节反馈回调收到足够的位置元素时，把前 `nq` 个实测关节同时写入初值和历史参考。一次求解返回后，求得的关节也同时写回这两处。下一次目标回调使用当时最新的值。因此平滑项抑制距这份参考的偏差，单独的正则项将解向零姿态偏置。 [NERO 参数](https://github.com/agilexrobotics/QuestArmTeleop/blob/145b80360cf2c5f2e63179086d0aab2cb563826c/src/oculus_reader/config/arm_ik_pose_node.nero.yaml) · [符号误差与求解器](https://github.com/agilexrobotics/QuestArmTeleop/blob/145b80360cf2c5f2e63179086d0aab2cb563826c/src/oculus_reader/scripts/arm_ik_pose_node.py#L88) · [反馈与发布回调](https://github.com/agilexrobotics/QuestArmTeleop/blob/145b80360cf2c5f2e63179086d0aab2cb563826c/src/oculus_reader/scripts/arm_ik_pose_node.py#L341)

### 求解成功、失败与碰撞话题

官方双臂 launch 为每侧接一条 TCP 目标、关节反馈和控制关节话题。求解返回后直接发布 `JointState`。如果求解抛异常，该回调记 warning。该回调没有再比较 FK 残差与独立接受阈值。官方 NERO YAML 默认 `enable_collision_check: false`；开启时节点在发布关节目标之后计算并另发碰撞布尔值。这里描述的是官方 **IK 节点** 的发布顺序，底层 ROS 驱动仍有自己的设备逻辑。 [官方双臂 launch](https://github.com/agilexrobotics/QuestArmTeleop/blob/145b80360cf2c5f2e63179086d0aab2cb563826c/src/oculus_reader/launch/teleop_double_nero.launch.py)

```mermaid
flowchart TB
    F["ROS 关节反馈"] --> H["初始化值与历史参考"]
    T["收到目标 PoseStamped"] --> E["符号 FK 与 SE3 对数残差"]
    H --> S["IPOPT：位姿误差、零姿态正则、历史平滑"]
    E --> S
    B["URDF 关节上下限"] --> S
    S -->|抛出异常| W["日志 warning"]
    S -->|返回 q| P["发布目标 JointState"]
    P --> D["控制话题 → agx_arm_ctrl"]
    P -->|若配置启用| C["另发自碰撞检测结果"]
    S -->|返回 q 后更新| H
```

## 3. 本机 device 每个周期如何求解

### 3.1 建模、状态和目标

- **运动模型。** 同一类型的 NERO 带夹爪 URDF，锁定模型存在的指爪关节，校验自由度和 `joint1` 到 `joint7` 的准确顺序。在 `joint7` 下挂 `safe_tcp`，工具平移偏置和工具旋转与官方 NERO 配置一致。挂好 frame 后重建 Pinocchio Data。几何层沿用官方列出的五组单臂自碰撞对，并用于候选检查。
- **三个关节状态。** `q_prev` 是上一条接受的关节指令，作为本周期迭代初值。 `q_obs` 是当前实测关节，决定领先限额和实测起点到候选的路径。 `q_origin` 是当前会话实测起始关节，提供冗余姿态偏好。按键重新接手时以实测 TCP 设手柄锚点，单独保留这份关节姿态偏好。
- **两种请求 TCP。** 日志中的 `ideal_tcp` 来自同帧头显相对的原始手柄位姿和按键锚点，理想平移增益 1:1。规划用 `requested_tcp`，经过手柄时间戳驱动的位姿低通以及受限时的局部锚点处理。默认目标姿态固定在接手时的 TCP 姿态，`--rotation` 才允许手柄更新它。两种模式的 IK 都含旋转残差，所以只跟随平移时也会尽量保持工具朝向。 [模型](https://github.com/Lilgeneric/Teleoperation/blob/f70f3313e6a364b5597629baa13c743a6d216a1f/scripts/nero_safe_teleop.py#L467) · [位姿映射](../scripts/quest_stance.py)

### 3.2 先建立关节箱和 TCP 步长

名义周期为 20 ms，实际用于规划的步长时间 `h` 是本周期时间差截到 `[0, 0.020 s]`。先将 URDF 与设备读回关节范围求交，得 `q_min` / `q_max`。每个关节分别建立三个区间，然后取交集。下面的乘法、最小和最大均按关节计算。

| 区间 | 下界 | 上界 | 作用 |
| --- | --- | --- | --- |
| 物理范围加命令保留量 | `q_min + 0.003 rad` | `q_max − 0.003 rad` | 向内给目标留余量，实测硬界仍按原范围判断。 |
| 单周期速度 | `q_prev − v_joint × h` | `q_prev + v_joint × h` | 一次发送最多移动本周期允许的量。 |
| 相对编码器的领先量 | `q_obs − v_joint × 0.040 s` | `q_obs + v_joint × 0.040 s` | 编码器没跟上时收紧后续指令，避免累积很远的目标。 |

可选姿态窗口进一步约束本场起点附近可下发的角度。当前保持若已在窗口外，只允许留在当前边界内侧或往里收。三个区间没有交集时，退出本次跟随并从实测状态重新接手。TCP 平移目标先从 `FK(q_prev)` 沿请求方向裁剪，单步长度至多为 `设备法兰线速度 × h`。常规 `device` 没有固定的 300 mm 球。 [设备读回](../scripts/nero_limits.py) · [关节箱](https://github.com/Lilgeneric/Teleoperation/blob/f70f3313e6a364b5597629baa13c743a6d216a1f/scripts/nero_safe_teleop.py#L793)

### 3.3 用 Jacobian 求有限增量

每个周期从 `q_prev` 起步，最多做三次局部更新。每次重新计算当前 `p(q), R(q)` 和工具坐标系的 `J_LOCAL(q)`。

```text
e_p = R(q)ᵀ · (p_waypoint − p(q))
e_R = log3(R(q)ᵀ · R_waypoint)
ℓ   = ||TCP 工具偏置|| ≈ 0.177 m
e   = [ e_p ; ℓ · e_R ]
J_s = [ J_LINEAR ; ℓ · J_ANGULAR ]

求 Δq，使 ||J_s · Δq − e||² + ||D · (Δq − Δq_prefer)||² 最小
约束 low − q ≤ Δq ≤ high − q
```

与官方 SE(3) 整体对数残差相比，这里将局部位置差和旋转对数分别计算，再用工具长度将旋转换算到与平移相近的量纲。

1. **第一轮算冗余偏好。** 对加权 Jacobian 做 SVD，取最后一个右奇异向量作为一个冗余方向。把 `q_origin − q_prev` 按权重投影到该方向。关节离本场起点越远，权重 `1 + (偏离 / 1.05 rad)²` 越大。按 `1 − exp(−0.75 × h)` 做小幅修正，修正幅度还受当前任务误差大小限制。得到 `q_prefer`，首轮的 `Δq_prefer = q_prefer − q`。误差已经小到提前结束时，不为姿态偏好单独移动。
2. **近奇异点时提高阻尼。** 取首轮加权 Jacobian 的最小奇异值 `s_min`，令 `ρ = max(0, 1 − s_min/0.060)`。阻尼幅度为 `0.010 + 0.060 × ρ²`，再乘各关节权重的平方根，构成 `D`。作用是降低接近奇异方向时为追小段 TCP 位移而发出大关节改动的倾向。
3. **先用普通最小二乘。** 将关节箱中几乎固定的轴单独处理，对剩余自由变量用 `numpy.linalg.lstsq`。只有得到的增量越过箱边界时才切到 `scipy.optimize.lsq_linear(method='bvls')`，在各自上下限内重新分配增量。某个关节不能继续向外时，其他关节仍可贡献可达部分。
4. **后续轮只收敛剩余 TCP 误差。** 仍使用当前局部 Jacobian，正则目标设为零增量，阻尼系数取首轮的 0.4 倍，避免反复施加姿态偏好。位置误差低于 `1e−5 m` 且旋转误差低于 `1e−4 rad` 时提前结束，关节增量峰值低于 `1e−6 rad` 也结束。本循环始终遵守最多三轮。 [差分求解源码](https://github.com/Lilgeneric/Teleoperation/blob/f70f3313e6a364b5597629baa13c743a6d216a1f/scripts/nero_safe_teleop.py#L811)

```mermaid
flowchart TB
    A["上一条接受指令 q_prev"] --> C["本周期关节箱 low/high"]
    B["当前位置反馈与设备限值"] --> C
    D["过滤及映射后的 TCP 请求"] --> E["裁剪平移步长"]
    C --> F["q 从 q_prev 开始"]
    E --> F
    F --> G["局部 FK、位置差、旋转对数及 Jacobian"]
    G --> K{"误差已达到提前停止阈值？"}
    K -->|是| N["进入候选点与路径检查"]
    K -->|否| H["首轮：SVD 阻尼和冗余姿态偏好"]
    H --> I["普通最小二乘"]
    I --> J{"自由关节增量是否越箱？"}
    J -->|是| L["BVLS 有界最小二乘"]
    J -->|否| M["箱内更新 q"]
    L --> M
    M -->|需要再迭代且未到三轮| G
    M -->|迭代结束| N
```

图中的 SVD 与姿态偏好只在首轮计算。回到后续轮时沿用该阻尼参考，使用较轻的零增量正则。

### 3.4 IK 数值解变成实际指令前的两次检查

1. **规划内。** 用 FK 检查候选的实际 TCP 位移。关节线性插值产生的 TCP 位移可能超过按 Jacobian 估计的步长，此时沿 `q_prev → q` 二分缩短。然后用设备关节加速度读回值调节计划速度，并把步长夹在零与本次目标之间。依次试 100%、50%、25% 的关节步长，检查关节箱、TCP 位移、配置的单臂碰撞对，以及从上一条指令和实测关节到候选的两条关节插值路径。插值采样粒度按最大单关节变化 0.02 rad 划分。三种候选都不通过时，只有上一条目标仍在领先范围且实测到它的路径通过检查，才选原目标保持。
2. **发前复核。** 重新看按键、输入连续性、反馈和驱动状态。若计算期间编码器更新，把同一关节线段缩短后重新检查，或放弃候选。短周期因超过约 40 ms 期限或领先箱失效而作废时，回到当前实测保持并重设手柄局部锚点。持续中断按追踪恢复流程处理。通过复核的目标才由 `CommandGuard` 和 `pyAgxArm` 发普通 MOVE_J。预演保留候选记录而无运动指令。 [候选最终检查](https://github.com/Lilgeneric/Teleoperation/blob/f70f3313e6a364b5597629baa13c743a6d216a1f/scripts/nero_safe_teleop.py#L867) · [提交复核](https://github.com/Lilgeneric/Teleoperation/blob/f70f3313e6a364b5597629baa13c743a6d216a1f/scripts/nero_safe_teleop.py#L1984)

设备读回的关节速度和加速度用于步进。加速度整形与停手时的位移夹紧共同决定关节目标，不能据此推断机器人实测加速度。法兰角速度和线加速度等参数有读回记录，常规 `device` 的这段规划没有直接把它们全部变成同名硬约束。几何核验使用离散采样和已配置的单臂碰撞对，桌面、线缆和另一臂都不在这个检查模型里。

```mermaid
flowchart TB
    A["差分 IK 的候选关节角"] --> B["FK 限位移，再按设备关节加速度整形"]
    B --> C["按 100% / 50% / 25% 试候选与两条路径"]
    C -->|候选可接受| D["重新读取按键、编码器与驱动"]
    C -->|候选均失败| E["检查最后目标能否保持，否则脱离跟随"]
    D -->|编码器刚更新且领先量超出| F["尝试缩短同一线段并复核"]
    D -->|本周期约束仍满足| G["实机发送 MOVE_J 或记录预演目标"]
    F -->|满足约束且未超期| G
    D -->|丢踪、松键、故障或超期| H["放弃候选，按原因保持或锁定"]
    F -->|仍不通过| H
    G --> J["记录 FK、输入序号与规划／提交时间"]
```

## 4. 打到限位时的具体区别

以 J6 已到上限、手还想向外推为例。官方优化把 J6 限在模型上界内，其他关节可以参与整姿态拟合，TCP 也可能留下残差。下一个姿态回调仍然以原按键参考生成整姿态目标。 `device` 先把 J6 可用的向外增量压到零，再找其他关节这一小步能完成的分量。代码用 `Jᵀ · residual` 判断关节在上下界时，剩余任务是否仍在向界外推动，记录具体的 `J6 max` 等状态。普通关节速度和领先量限制也可能使本周期 TCP 请求被裁掉。

如果本周期确实发生投影，`ClutchReference` 将下一帧的局部手柄/TCP 基准推进至**此次接受的关节目标对应的 FK**。原始按键基准仍用于生成日志里的理想 TCP。手返回可达方向时，可以向原映射有限补偿，按代码上限，每个运动分量的补偿最多约为本次向内输入的 40%。因此停手不会靠积累的投影残量继续追赶。普通加速斜坡以斜坡前的几何结果判断位姿误差，避免仅因加速尚未完成就重写局部映射。 [局部锚点源码](https://github.com/Lilgeneric/Teleoperation/blob/f70f3313e6a364b5597629baa13c743a6d216a1f/scripts/nero_safe_teleop.py#L246) · [限位分量判断](https://github.com/Lilgeneric/Teleoperation/blob/f70f3313e6a364b5597629baa13c743a6d216a1f/scripts/nero_safe_teleop.py#L897)

```mermaid
flowchart TB
    O1["官方目标仍来自按键基准"] --> O2["整体关节角优化"]
    O2 --> O3["关节留在 URDF 边界内，TCP 可有残差"]
    O3 --> O2
    N1["本机候选碰到软件上限"] --> N2["限制越界关节，求其他可达分量"]
    N2 --> N3["接受候选，更新局部手柄与 TCP 基准"]
    N3 -->|手持续向外| N2
    N3 -->|手回到可达方向| N4["关节可向内，分步收回部分偏差"]
    N3 -->|手停住| N5["保留可达位置"]
    N2 -->|实测硬越界或驱动报警| N6["保持或锁定本场运动，继续观测"]
```

## 5. 操作时能观察到的差别

| 关注点 | 官方 IPOPT | 本机 `device` |
| --- | --- | --- |
| 同一个 TCP 位姿可能对应多个肘部姿势 | 用零姿态正则、历史平滑项和反馈热启动选择较合适的一组。 | 单周期只走局部小步，第一轮在冗余方向轻推向会话起始姿态。可以降低位姿分支变化的倾向，仍会随长距离运动和奇异位形改变构型。 |
| 手快或要求不可达 | 求整姿态代价允许留下误差。该 IK 回调由目标消息触发。 | 一步被速度、关节范围和反馈领先量裁剪，须继续多个周期才可能到位。手往回时可在当前接手状态反向，必要时进入保持。 |
| 实测与指令分离 | 反馈用于更新初值与平滑参考。 | 反馈参与每周期的可行区间、路径检查和最终提交；指令超期、超出领先量或反馈过期都会阻止提交。 |
| 看起来延迟或偏离时怎么读日志 | 可沿 ROS 话题检查 TCP 目标、求解日志、关节目标和驱动反馈。 | 对齐 `ideal_tcp`、`requested_tcp`、候选／已发 `tcp` 与反馈 `tcp`。输入滤波、IK 投影、控制循环超期和伺服跟随分别落在不同两条轨迹之间，并有规划时间、提交时间、软件限位和保持事件辅助定位。 |

代码中可以确认这两种实现的约束和计算顺序。吞吐、端到端延迟和最终末端误差需要在同一目标、同一模型及同一设备条件下做 A/B 实测，不能用各自的最大迭代次数直接推导。

### 保留的 ROS 兼容 IK 改在哪里

本机的 [ROS IK 文件](../QuestArmTeleop/src/oculus_reader/scripts/arm_ik_pose_node.py) 沿用官方 `ArmIK.solve()` 的代价、权重、求解器和反馈初始化规则。变更有四点，分别是添加 TCP frame 后重建数值 Pinocchio Data，检查输出关节名数量等于模型自由度，处理 ROS 启停和 SIGINT，以及在 [NERO YAML](../QuestArmTeleop/src/oculus_reader/config/arm_ik_pose_node.nero.yaml) 加锁定关节 `gripper` 以兼容厂家新版 URDF。真正用于日常 WebXR 的差分算法写在 [`DeviceEnvelope.plan()`](https://github.com/Lilgeneric/Teleoperation/blob/f70f3313e6a364b5597629baa13c743a6d216a1f/scripts/nero_safe_teleop.py#L793)。
