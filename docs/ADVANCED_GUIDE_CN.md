# 进阶参考：控制、调参与可视化

首次使用请先阅读 [README 启动指南](../README.md)。本文保留原 README 的详细实现说明，并补充录包步骤；所有控制和模型均面向普通 **Revo2**。本文件中的命令默认在工作空间根目录执行。

## 录包用于调参分析

以下示例适用于已经运行的**右手速度遥操**，输入命名空间为 `/glove`。录包只订阅数据，不启动驱动、不使能机械手。先在新终端加载 README 中的环境，并保持同一个 `ROS_DOMAIN_ID`。

### 1. 保存录制前参数并开始录制

```bash
cd ~/wuji-revo2-demo
mkdir -p bags
BAG="$PWD/bags/revo2_tune_$(date +%Y%m%d_%H%M%S)"
printf '本次包路径：%s\n' "$BAG"

ros2 param dump /revo2_demo/live/right/bridge > "${BAG}_bridge_params_before.yaml" && \
ros2 param dump /revo2_demo/live/right/retarget > "${BAG}_retarget_params_before.yaml" && \
ros2 bag record -o "$BAG" \
  /glove/hand_skeleton \
  /glove/joint_angles \
  /glove/wrist_transform \
  /revo2_demo/live/right/target_joint_states \
  /revo2_demo/live/right/preview_position \
  /revo2_demo/live/right/bridge/feedback_position \
  /revo2_demo/live/right/bridge/sent_speed \
  /revo2_demo/live/right/bridge/pd_error \
  /revo2_demo/live/right/bridge/telemetry \
  /parameter_events
```

`BAG` 在本终端中保留，供结束后使用。这里用 `&&` 串联：参数导出失败时不继续录制。若导出的 YAML 为空，先检查节点名称、环境和终端的 ROS domain，不能把空文件当作有效参数快照。参数文件放在 bag 目录旁边，交付时一并提供。

录制时按顺序做慢速、快速、单指以及拇指根部/屈曲动作，并记录每段动作相对录制起点的大致秒数。每段稳定保持几秒，说明是否为空载、是否接触物体，以及哪些动作跟随较差。分析前后对照时尽量使用相同动作和条件。

如果已经运行 Revo2 查看器，也可在录制列表末尾追加 `/revo2_demo/actual/right/revo2/tracking_error`；它是显示模型误差，不能替代桥接器内部的 `pd_error`。位置模式需将 `sent_speed` 换为 `sent_position`，去掉仅速度模式发布的 `pd_error`。左手将上述 `right` 换为 `left`；自定义输入命名空间也要一起替换。

### 2. 结束录制并保存录制后参数

在**录包终端**按 `Ctrl+C`，不要误停遥操终端。随后在同一个终端执行：

```bash
ros2 param dump /revo2_demo/live/right/bridge > "${BAG}_bridge_params_after.yaml" && \
ros2 param dump /revo2_demo/live/right/retarget > "${BAG}_retarget_params_after.yaml" && \
ros2 bag info "$BAG"
```

提供整个 bag 目录、四份参数 YAML，以及动作顺序/时间段和问题描述。若中途在线调参，说明改了什么、什么时候改；包内 `/parameter_events` 可辅助核对。

**不要在真机遥操运行时向 `live` 控制话题回放目标数据。** 录包分析应只读进行；录包本身不需要 `ros2 bag play`。

---

以下为原 README 的详细参考内容。首次启动的推荐顺序与完整命令以 [新 README](../README.md) 为准。

单手遥操作 demo。Wuji 驱动发布骨架和关节角，重定向节点生成 Revo2 六个主动关节的目标角，独立的桥接节点才有权限调用 `pyAgxArm` 的普通 **REVO2** 的位置或速度接口。默认是模拟输入与预览；不打开 SocketCAN，不使能或移动机械臂。不使用 MANUS、`ros2_control`、`libstark` 或 MuJoCo 运行时。一次启动控制一只手，不适用于 Revo2 Pro/Touch 的其他协议。

## 1. 构建和无硬件运行

本机已在本目录构建。**新 Bash 终端**只加载 Humble 和本工作空间，避免 Conda Python 或另一份同名 `wuji_msgs` 混入。复制的包都在 `src/`，不要求先构建或 source 原来的两个工作空间。

```bash
cd ~/wuji-revo2-demo
source /opt/ros/humble/setup.bash
# 新机器先安装 ROS 依赖；本机已经具备，无需重复运行：
# rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
./scripts/build.sh
source install/local_setup.bash
ros2 launch wuji_revo2_bringup teleop.launch.py
```

另一个终端：

```bash
source /opt/ros/humble/setup.bash
source ~/wuji-revo2-demo/install/local_setup.bash
ros2 topic echo --once /revo2_demo/preview/right/target_joint_states
ros2 topic echo --once /revo2_demo/preview/right/preview_position
```

第一条是带**手套源时间戳**的 `sensor_msgs/msg/JointState`（rad）；第二条是 `std_msgs/msg/Int32MultiArray`（映射后的六路目标档位，**不是**电机反馈，也还没有做输出限速）。默认模拟动作会让六路都变化，`Ctrl+C` 退出。`side:=left` 切换左手，对应话题中的 `right` 也换成 `left`。

### 在 RViz 中观察手套

**使用本工作空间新版驱动时，可以随时附加 RViz。** 在加载了本工作空间的桌面终端单独运行：

```bash
source /opt/ros/humble/setup.bash
source ~/wuji-revo2-demo/install/local_setup.bash
ros2 launch wuji_glove_rviz glove_view.launch.py glove_ns:=glove side:=right
```

查看器只订阅 `/glove/{joint_angles,hand_skeleton,wrist_transform}`。不会另开手套 SDK 会话，也不连接 Revo2。左手改为 `side:=left`；输入在 `/lab/glove` 时用 `glove_ns:=lab/glove`。如果**尚未启动 demo**，也可以一次启动数据源和 RViz（二选一，不要重复启动驱动）：

```bash
# 没有手套：演示动画
ros2 launch wuji_revo2_bringup teleop.launch.py source:=mock rviz:=true
# 真手套：只有一只可识别的右手套时，按手别选择；不开 CAN
ros2 launch wuji_revo2_bringup teleop.launch.py source:=glove rviz:=true side:=right
```

- **Wuji Glove (21 DoF)**：五指以不同颜色显示。Wuji 的左右手 URDF 和传感器网格由手套关节角驱动，**不是 Revo2 的六关节目标**。默认是标准手模；可给独立查看器传 `urdf_path:=/绝对路径/兼容的手套.urdf` 来查看个人手模，不会更改 SDK 标定。
- **SDK skeleton (cyan)**：青色点和线是 SDK 发布的 21 个骨架点，可在左侧 Displays 独立勾选，核对模型与实际输入。模型和骨架按各自的源频率更新，不强制两路同时到达。骨架断流约 0.35 s 后消失，**模型可能保留最后一帧，不代表仍有实时数据**。
- **翻腕观察**：默认 `pose_mode:=sdk`，RViz 的 Fixed Frame 是 `glove_world`，不是手腕。保持手指张开，把掌心从朝上翻到朝下，彩色模型和青色骨架应一起相对参考轴转动。旋转来自 SDK 融合的 `waist → r_wrist/l_wrist`，不使用原始 IMU 四元数；手腕放在显示原点，因为没有房间内的平移追踪。左键拖动只改变观察角度；关闭 RViz 只退出查看器，不停止手套驱动或重定向。
- **没有整手旋转或窗口空白**：先检查 `ros2 topic echo --once --qos-reliability best_effort /glove/wrist_transform`，右手的 `child_frame_id` 应为 `r_wrist`，翻腕时 `rotation` 应改变；再检查同一命名空间的 `joint_angles`。新版 `source:=glove` 即使未开 RViz 也启用腕部流。旧驱动只提供手指数据，需要先停止它，再启动本工作空间的 `source:=glove`；不要对同一手套启动第二个驱动。若只回放不含腕姿态的旧 bag，显式使用 `pose_mode:=fixed` 看手指。默认模式不会用单位旋转代替缺失的测量。回放有腕姿态的 bag 时，使用 `ros2 bag play … --clock` 并给独立查看器传 `use_sim_time:=true`。
- `gui:=false` 可单独运行显示数据管道；其 `joint_states`、`robot_description`、`skeleton_markers`、`tf`、`tf_static` 在 `/<glove_ns>/view_<side>/`，不会覆盖全局 TF。可用下列命令核对右手在 RViz 中使用的变换：

  ```bash
  ros2 run tf2_ros tf2_echo glove_world r_wrist --ros-args \
    -r /tf:=/glove/view_right/tf -r /tf_static:=/glove/view_right/tf_static
  ```

### 同一窗口：手套 + Revo2 实际位置 + 调参数据

已有手套和 Revo2 桥接器运行时，**不必再启动驱动或另开 CAN**，只在新桌面终端附加查看器（ROS domain 要与现有程序一致）：

```bash
source /opt/ros/humble/setup.bash
source ~/wuji-revo2-demo/install/local_setup.bash
ros2 launch revo2_feedback_rviz revo2_view.launch.py side:=right glove_ns:=glove
```

默认同一个 RViz 显示彩色 **Wuji Glove (21 DoF)**、白色 **Revo2 actual feedback**、青色手套骨架，以及 **Tracking error and tuning data** 文本面板。Revo2 来自驱动实测位置，不使用手套目标、预览档位或已发送指令驱动模型。默认把 Revo2 平移 0.24 m 与手套并排；这是显示排版，不是空间标定，可用 `"revo2_xyz:=0.30 0 0"` / `"revo2_rpy:=0 0 0"` 调整。关闭此 RViz 只结束显示节点，不停止原遥操程序。

离线模拟数据的渲染示例（不是实机采集）：

![手套、Revo2 模型和误差面板](revo2_combined_rviz_offline.png)

- 左手：`side:=left`；手套输入在 `/lab/glove`：`glove_ns:=lab/glove`。
- 自定义机器人命名空间：`feedback_topic:=/lab/revo2/bridge/feedback_position bridge_ns:=/lab/revo2/bridge target_topic:=/lab/revo2/target_joint_states`。三者分别是实测 SDK 位置、驱动遥测命名空间、重定向目标角。
- 只显示机械手：`with_glove:=false`。没有手套手腕旋转数据、只看关节角的旧录包：`pose_mode:=fixed`，以明确的固定显示姿态连接手套根坐标系。
- `gui:=false` 仅发布显示用 JointState / TF / MarkerArray，不打开窗口。
- 若尚未启动真机程序，在原来的 **hardware launch 命令末尾**加 `revo2_rviz:=true` 即可启动这个组合窗口。原来的 `rviz:=true` 仍只显示手套；两个参数都为 `true` 时也只开一个组合窗口。不要为了打开查看器重复启动真机驱动。

**面板字段：**

| 字段 | 含义 |
|---|---|
| Goal / Actual / Err | 重定向目标角 / 实测 SDK 位置换算的模型角 / `Goal - Actual`，面板单位为度 |
| PDerr | 桥接器当前速度 PD 内部的 `filtered_target - actual_angle`，面板换算为度；不是未经滤波的 Goal 差值 |
| VlastSDK | 最近一次成功发送的六路有符号速度命令，SDK 单位；**不是实测运动速度** |
| I-SDK / State | 同一次驱动反馈中的电流原始值 / 电机状态码；电流只观测，不启用软件电流幅值停机 |
| target / feedback / sent-speed Hz | 最近 2 秒的消息到达频率，不是软件 PD 计算频率，也不是精确的硬件时延 |
| 2s RMS / peak | 控制通道已知时统计启用通道的 2 秒模型误差 RMS / 最大绝对值，否则统计六路；不是 PDerr 统计 |
| Kp / Kd / Vmax / SDKcap | 桥接器实时接受的速度增益和限幅参数，可配合既有 `rqt_reconfigure` 调整 |
| active / 手指名后的 `*` | 当前允许跟随的通道，避免把未控制手指的误差当成跟踪失败 |
| LIVE / WAITING / STALE | 实测位置是否新鲜；陈旧时模型可能保持最后一帧，不代表仍有实时反馈 |

为了完整显示 **PDerr、电流、电机状态、使能/回零/故障及实时增益**，需要使用更新后的桥接器，它新增只读 `~/telemetry` 和 `~/pd_error`。旧桥接器运行时仍可显示实测位置、模型误差和已有的发送速度，缺少的数据显示 `--`，不伪造为零。若需要完整数据，请正常退出旧遥操 launch，加载本工作空间后按原命令重启，**不要同时运行两个桥接器**。

显示位置的标定在 `src/revo2_feedback_rviz/config/feedback.yaml`，与 `demo.yaml` 的**命令行程限制分开**：SDK 0..100 默认换算为参考模型的完整角度行程。例如命令最多到 30 档，实测 30 只显示 30% 行程，不会显示为完整握拳。可给查看器传 `config:=/绝对路径/自己的_feedback.yaml`，不会修改控制标定。角度是模型换算，未实机标定时不是独立测得的物理角度；远端关节沿用 URDF 的 `mimic` 联动（拇指 1.0，其余 1.155），不是各关节独立反馈。

新版遥测存在 SDK 位置时间戳时，查看器优先使用原始时间戳和实测位置，即使电机状态故障导致控制停发也继续显示新测量；重复缓存不刷新姿态。旧 `feedback_position` 是无 Header 的 `Int32MultiArray`，只能按接收时间显示。查看器不会在定时器中给旧关节位置重新打时间戳。两个模型的描述/关节话题隔离，共用的 TF 仅位于 `/revo2_demo/actual/right/{tf,tf_static}`，不会污染全局 TF。

**可用于记录或曲线观察的话题（右手，数组第 3 项为食指）：**

```bash
# 真正的速度 PD 内部误差，rad；仅在本次 PD 更新有效时发布。
ros2 topic echo /revo2_demo/live/right/bridge/pd_error
# 模型跟踪误差 Goal - Actual，rad；由查看器发布。
ros2 topic echo /revo2_demo/actual/right/revo2/tracking_error
# 完整只读 JSON 遥测；不执行控制或重新读取 CAN。
ros2 topic echo /revo2_demo/live/right/bridge/telemetry
# 模型和状态：
ros2 topic echo /revo2_demo/actual/right/revo2/joint_states
ros2 topic echo /revo2_demo/actual/right/revo2/status
```

如使用 `rqt_plot`，对应食指字段为 `/revo2_demo/live/right/bridge/pd_error/data[2]` 和 `/revo2_demo/actual/right/revo2/tracking_error/data[2]`。两类误差采用各自的角度标定；如果 display 反馈标定与 bridge 的行程映射不同，数值可能不同，不要混作同一个控制误差。

## 2. 真手套，只观察

停止模拟 launch。给手套供电，确认当前 SDK 用户/手模正确、手套可达且没有另一个驱动抢占会话。能按手别唯一选中时，预览可省略 SN；如果有多只同侧手套，使用手套标签或 SDK 发现日志里的实际序列号。

```bash
ros2 launch wuji_revo2_bringup teleop.launch.py source:=glove side:=right
```

这只启动**手套驱动 + 重定向**，没有 CAN 节点。先分别张手、握拳、单动每指、拇指屈伸和侧摆，观察上面的两个输出是否符合预期。若手套驱动已在运行，不要重复连接：

```bash
ros2 launch wuji_revo2_bringup teleop.launch.py source:=topics glove_ns:=glove side:=right
ros2 topic info -v /glove/hand_skeleton
ros2 topic echo --once --qos-reliability best_effort /glove/joint_angles
```

输入为 `/<glove_ns>/hand_skeleton`（`wuji_msgs/msg/TrackedPoseArray`）与 `/<glove_ns>/joint_angles`（`wuji_msgs/msg/HandJointAngles`），均以传感器 QoS 订阅。两个消息必须来自同一只手，**源时间戳完全相同**。输入模型名、手别坐标系、21 点几何、角度维数、置信度、时效校验不过时不发目标。没有目标时先检查这两条消息的 `header` 和驱动日志，不要通过重新打时间戳掩盖时钟或丢帧问题。

## 3. 真机：先只读，再单指使能

1. **先完成上面的手套预览。** 把 Revo2 固定、空载，清空手指行程，准备可独立操作的物理断电/急停。核对 Revo2 左右手、控制器型号和实际固件、CAN 接线/终端电阻及接口速率。停止旧 Revo2 驱动或其他 CAN 写入程序。demo 不配置网络或 CAN。若刚运行过真手套预览，先将它退出。
2. **配置实际使用的映射。** 当前 `config/demo.yaml` 的目标行程是 `0..100` 档；`15` 档/秒只用于位置模式和回零，不影响速度 PD。这不是已标定的开闭方向、行程或安全保证。可复制配置并用 `config:=/绝对路径/自己的.yaml` 指定。用手套预览实测 `open_rad/closed_rad`，用驱动已验证的物理位置确定 `open_cmd/closed_cmd`。每路独立，可反向；首次试机应先缩小行程。
3. **用真实参数启动。** 下例仅当控制器为 Nero、其 pyAgxArm 固件选项确实为 `default`、且接口为 `can0` 时才适用；否则替换。支持 `nero`、`piper`、`piper_h`、`piper_l`、`piper_x`，固件字符串以随包 SDK 的 `api/arm_options.py` 为准。

```bash
read -r -p '请输入右手手套标签或 SDK 发现日志里的实际 SN：' GLOVE_SN && \
ros2 launch wuji_revo2_bringup teleop.launch.py source:=glove side:=right \
  "serial_number:=${GLOVE_SN:?未输入手套 SN}" hardware:=true arm_model:=nero firmware:=default can_channel:=can0 \
  active_channel:=index_finger
```

上面的默认启动方式不发运动指令。若**本次启动要先回零**，在上述真机命令末尾加 `home_on_start:=true`。此选项本身即授权一次运动：确认无堵转或干涉、清空行程后再启动。`active_channel:=index_finger` 只回食指，其余五路保持起始实测位置；明确使用 `active_channel:=all` 才让六路都回零。这里的零是普通 REVO2 的 **SDK 位置 0**，不是重新设定编码器零点，也不是机械臂回零。

回零先等待新鲜、同侧的手部反馈（全部电机须空闲）和有效的手套数据，最多等 10 秒。选中通道的零位须在配置行程内。桥从实测位置开始，以不超过 `min(max_units_per_s, 15)` 档/秒向零位移动，不跟随手套姿势；实测持续到零才打印 `Startup homing complete`，随后保持禁用。`~/enable` 传 `false` 可取消回零（不是急停）。运动途中缺帧、堵转、明显跟随滞后或超时将中止，不自动重试，也不允许在该次启动中跳过失败的回零直接跟随。排查原因后再选择是否重启。没有 `home_on_start:=true` 时仍是原来的只读启动。

在另一个已加载工作空间的终端检查新鲜的 `live` 目标和实际位置；如请求回零，请先等到回零完成。确认当前手套目标接近实测位置、手部周围无人后，再显式使能：

```bash
ros2 topic echo --once /revo2_demo/live/right/target_joint_states
ros2 topic echo --once /revo2_demo/live/right/bridge/feedback_position
ros2 service call /revo2_demo/live/right/bridge/enable std_srvs/srv/SetBool '{data: true}'
ros2 topic echo --once /revo2_demo/live/right/bridge/sent_speed       # 随包配置：SDK 已发送速度，食指是第 3 项
# 随时解除使能（位置模式停发；速度模式如有非零输出，会尝试下发全零速度）：
ros2 service call /revo2_demo/live/right/bridge/enable std_srvs/srv/SetBool '{data: false}'
```

若右手使能命令一直显示 `waiting for service to become available...`，只在调用终端按 `Ctrl+C`（保留 launch），用 `ros2 node info /revo2_demo/live/right/bridge` 查看 **Service Servers** 并核对完整路径。旧示例中的 `$NS` 若未在当前终端设置，会把服务名展开成 `/bridge/enable`。

`active_channel:=index_finger` 只允许食指跟随；位置模式让其他通道保持使能时的实测位置，速度模式给其他通道发零速度。单指验证后，退出并以 `active_channel:=all` 重启，重新使能。桥接器要求新鲜且同侧的状态/位置/电流，只接受使能**以后**的新目标，常规硬件指令最多 20 Hz。输入/反馈超过 0.30 s、错侧、堵转或超行程会停机，需要重新使能；电流数值大小本身不触发停机。速度模式要求使能时六路电机均空闲；位置模式和回零另外检查实测位置与已给位置指令的偏差。

**停止发送或 `Ctrl+C` 并不等价于电机急停/卸力**：电机可能继续执行或保持上一个目标。软件不自动张手，也不在断连后自动恢复运动。请使用隔离的 ROS domain，不要把测试发布者 remap 到 `live` 输入/输出；命名空间和同用户的 CAN 文件锁不是鉴权机制。

**排查停机与跟随慢：** `Revo2 motor state fault` 来自 pyAgxArm 的 `get_hand_status()`，不是按电流数值判断的故障。日志会列出所有异常通道与状态码：`2 (stalled)` 为设备报告堵转，其余非 `0`（空闲）/`1`（运行）的值按未知故障处理。先保持禁用并排查干涉、负载和行程；即使状态恢复也不会自动续动，重启不清除机械故障。

运动过程中如因电机状态故障停发，`Trip snapshot` 会按异常通道记录 `target`（该时刻的映射目标，回零时为回零目标）、`last_sent`（本次使能或回零中最后成功下发的位置；速度遥操作记作 `last_sent_speed`，是停机前的速度命令；未发为 `n/a`）、`position`、`current_sdk` 和 `state`。后三项来自触发保护的同一次 SDK 缓存读取，不代表三条 CAN 帧时间戳完全相同。若空载也反复堵转，请保持禁用，保留日志交硬件方检查；不要通过继续提速、反复使能或自动回零来排故。

在**位置模式**的 `/revo2_demo/live/right` 命名空间比较 `preview_position`（手套映射目标）、`bridge/sent_position`（实际下发）及 `bridge/feedback_position`（实测），三者均按同一顺序，食指是第 3 项。停机时没有新的 `sent_position` 是正常现象。`max_units_per_s: 15.0` 限制位置指令每秒最多走约 15 档，持续从 0 追到 100 约需 6.7 秒或更久，并非手套采样周期。排除故障并验证安全行程后才考虑调整速度；重新使能前先让目标接近实测位置。

**只调位置参考的跟随速度，不改 YAML：** 安全停止旧 launch，下次在原真机命令末尾加 `max_units_per_s:=25.0`。这是位置指令的斜率；25 档/秒时，0→100 的理论指令时间约 4 秒，不代表电机一定能达到。省略此参数仍使用 `config` 中的值。运行后用 `ros2 param get /revo2_demo/live/right/bridge max_units_per_s` 核对。此参数也可通过下面的 rqt 面板在线修改；桥接器维持最高 20 Hz 的下发节奏，启动回零仍不超过 15 档/秒。如果 `sent_position` 已跟上但 `feedback_position` 明显落后，或又报堵转，不要继续提速或放宽保护。

### PD 速度遥操作（随包配置默认）

第 3 步的真机命令使用随包 `demo.yaml` 时就是速度遥操作；也可显式指定 `control_mode:=speed`（覆盖自定义配置）。要使用原位置模式，加 `control_mode:=position`。模式只在启动时读取，遥操作仍需手动使能。单独请求的 `home_on_start:=true` 仍使用位置指令回零，不经过 PD。

速度控制器按 `Revo-Retargeting` 的 **Python split controller**（`teleop_controller_node.py` + `teleop_controller.yaml`，不是另一个 C++ PID 插件）实现。输入是最新手套映射目标和实测位置对应的关节角，没有额外的位置斜坡；控制器内部使用 rad / rad/s：

```text
按目标角相对上次滤波值的变化选择快/慢滤波 → error = 滤波目标角 − 实测角
→ Kp × error + Kd × 低通滤波的误差变化率
→ 拇指/无名指增益和死区、四指伸张增益、角速度限幅
→ 可选拇指/无名指最低速度、拇指近目标制动
→ 零目标立即归零，反向时从零重新限步 → 角速度命令
```

参考控制器的回退值是 `velocity_kp: 2.4`、`velocity_kd: 0.0`（仅 P）、`velocity_max: 2.094395102` rad/s；启动时以你的 `demo.yaml` 为准。`velocity_slew_rate: 1.0` 和参考 Python 实现一样，是**每次软件更新**允许的速度变化量，不是每秒的变化量。完整参数在 `config/demo.yaml`。

**与参考项目的区别在输入保护和硬件接口：**

- 速度模式不发位置指令，所以不会因为目标与反馈相差 5 档而停机；`max_units_per_s` 也不参与速度计算。单指模式其他通道下发零速度；反向标定会翻转 SDK 速度符号，锁定行程的通道始终为零。
- 软件控制定时器为 **100 Hz**，读取 SDK 缓存，并在目标仍新鲜时按实测位置纠偏；常规 `speed_ctrl()` **不超过 20 Hz**，保护停机的零速不受此节流限制。
- `speed_ctrl()` 接收 `-100..100` 整数，SDK **没有定义到 rad/s 的换算**。`max_abs_speed_sdk: 100` 允许完整的 SDK 指令范围。例如 `velocity_max: 4.0`、`sdk_speed_per_rad_s: 20.0` 时，单路速度指令最多约为 `±80`，这不是实测转速。

只读观察：`ros2 topic echo /revo2_demo/live/right/bridge/sent_speed`（食指第 3 项），对照 `bridge/feedback_position`。速度不会发布到 `sent_position`。控制器使用正 SDK 速度追踪增大的 SDK 位置，软件和虚拟 CAN 对照**不能验证真机方向、速度比例、制动距离或夹持力**。

堵转、输入/反馈超时、手动禁用或正常退出时，如果可能还有非零速度命令，程序会尝试下发六路零速度。桥接器在故障后需要重新使能；参考 Python PD 本身在目标/反馈超时时输出零速，不负责硬件使能。若零速度发送报错，可在排障后用 `~/enable false` 重试。**断线、程序被强杀或 SDK 返回成功都不能证明电机已停止。**

### 用 rqt_reconfigure 在线调参、保存到 demo.yaml

更新代码后，需要**按原命令重启一次 demo**。之后改参数不用重启，也不用重新使能。另开一个桌面终端，使用与 launch 相同的 `ROS_DOMAIN_ID`：

```bash
cd ~/wuji-revo2-demo
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 run rqt_reconfigure rqt_reconfigure
```

在左侧选节点，在右侧输入数字后按 **Enter**；有滑块的参数也可拖动。左手把路径中的 `right` 换成 `left`。

| 选择节点 | 可以在线改什么 | 什么时候用新值 |
|---|---|---|
| `/revo2_demo/live/right/bridge`（`control_mode=speed`） | `velocity_kp`、`velocity_kd`、`derivative_alpha`、目标滤波、死区、`velocity_max`、`velocity_slew_rate`、各指倍率/制动、`sdk_speed_per_rad_s`、`max_abs_speed_sdk` | 下次 PD 计算使用新值，保留滤波和速度历史；下次正常 SDK 发送体现变化，不额外发指令。 |
| 同一个 `bridge`（位置模式或启动回零） | `max_units_per_s` | 下一次位置跟随；回零开始前可改，已开始的回零沿用原斜率。此项不影响速度 PD。 |
| `/revo2_demo/live/right/retarget`（纯预览选 `/revo2_demo/preview/right/retarget`） | `min_confidence`、`position_scale`、`position_offset_m`、`four_angle_signs`、`four_zero_rad`、`wrist_rotation`；以及 `thumb_mode`、拇指输入轴/符号/零位/权重/量程、输出 scale/offset | 输入校正不与旧半帧混用；拇指参数在下一对完整帧应用，保留四指和拇指目标滤波历史。 |

`control_mode`、共用标定端点 `open_rad/closed_rad/open_cmd/closed_cmd` 和手别、CAN、使能许可等启动设置仍只读；纯预览没有 `bridge`。调速不改变使能状态。权重范围为 `[0,1]`；沿用参考 PD 的规则，快速滤波实际取快、慢权重的较大值，死区和速度幅值等负数按零使用。若面板数值有疑问，可用 `ros2 param get /revo2_demo/live/right/bridge velocity_kp` 核对节点实际接受的值。

**看食指效果：** 比较 `/revo2_demo/live/right/preview_position`（手套目标）和 `/revo2_demo/live/right/bridge/feedback_position`（实测）的第 3 项，同时用 `ros2 topic echo /revo2_demo/live/right/bridge/sent_speed` 看实际发出的速度档位。

**要保留下次启动的值**：GUI 调的是运行中节点，不会自动写回文件。调好后保持节点在运行，在另一个加载了工作空间的终端执行，只保存你点名的参数，保留其余参数和中文注释：

```bash
cd ~/wuji-revo2-demo
./scripts/save_demo_params.py /revo2_demo/live/right/bridge velocity_kp velocity_kd
# 也可追加 velocity_max 等名字，或用 --file /绝对路径/自己的.yaml 选择已有的配置副本。
```

脚本只改文件中已有的键，默认写 `src/wuji_revo2_bringup/config/demo.yaml`。下次在原 launch 命令后加 `config:=/home/shvei/wuji-revo2-demo/src/wuji_revo2_bringup/config/demo.yaml` 可直接加载这份文件，无须重建；若使用安装目录的默认副本，需先重新构建 `wuji_revo2_bringup`。不要用 rqt 的 **Save** 或 `ros2 param dump` 直接覆盖 `demo.yaml`：那是单节点快照，不保留本项目共享配置和注释。

### Revo2 拇指新旧控制方式切换

统一使用 **`thumb_mode`** 一个开关，不另加与它冲突的布尔参数：

| 值 | 拇指重定向方式 |
|---|---|
| `revo2_legacy` | **之前的方式**：MCP–IP–tip 骨链估计屈曲，根部空间 IK；使用原来的固定0.75/1.2系数与6°偏移。 |
| `joint_thumb` | 新的 Wuji 关节重映射：CMC/MCP/IP 加权屈曲、CMC输入独立控制根部。 |

两种方式都控制 **Revo2**。旧名称 `revo3_thumb` 仅作为 `revo2_legacy` 的兼容别名保留；它来自参考算法名，不代表 Revo3 硬件或驱动。新名称需在更新后的节点中使用；已有进程需由你重启后加载更新。

**启动时选择**：在原 `ros2 launch wuji_revo2_bringup teleop.launch.py ...` 命令后加 `thumb_mode:=revo2_legacy` 切回旧方式，或 `thumb_mode:=joint_thumb` 选择新方式。不填就使用 `config:=...` 中的 `thumb_mode`（默认文件目前为新方式）。此启动参数只覆盖 retarget，不改桥接器参数，模拟、纯预览与真机管线均支持。

**程序已经运行时切换**（不用重启）：

```bash
# 切回之前的拇指方式
ros2 param set /revo2_demo/live/right/retarget thumb_mode revo2_legacy
# 切到新重映射
ros2 param set /revo2_demo/live/right/retarget thumb_mode joint_thumb
# 核对节点接受的开关值
ros2 param get /revo2_demo/live/right/retarget thumb_mode
```

rqt_reconfigure 选择 `/revo2_demo/live/right/retarget`，将字符串 `thumb_mode` 填为上面任一值并按Enter也可切换。纯预览把 `live` 换成 `preview`，左手把 `right` 换成 `left`。新值在下一对完整手套帧生效；节点启动和实际切换时打印 `Thumb control mode: ...`，没有新手套帧时不会额外发指令。

这只切换**拇指目标重定向算法**：四指算法/EMA历史、速度PD、使能状态、位置映射端点不改；`control_mode: speed` 仍为速度控制，不会因此变回位置控制。切换可能明显改变拇指目标，但继续沿用目标EMA。

**希望下次默认旧方式**：手动将 `src/wuji_revo2_bringup/config/demo.yaml` 改为 `thumb_mode: revo2_legacy`，或从运行节点显式保存：

```bash
./scripts/save_demo_params.py /revo2_demo/live/right/retarget thumb_mode
```

默认launch加载安装目录配置副本；改源码YAML后重建bringup，或在启动命令指定源码 `config:=/home/shvei/wuji-revo2-demo/src/wuji_revo2_bringup/config/demo.yaml`。在线切换不自动写回文件。本次只补启动选择和模式提示，不修改新旧映射算法或SDK测试脚本。

### 拇指 MCP 单独屈曲与捏合：joint_thumb（2026-12-04）

默认配置已改为 `thumb_mode: joint_thumb`，算法参考本机 `Revo-Retargeting/retargeters/joint_thumb_retargeter.py`。这是**目标重定向变化，不是提速**；你的 `Kp=10、Kd=0、velocity_max=4、thumb_velocity_brake_max=1.256637061` 保持不变。

Wuji 原始拇指五角是 `[CMC旋转, CMC屈曲, CMC外展, MCP屈曲, IP屈曲]`（rad），**不是 Manus 的 MCP/PIP/DIP**。适配明确使用：

- 根部：默认 CMC 旋转（`thumb_meta_axis=0`）；按方向、零位、量程归一化到 0..1，再映射机器人的根部角。
- 屈曲：CMC 屈曲、MCP 屈曲、IP 各自减零位、乘方向并取正值，然后按 **0.15/0.60/0.25** 加权（权重按总和归一化），用 **60°** 加权量程归一化。
- 输出顺序沿用参考：归一化 × 模型上限 × scale + 公共偏移 + 分关节偏移，最终裁到原模型范围，使用原自适应 EMA。没有新增速度、电流保护或接触约束。

参考 Manus 默认权重是 0.45/0.35/0.20、屈曲量程80°；上述 Wuji 权重/60°和屈曲 `thumb_mcp_scale=1.0` 是为 MCP 单独屈曲提供明确输出的**待标定起始值**，不是最优真机参数。默认根部 `thumb_cmp_scale=1.2` 与公共6°偏移沿用原 demo/参考配置。MCP-only=50°时屈曲目标约60 SDK，而不是旧路径只有IP轻弯时约10～14 SDK；屈曲可以达到原模型完整上限，不再人为停在85 SDK。

在 rqt 选 `/revo2_demo/live/right/retarget`（预览选 `preview`）：

| 现象 | 优先调整的映射参数（不是速度参数） |
|---|---|
| MCP 单独弯曲的输出仍不够 | 增加 `thumb_prox_mcp_weight` 的相对占比，或减小 `thumb_prox_range_deg`；也可小幅增大 `thumb_mcp_scale`，看目标是否已饱和。 |
| IP 弯曲贡献太少 | 增加 `thumb_prox_ip_weight` 的相对占比；注意会降低 MCP/CMC 的相对占比。 |
| 张手屈曲仍偏大 | 检查对应输入零位；或减小 `thumb_mcp_offset_deg`。共同偏移 `thumb_joint_offset_deg` 同时作用于根部。 |
| 对掌方向/零位/幅度不对 | 调 `thumb_meta_axis`、`thumb_meta_sign`（±1）、`thumb_meta_zero_deg/range_deg`、`thumb_cmp_scale/offset_deg`。输入轴方向不是硬件速度方向。 |
| 需要旧算法对照 | 将 `thumb_mode` 改为 `revo2_legacy`；下面的关节映射参数不参与旧模式。 |

只改拇指映射不会清空四指目标/滤波历史，也不会额外下发指令。有效改变在下一对完整手套帧应用；在线参数不会自动保存。显著调整映射会改变目标幅度，建议先在纯预览观察，确认后再由你操作真机。

```bash
# 保存点名的参数（保留原文件中文注释）
./scripts/save_demo_params.py /revo2_demo/live/right/retarget \
  thumb_mode thumb_prox_cmc_weight thumb_prox_mcp_weight thumb_prox_ip_weight \
  thumb_prox_range_deg thumb_mcp_scale thumb_mcp_offset_deg
# 曲线：第1项是屈曲，第2项是根部；SDK速度不是实测转速。
ros2 topic echo /revo2_demo/live/right/preview_position
ros2 topic echo /revo2_demo/live/right/bridge/feedback_position
ros2 topic echo /revo2_demo/live/right/bridge/sent_speed
```

**四姿态离线标定**：新增 `scripts/calibrate_thumb.py`。按 `open → rotate → pinch → flex` 顺序录制稳定保持段，手工确定区间（相对整个 bag 起点的秒数）。脚本仅只读 SQLite bag、读取角度并拟合；不 `ros2 bag play`、不建控制节点、不连接CAN、不改原 `demo.yaml`，也不改反馈端点。生成**完整配置副本**保留速度参数，另有同名JSON报告。

下面区间只是命令格式示例，**不能直接套用到你已有的拇指包**；须换成你确认的四姿态保持段：

```bash
./scripts/calibrate_thumb.py /绝对路径/四姿态包 \
  --open 2 4 --rotate 6 8 --pinch 10 12 --flex 14 16 \
  --reference-anchors --output /绝对路径/thumb_calibrated.yaml
```

`--reference-anchors` 是明确选用参考经验比例（屈曲/根部）：open `[.12,.25]`、rotate `[.18,.88]`、pinch `[.72,.72]`、flex `[.90,.35]`，**不代表你的手必然接触或最佳捏合**。可改用 `--anchors /路径/anchors.yaml`，文件是四姿态名到两项0..1比例的映射。拟合沿用参考 `clip(a*n+b)`，a=0.5..1.6、b=-0.35..0.35、正则0.1；Wuji使用每段归一化输入的中位数，不执行参考空间IK的尺度/噪声权重搜索。

先检查报告的样本和拟合误差，再用 `config:=/绝对路径/thumb_calibrated.yaml` 做预览；满意后由你在对应 `side` 的真机启动命令中选此配置。不要将脚本输出解释为真机响应验证。本包中根部目标100、实测59且发送+80的现象仍须独立检查，屈曲映射修正不能保证根部响应或物理捏合间隙。

### 电流反馈：仅观测，不按数值禁用遥操

与 `/home/shvei/Revo-Retargeting` 的遥操控制方式一致，demo 不再对电流反馈设置软件停机阈值。有效电流读数为 `-121`、`+115` 等时，不会仅因为数值大小拒绝使能、停止遥操或中止回零；单指模式的其余电机也没有额外的软件电流幅值检查。

桥接器仍读取普通 REVO2 的 `get_finger_current()`，保留六路有符号电流反馈及故障快照。SDK 文档范围为 `-100..100`，实际解析器按有符号 8 位数解码（`-128..127`）；这些是 SDK 原始单位，不能直接视为安培，也不是程序停机阈值。

`demo.yaml` 已移除 `max_abs_current_sdk`。旧配置中的 `max_abs_current_sdk` 和 `effective_max_abs_current_sdk` 仅作兼容接受，启动时提示已弃用并忽略；它们的值不代表任何实际停机阈值，也不能重新启用电流幅值检查。

本次只移除 demo 自己的电流幅值停机逻辑，**不调用 `current_ctrl()` 或修改设备端电流/保护参数**。电机状态故障（如 `state=2` 堵转）、输入/反馈超时、无效反馈和行程检查等原有处理仍保留；因此电机本身报告故障时，仍可能出现 `DISABLED`，需要排障后手动重新使能。这不代表设备端保护已关闭，也不保证设备在高电流下能够持续运动。

更新后须重启桥接器，运行中的旧进程不会自动加载 Python 源码。默认 launch 使用安装目录的配置副本，因此需要重新构建 `revo2_pyagx_bridge` 和 `wuji_revo2_bringup` 后按原命令启动。

### 不要把手动 SDK 脚本当离线测试

当前本地 `src/wuji_revo2_bringup/test/test_revo2_sdk.py` 在**导入时**就会连接 `can0` 并调用 `position_ctrl()`（六路目标位置 0）；不是预览，也不是速度控制测试。`test_sdk_sweep.py` 会间接导入它。离线测试脚本明确排除二者；不要在连接设备的机器上直接对该目录做无筛选的 pytest 收集。

## 4. 功能包与数据流

```text
wuji_glove_driver + wuji_msgs                  真手套（或 bringup 自带 mock）
    ├── hand_skeleton：21 个具名点，m
    └── joint_angles：五指角，rad
                 ↓ 按源时间戳配对
wuji_revo2_retarget ── target_joint_states ──> revo2_pyagx_bridge ──> pyAgxArm REVO2.position_ctrl / speed_ctrl
          └── preview_position（期望档位）           ↑ enable / 状态、位置、电流反馈
```

| 包 | 职责 |
|---|---|
| `revo2_command_model` | 两侧关节名称、指令顺序/限位、rad → 档位映射、ROS 参数与时效校验；不接设备。 |
| `wuji_revo2_retarget` | 校验和配对 Wuji 消息，默认适配参考 `joint_thumb`，保留 `revo2_legacy` 对照；输出目标和预览，无 CAN 代码。 |
| `revo2_pyagx_bridge` | 消费 `JointState`，管理使能、反馈、限速、故障锁止；复用原 `wuji_revo2_teleop` 的 `PyAgxArmBackend`，不实现另一套 CAN 编解码。 |
| `wuji_glove_rviz` | 用 `wuji-ros2` 的 21 自由度模型显示五指，在私有 TF 树中显示手腕实测方向；只读，不影响 Revo2 六路目标。 |
| `wuji_revo2_bringup` | 统一 launch、参数、模拟手套；`mock/topics` 不能启动真机桥。预览和真机目标分属 `/revo2_demo/preview/<side>` 和 `/revo2_demo/live/<side>`。 |
| `wuji_msgs`、`wuji_glove_driver`、`wuji_sdk_vendor` | 从 `~/wuji-ros2/src` 复制的消息、C++ 手套驱动、C SDK vendor。`glove.launch.py` 取自它的 `wuji_bringup`。 |
| `pyagxarm_vendor` | 将本机 pyAgxArm 指定提交的源码作为 Python 包安装进本 ROS 工作空间，无需全局 `pip install`。 |

**六路顺序固定**：`thumb_tip`（拇指屈曲）、`thumb_base`（拇指侧摆）、`index_finger`、`middle_finger`、`ring_finger`、`pinky_finger`。四指仍用 `0.50·MCP + 0.35·PIP + 0.15·DIP`（校正后的正屈曲角）。拇指默认 `joint_thumb`：CMC 旋转映射根部，CMC 屈曲/MCP/IP 的正屈曲角加权映射屈曲；`revo2_legacy` 可在线切回旧 MCP–IP–tip 骨链/IP 固定屈曲 + 根部阻尼雅可比 IK。两模式共用原目标滤波；旧 IK 左右手几何独立。真机遥操作默认按参考 Python 控制器算角速度，之后才做 SDK 换算及限幅。未复制 MANUS 或备用 Dex 路径。

## 5. 测试与依赖来源

```bash
cd ~/wuji-revo2-demo
./scripts/test.sh      # 先 build；隔离 ROS domain；不用真实手套或 SocketCAN
```

测试覆盖：左右手与原始 MuJoCo/完整 URDF 的多帧数值回归、同时间戳配对和异常帧拒绝、真实 ROS launch 的六路模拟预览、映射/限速/手动重使能，以及**真实 pyAgxArm 驱动在虚拟 CAN 上**的反馈解码、六字节位置/有符号速度顺序，以及速度模式的故障归零与锁止。它们不验证实际硬件的接线、机械方向或安全行程。

RViz 回归测试还检查腕部转动、无姿态时不伪造 TF、左右手隔离和固定腕兼容模式。额外运行 vendor 的原生 `test_glove_streams` 时，本机 Humble/Fast DDS 的图查询报告 QoS history/depth 为 `UNKNOWN/0`；两个上游 QoS 断言在未改动的 `wuji-ros2` 中也同样失败，与腕姿态数据是否有效无关。

构建以 Linux / ROS 2 Humble 的系统 Python 3.10 为基准。Wuji C SDK 不另行实现：vendor 默认获取并校验其 manifest 固定的 `2026.10.12` 发布包；本机有工作空间内的离线缓存。其他机器可正常联网构建，或用 `WUJI_SDK_ROOT=/path/to/extracted-sdk ./scripts/build.sh`（目录需含 `include/wuji_sdk.h`、`lib/libwuji_sdk_c.so`、`LICENSE`）。`build/`、`install/`、`log/`、`.cache/` 不纳入源码。来源与授权见 `src/wuji_revo2_retarget/SOURCE_NOTES.md`、`src/vendor/wuji_ros2/LICENSE` 及 `src/vendor/pyagxarm_vendor/upstream/LICENSE`。
