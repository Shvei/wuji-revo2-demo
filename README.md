# Wuji Glove → Revo2：新用户启动指南

用 **Wuji 数据手套**遥操作普通 **Revo2 灵巧手**，运行于 Linux / ROS 2 Humble。可单独控制左手或右手，也可[一次启动双手](#45-一次启动双手遥操)。不适用于 Revo2 Pro/Touch 的其他协议。

程序的流程是：**手套数据 → 手指目标重定向 → Revo2 桥接器 → 电机反馈**。当前随包配置使用速度控制：根据目标位置和实测位置的误差计算速度，再调用 classic 后端的 `speed_ctrl()`；不是直接把手套采样率作为电机发送频率。

**第一次使用，建议按顺序完成：准备环境 → 模拟预览 → 真手套预览 → 真机控制。** 已在本机构建过的用户，可以直接加载环境，再选择需要的模式。

| 想做什么 | 启动方式 | 是否连接 Revo2 |
|---|---|---|
| 没有设备，先熟悉程序 | `source:=mock`，默认模式 | 否 |
| 有手套，只看动作和目标 | `source:=glove`，不加 `hardware:=true` | 否 |
| 手套驱动已经在其他终端运行 | `source:=topics` | 否，只做预览 |
| 控制真实 Revo2 | `source:=glove hardware:=true`，并填写硬件参数 | 单手默认手动使能；双手默认自动使能遥操 |

> 本文命令默认工作空间为 `~/wuji-revo2-demo`、右手、手套命名空间 `/glove`。左手将 `side:=right` 改为 `side:=left`，相应节点和话题路径中的 `/right/` 也改为 `/left/`。

## classic 接入与双程序共存

本工程只使用 **classic CAN / pyAgxArm Revo2 后端**，不再提供 CAN FD 腕部隧道模式。Revo2 即使物理安装在 Nero 腕部，本机 `canfl` / `canfr` 上已验证的主机侧反馈仍是 `0x1C0`～`0x1C3` 标准帧。物理安装位置不再用于选择另一种驱动；程序不会切换 CAN 模式、改写波特率或使能设备电机。

使用 `bash scripts/build.sh` 构建，加载环境后即可启动：

```bash
ros2 launch wuji_revo2_bringup dual_teleop.launch.py
```

两侧默认：手套 SN `WG1JA01B9T8D2013` / `WG1KA06260812544`，CAN `canfl` / `canfr`，`arm_model:=nero`、`firmware:=default`。双手默认自动使能遥操，不自动回零；有效反馈和新鲜手套输入到齐后可能立即运动。`hand_transport:=classic` 仍兼容旧命令，但可以省略；不再有从站地址或专用 SDK Python 参数。

**同时启动 `dual-nero-teleop` 时，必须让它的两侧 `effector: null`，由它只控制双臂、本工程只控制双手。** 不要同时使用两个手控制器。本工程的 CAN 锁仅约束本工程，不能阻止不遵守锁的外部程序。

接线、反馈检查和程序共存说明见 [Nero 腕部挂载 Revo2 的 classic 接入说明](docs/NERO_CLASSIC_CN.md)。

## 可选：新增 AGX retargeting 后端

原有算法和默认启动方式保持不变。现在可通过 `retarget_backend:=agx` 使用独立的 AGX 整手骨架优化方案，仍复用现有 Revo2 桥接器、速度反馈控制和使能保护（单手默认手动，双手默认自动）。

首次使用先执行 `./scripts/setup_agx.sh` 安装隔离依赖，再执行 `./scripts/build.sh` 并重新加载环境。只读模拟预览：

```bash
ros2 launch wuji_revo2_bringup teleop.launch.py source:=mock retarget_backend:=agx
```

AGX 只使用 `hand_skeleton`，不使用 `joint_angles` 或 `thumb_mode`。输入坐标、模型行程适配、配置和真手套/真机启动方法见 [AGX 使用指南](docs/AGX_RETARGETING_CN.md)。

两套配置已分开，默认不会交叉加载：

| 方案 / 用途 | 源码配置 |
|---|---|
| 原方案：重定向、行程和速度控制 | `src/wuji_revo2_bringup/config/demo.yaml` |
| AGX：行程和 bridge 速度控制 | `src/wuji_revo2_agx_retarget/config/revo2_control.yaml` |
| AGX：骨架输入和求解器入口 | `src/wuji_revo2_agx_retarget/config/agx.yaml` |

AGX 启动脚本用 `AGX_CONTROL_CONFIG` 指定控制配置，原脚本仍用 `DEMO_CONFIG`。直接 launch 未传 `config:=...` 时也按 `retarget_backend` 选择上述默认文件；显式 `config:=...` 则覆盖所选方案的控制配置，并同时传给其 retarget 和 bridge。原 `demo.yaml` 没有改动，AGX 新控制配置初始保留拆分前的数值，没有额外提速或标定。

捏合留缝或错位时，可用 `./scripts/inspect_agx_pinch.sh --finger index --seconds 15` 只读采集逐指模型误差和 bridge 跟随误差。该工具不会启动/使能设备或发布运动指令；模型指尖距离不是实机指腹间隙，详见上述指南第 10 节。

## 1. 准备环境

### 首次构建

需要先安装 ROS 2 Humble、`colcon` 和 `rosdep`。使用系统 Python `/usr/bin/python3`，避免在激活的 Conda 环境中混用其他 ROS 工作空间。

```bash
cd ~/wuji-revo2-demo
source /opt/ros/humble/setup.bash

# 新机器尚未装齐依赖时执行；已有环境可以跳过这一行。
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble

./scripts/build.sh
```

所需的 Wuji ROS 消息、驱动及 SDK vendor 包已放在 `src/` 中，不必先构建或加载原来的 `wuji-ros2`、`Revo-Retargeting` 工作空间。构建脚本优先使用本地 SDK 缓存；没有缓存时需要联网获取固定版本。离线 SDK 的设置见 [进阶参考](docs/ADVANCED_GUIDE_CN.md)。

### 构建时报 `option --editable not recognized`

这通常是 `~/.local/lib/python3.10/site-packages` 中的新版 setuptools 覆盖了系统版本，而当前 colcon 的符号链接安装仍调用旧式 `setup.py develop --editable`。`Unknown distribution option: 'tests_require'` 是同一环境下的警告，真正使构建失败的是 `--editable` 参数不兼容；其他包的 `Aborted` 是本次构建中止的结果。

`./scripts/build.sh` 已设置 `PYTHONNOUSERSITE=1`，仅在构建进程及其子进程中禁用用户级 Python 包，配合系统 Python 使用 ROS Humble 的构建工具，不卸载或降级全局依赖。遇到上述错误，直接重新执行：

```bash
cd ~/wuji-revo2-demo
./scripts/build.sh
```

如果需要直接调用 colcon 构建全部包，使用完整的 `--symlink-install` 参数并同样隔离用户级依赖：

```bash
source /opt/ros/humble/setup.bash
PYTHONNOUSERSITE=1 /usr/bin/colcon build --symlink-install
```

通常不必删除 `build/`、`install/` 或 `log/`。可先检查系统 Python 的实际依赖来源：

```bash
PYTHONNOUSERSITE=1 /usr/bin/python3 -c 'import setuptools; print(setuptools.__version__); print(setuptools.__file__)'
PYTHONNOUSERSITE=1 /usr/bin/python3 -c 'from setuptools.command.develop import develop; print([option[0] for option in develop.user_options])'
```

setuptools 应来自系统目录（例如 `/usr/lib/python3/dist-packages`），第二条命令的输出应包含 `editable` 和 `build-directory=`。如果系统版本也不支持这些参数，需要恢复与当前 colcon 兼容的构建环境；仅设置 `PYTHONNOUSERSITE=1` 不会修复已被替换的系统包。

### 构建时报消息库 CMake 目标不存在

如果 `wuji_glove_driver` 报 `geometry_msgs::geometry_msgs`、`sensor_msgs::sensor_msgs`、`std_msgs::std_msgs` 或 `wuji_msgs::wuji_msgs` 目标不存在，这是消息依赖的 CMake 写法与当前 ROS Humble 环境不兼容。当前工作空间已改用 `ament_target_dependencies` 解析并公开传递这些依赖，节点和测试目标仍使用原有消息接口；无需修改系统 ROS 包。更新源码后重新执行 `./scripts/build.sh` 即可。

### 每个新终端都要加载环境

启动、使能、查看话题和调参的终端，都先执行：

```bash
cd ~/wuji-revo2-demo
source /opt/ros/humble/setup.bash
source install/local_setup.bash
```

所有相关终端的 `ROS_DOMAIN_ID` 要一致；若你已经设置了该变量，另一个终端也要使用同一值。下文不再重复这三行。

## 2. 先运行模拟预览，不连接任何设备

在桌面终端执行：

```bash
ros2 launch wuji_revo2_bringup teleop.launch.py source:=mock rviz:=true
```

程序会生成模拟手套动作，并在 RViz 中显示手套。**此模式不连接 CAN、不使能 Revo2。** 无桌面环境时去掉 `rviz:=true`，仍可通过话题检查数据。

在另一个已加载环境的终端查看：

```bash
ros2 topic echo --once /revo2_demo/preview/right/target_joint_states
ros2 topic echo --once /revo2_demo/preview/right/preview_position
```

- `target_joint_states`：六路目标关节角，单位 rad。
- `preview_position`：目标角换算后的六路 SDK 位置档位，**不是电机实测位置**。
- 模拟动作下六路目标应随时间变化；在启动终端按 `Ctrl+C` 退出。

## 3. 接入真手套，仍然只预览

先退出上一节的模拟程序。给手套供电，确认手套可被 SDK 发现，当前用户的手模/标定正确，且没有其他程序占用同一只手套。

```bash
ros2 launch wuji_revo2_bringup teleop.launch.py source:=glove side:=right rviz:=true
```

只有一只可唯一识别的右手套时，预览可省略序列号；有多只同侧手套时，追加 `serial_number:=你的真实SN`，用手套标签或 SDK 发现日志中的值，**不要原样复制占位符**。

依次张手、握拳、单动各指、弯曲和转动拇指。检查 RViz 中的手套动作，以及第 2 节的两个 `preview` 话题是否符合预期。这一步不会启动 Revo2 桥接器。

**如果手套驱动已经运行，不要再启动第二个驱动**，改用：

```bash
ros2 launch wuji_revo2_bringup teleop.launch.py source:=topics glove_ns:=glove side:=right rviz:=true
```

它订阅已有的 `/glove/hand_skeleton` 和 `/glove/joint_angles`；两条消息必须来自同一只手，源时间戳完全相同。RViz 的整手姿态还需要 `/glove/wrist_transform`。

## 4. 启动真实 Revo2，控制全部手指

### 4.1 启动前确认

- 已完成真手套预览，手别与机械手一致。
- Revo2 已固定、供电，CAN 接线和接口速率按实际设备配置完成；本程序不会替你配置 CAN。
- 已退出前面的预览 launch，以及其他占用同一手套或写入同一 Revo2 的程序。
- 确认实际的控制器类型、固件选项和 CAN 接口；准备可独立操作的断电/急停。

可以只读检查接口信息：

```bash
ip -details link show can0
```

下面以 **Nero 控制器、pyAgxArm 固件选项 `default`、CAN 接口 `can0`** 为例；不匹配时必须替换。`arm_model` 指 pyAgxArm 控制器类型，**不是把手型号改成 Nero**。

### 4.2 终端 A：启动手套、桥接器和 RViz

**一键脚本（包含启动回零）：**

```bash
./scripts/start_right_revo2.sh
```

脚本自动加载本工作空间环境，提示输入真实手套 SN，并固定启动 **右手、全部六通道、speed、`home_on_start:=true`、手套与 Revo2 联合 RViz**。也可用 `./scripts/start_right_revo2.sh 你的真实SN`，或把真实 SN 填入脚本顶部的 `DEFAULT_GLOVE_SN`，以后无需输入。默认使用 `nero / default / can0`；其他硬件选项见 `./scripts/start_right_revo2.sh --help`。

**该脚本会在启动后回零并发生真实运动，回零完成后仍需按第 4.3 节手动使能。** 它不配置 CAN、不自动使能，也不修改你的速度参数或拇指映射。

**不需要启动回零时，使用下面这条手动命令：**

```bash
read -r -p '请输入右手手套的实际 SN：' GLOVE_SN

ros2 launch wuji_revo2_bringup teleop.launch.py \
  source:=glove side:=right \
  "serial_number:=${GLOVE_SN:?请先输入真实手套 SN}" \
  hardware:=true arm_model:=nero firmware:=default can_channel:=can0 \
  active_channel:=all control_mode:=speed \
  "config:=$PWD/src/wuji_revo2_bringup/config/demo.yaml" \
  revo2_rviz:=true
```

这是一条**全部手指速度遥操**的完整启动命令：`active_channel:=all` 包含拇指屈曲、拇指根部和其余四指。`revo2_rviz:=true` 在同一个窗口显示手套、Revo2 实际位置和调参数据；没有桌面时去掉该参数。

**两种启动方式都默认禁用遥操，不会立即跟随手套。** 看到 `teleop DISABLED until ~/enable is called` 是正常状态，不是启动失败。上面的手动命令不自动回零；一键脚本已开启启动回零。

如想先验证单指，将命令中的 `active_channel:=all` 替换为 `active_channel:=index_finger`。这个设置需重启生效；验证后再改回 `all`。速度模式下未选中的通道接收零速度。

### 4.3 终端 B：检查数据，再使能

先加载第 1 节的环境，再执行：

```bash
ros2 topic echo --once /revo2_demo/live/right/target_joint_states
ros2 topic echo --once /revo2_demo/live/right/bridge/feedback_position
```

此时应有新鲜的手套目标和六路实测位置。让手套姿态接近机械手当前姿态，确认手指周围无干涉后，显式使能：

```bash
ros2 service call /revo2_demo/live/right/bridge/enable std_srvs/srv/SetBool '{data: true}'
```

检查返回的 `success: true`；否则查看返回原因和终端 A 的日志。成功后移动手套，Revo2 应开始跟随，可以观察已发送的速度：

```bash
ros2 topic echo /revo2_demo/live/right/bridge/sent_speed
```

### 4.4 停止遥操

```bash
ros2 service call /revo2_demo/live/right/bridge/enable std_srvs/srv/SetBool '{data: false}'
```

然后在终端 A 按 `Ctrl+C` 退出。速度模式会在需要时尝试下发零速度，**软件禁用、退出或关闭 RViz 不等同于物理急停/卸力**。

**可选：启动时回零。** 只有确实需要时，才在真机命令末尾加 `home_on_start:=true`。它会授权选中通道用位置控制移动到 SDK 位置 0，不是编码器标定；即使遥操尚未使能，也可能发生运动。等日志出现 `Startup homing complete` 后，再调用使能服务；不加该选项就是上面的默认流程。

### 4.5 一次启动双手遥操

先按第 1 节构建并加载环境，按第 4.1 节检查设备。左右 Revo2 必须接在**不同的 SocketCAN 接口**上。双手入口已设置本机的默认设备绑定：

| 手别 | 手套 SN | Revo2 CAN 接口 |
|---|---|---|
| 左手 | `WG1JA01B9T8D2013` | `canfl` |
| 右手 | `WG1KA06260812544` | `canfr` |

双手入口默认 `source:=glove`、`hardware:=true`、`arm_model:=nero`、`firmware:=default`。参数名是 `arm_model`，不是 `arm_mode`；控制器或固件不匹配时请显式覆盖。启动前确认 `canfl` 和 `canfr` 已启用且速率正确，程序不会创建、重命名或配置 CAN 接口。

**双手入口默认 `auto_enable:=true`：手套输入和 Revo2 反馈检查通过后，自动开启遥操，可能立即产生真实运动；不自动回零。** 设备仍须供电并处于已使能状态，程序不会代替上位机使能设备电机。本工程固定使用 `classic` 传输，无需指定传输模式，加载环境后启动：

```bash
ros2 launch wuji_revo2_bringup dual_teleop.launch.py
```

两只手套分别绑定上述默认 SN，发布到 `/glove/left` 和 `/glove/right`。更换设备时，可用 `left_serial_number:=实际左手套SN`、`right_serial_number:=实际右手套SN`、`left_can_channel:=实际左手CAN接口` 和 `right_can_channel:=实际右手CAN接口` 覆盖默认值。若要恢复按手别自动发现，显式传入 `left_serial_number:="" right_serial_number:=""`。可通过 `left_config:=...` 和 `right_config:=...` 分别加载标定；不指定时各自使用所选后端的默认配置。需要反馈界面时加 `revo2_rviz:=true`，会打开两个独立窗口。

**四指映射按左右手分别设置（`retarget_backend:=current`）：** 当前 Wuji 左手四指的屈曲角方向与右手相反。`side:=left` 时 `four_angle_signs` 默认十二项均为 `-1.0`，`side:=right` 时均为 `+1.0`；不会对原始角度全局取绝对值，也不会修改拇指映射、机器人行程或控制增益。单手和双手入口均生效，模拟手套也使用对应方向。随包 `demo.yaml` 不再在公共配置中指定 `four_angle_signs`，避免覆盖左右手的默认方向。

如需按实际手型单独标定，仍可在 `left_config` / `right_config` 指定的 YAML 中覆盖 `four_angle_signs` 和 `four_zero_rad`。两者均为十二项，顺序为食指、中指、无名指、小指，每指按 MCP 屈曲、PIP、DIP 排列；零点单位为 rad，计算顺序是先减原始角度零点，再乘方向。默认零点仍为零，不代表已完成个人手型标定。不要在公共配置里给两侧强制设置同一套方向。

**方向修正需退出并重新启动遥操后生效。** 不要在遥操使能时在线修改方向或零点，以免目标突然变化；标定和检查时请加 `auto_enable:=false` 启动，先确认四指目标，再逐侧使能。

正常双手启动后**无需再发送使能服务请求**。自动使能只执行一次：先校验反馈和新鲜手套输入，再从实测位置建立控制会话，只跟随使能后新收到的手套帧；不会重放启动前的缓存目标。速度模式同时要求六个电机空闲。输入异常、反馈丢失、设备状态故障或人工禁用后保持关闭，恢复后仍须检查并手动重新使能，不会反复自动重启。`~/telemetry` 中 `auto_enable_pending` 表示尚在等待启动条件，`armed` 表示遥操已使能。

如需保留人工检查流程，可显式关闭自动使能：

```bash
ros2 launch wuji_revo2_bringup dual_teleop.launch.py auto_enable:=false
```

然后按第 4.3 节分别检查 `/revo2_demo/live/left` 和 `/revo2_demo/live/right` 下的目标和实测反馈，确认对应关系正确、周围无干涉后逐侧使能：

```bash
ros2 service call /revo2_demo/live/left/bridge/enable std_srvs/srv/SetBool '{data: true}'
ros2 service call /revo2_demo/live/right/bridge/enable std_srvs/srv/SetBool '{data: true}'
```

停止时先分别用 `{data: false}` 禁用两侧，再退出 launch。**由于双手入口默认连接真机，离线预览必须显式关闭硬件。** 不连接任何设备的双手模拟：

```bash
ros2 launch wuji_revo2_bringup dual_teleop.launch.py source:=mock hardware:=false
```

只连接真实双手套、预览数据但不连接 Revo2：

```bash
ros2 launch wuji_revo2_bringup dual_teleop.launch.py hardware:=false
```

## 5. 已经在遥操，如何单独打开查看器？

不要再次启动手套或桥接器。另开一个已加载环境的桌面终端：

```bash
ros2 launch revo2_feedback_rviz revo2_view.launch.py side:=right glove_ns:=glove
```

窗口中显示彩色手套、白色 Revo2 模型、青色 SDK 骨架和跟踪数据。**Revo2 模型由驱动实测位置更新，不是手套目标动画。** 面板可查看误差、已发送速度、电流、电机状态和实时增益。`STALE` 表示反馈陈旧，模型保留最后姿态不代表仍有实时数据。

以下是离线模拟数据的显示示例，不是实机采集：

![手套、Revo2 实际位置模型与调参面板](docs/revo2_combined_rviz_offline.png)

## 6. 切换 Revo2 拇指的新旧控制方式

这是**拇指目标映射**的开关，不是位置/速度模式开关；两种方式都控制 **Revo2**。

| `thumb_mode` | 拇指方式 |
|---|---|
| `joint_thumb` | 当前默认：用 Wuji CMC/MCP/IP 关节角生成拇指目标 |
| `revo2_legacy` | 之前的方式：骨链屈曲估计 + 根部空间 IK |

程序运行时，在已加载环境的终端执行：

```bash
# 切回之前的 Revo2 拇指方式
ros2 param set /revo2_demo/live/right/retarget thumb_mode revo2_legacy
# 切到新重映射
ros2 param set /revo2_demo/live/right/retarget thumb_mode joint_thumb
```

也可以在启动命令后追加 `thumb_mode:=revo2_legacy`。纯预览将节点路径中的 `live` 改为 `preview`。切换在下一对完整手套帧生效，可能改变拇指目标，但不会改变四指算法、速度参数或使能状态。

旧名称 `revo3_thumb` 仅作为 `revo2_legacy` 的兼容别名保留，来自参考项目算法名，**不表示控制 Revo3**。

## 7. 修改配置与在线调参

原方案主要配置是带中文注释的 [demo.yaml](src/wuji_revo2_bringup/config/demo.yaml)。第 4 节命令显式加载源码中的这一份，避免改了源码文件却启动了安装目录的另一份配置。**AGX 的行程/速度请改独立的 [revo2_control.yaml](src/wuji_revo2_agx_retarget/config/revo2_control.yaml)，不要改原方案的 demo.yaml。** AGX 的骨架/求解参数在同目录 `agx.yaml`；旧拇指映射参数对 AGX 不生效。

- **改文件用于下次启动**：编辑 YAML 后重启程序；文件不会被运行中的节点自动重新读取。
- **在线调参**：在另一个已加载环境的桌面终端运行：

```bash
ros2 run rqt_reconfigure rqt_reconfigure
```

选 `/revo2_demo/live/right/bridge` 调速度，选 `/revo2_demo/live/right/retarget` 调拇指映射和输入校正。修改后按 Enter，节点会验证并应用。纯预览没有 `bridge`。

| 常用参数 | 用途 |
|---|---|
| `velocity_kp` / `velocity_kd` | 位置误差的比例增益 / 误差变化率的微分增益 |
| `target_filter_alpha` / `target_filter_alpha_fast` | 控制器目标滤波；权重越大越快跟随，也更易传入抖动 |
| `velocity_max` | 控制器角速度上限，rad/s |
| `max_abs_speed_sdk` | 最后发送给 SDK 的速度指令幅值上限 |
| `thumb_velocity_brake_max` / `thumb_velocity_brake_zone` | 拇指接近目标时的制动速度及区域 |
| `thumb_mode` 和 `thumb_prox_*` | 拇指映射方式及新映射的屈曲权重、零位、量程等 |

完整解释见 YAML 和 [进阶参考](docs/ADVANCED_GUIDE_CN.md)。当前 `velocity_max=4.0`、`sdk_speed_per_rad_s=20.0`，普通速度输出上限约为 **±80 SDK 单位**，即使 `max_abs_speed_sdk=100`；SDK 指令值不是独立测得的电机转速。

`control_mode`、`active_channel` 和行程映射端点等属于启动参数，需重启。`max_units_per_s` 用于位置控制/回零，**不能用它给速度遥操提速**。默认 launch 若不指定 `config`，读取安装目录的配置；修改源码 YAML 后要重建，或像第 4 节那样显式指定源码路径。

**在线修改不会自动保存。** 调好后，可在节点仍运行时仅保存指定参数，并保留 YAML 中文注释：

```bash
./scripts/save_demo_params.py /revo2_demo/live/right/bridge velocity_kp velocity_kd
./scripts/save_demo_params.py /revo2_demo/live/right/retarget thumb_mode
# AGX：明确选择自己的保存文件，不会写入原方案 demo.yaml
./scripts/save_demo_params.py /revo2_demo/live/right/bridge velocity_kp velocity_kd --backend agx
```

保存脚本默认仍是原方案；AGX 必须加 `--backend agx`。若启动时指定了自定义文件，保存时用 `--file /实际配置路径.yaml` 指向同一文件。不要直接用 `ros2 param dump` 或 rqt 的 Save 覆盖控制 YAML；它们不是本项目的注释保留合并工具。

## 8. 常用话题与六路顺序

所有六路数组都按以下顺序；**拇指有两路，食指是第 3 项 / 下标 2**：

| 下标 | 通道 | 含义 |
|---|---|---|
| 0 | `thumb_tip` | 拇指屈曲 |
| 1 | `thumb_base` | 拇指根部侧摆/对掌 |
| 2 | `index_finger` | 食指 |
| 3 | `middle_finger` | 中指 |
| 4 | `ring_finger` | 无名指 |
| 5 | `pinky_finger` | 小指 |

| 右手话题 | 看什么 |
|---|---|
| `/glove/joint_angles`、`/glove/hand_skeleton` | 原始手套关节角和骨架 |
| `/revo2_demo/live/right/target_joint_states` | 重定向目标角，rad |
| `/revo2_demo/live/right/preview_position` | 映射后的目标 SDK 位置 |
| `/revo2_demo/live/right/bridge/feedback_position` | 驱动实测 SDK 位置 |
| `/revo2_demo/live/right/bridge/sent_speed` | 最近成功下发的速度命令；仅速度模式 |
| `/revo2_demo/live/right/bridge/pd_error` | 控制器滤波目标与实测位置的误差，rad；仅有效速度 PD 更新时发布 |
| `/revo2_demo/live/right/bridge/telemetry` | JSON 遥测：电流、状态、使能、故障及 PD 数据等 |
| `/revo2_demo/actual/right/revo2/tracking_error` | 查看器的目标减实测模型角误差；需启动 Revo2 查看器 |

`sent_speed` 不是实际运动速度；`tracking_error` 与 `pd_error` 的目标滤波/角度标定可能不同，不能直接当成同一个误差。位置模式看 `bridge/sent_position`，不用 `sent_speed`。

## 9. 常见启动问题

| 现象 | 先检查什么 |
|---|---|
| `Package ... not found` | 是否完成构建，并在当前终端加载 `install/local_setup.bash` |
| 使能服务一直等待 | 是否为 `hardware:=true` 的真机管线、桥接器是否仍在运行、手别路径和 ROS domain 是否一致 |
| 手套能显示，但 Revo2 不动 | 真机默认禁用；检查使能返回、`active_channel` 和终端 A 日志 |
| 真手套没有目标消息 | 查看手套驱动日志、两个输入话题及其时间戳；确认没有重复驱动 |
| `Invalid Wuji frame` / `Wuji input fault` | 手别、输入数据、标定或完整帧配对异常；先解决输入问题，再手动重新使能 |
| `state=2 (stalled)` / `DISABLED` | 设备报告堵转或其他故障，检查通道、机械干涉、负载与行程；恢复后仍需手动重新使能 |
| 调参窗口看不到节点 | 调参终端是否加载同一环境、使用同一 ROS domain；预览模式本就没有桥接器 |
| RViz 手指动，但整手不转 | 检查 `/glove/wrist_transform`；旧录包无腕姿态时用 `pose_mode:=fixed` |
| 编辑 YAML 后没变化 | 文件修改不自动在线生效；核对实际 `config` 路径并重启，或通过在线参数修改 |

只读查看手套输入时，可使用：

```bash
ros2 topic echo --once --qos-reliability best_effort /glove/joint_angles
ros2 node info /revo2_demo/live/right/bridge
```

**电流反馈目前只用于观测，不按电流数值大小软件停机。** 设备状态故障和输入/反馈超时等现有处理仍然存在；程序也没有关闭或修改设备端保护。

## 10. 录包、测试与进一步阅读

- 想录 bag 分析跟随和调参：见 [录包步骤](docs/ADVANCED_GUIDE_CN.md#录包用于调参分析)，包含输入、目标、反馈、速度、误差和前后参数快照。
- 详细的速度控制、拇指标定、RViz 数据解释与依赖说明：见 [进阶参考](docs/ADVANCED_GUIDE_CN.md)。
- 参考项目算法说明：[REVO_RETARGETING_ALGORITHM_CN.md](REVO_RETARGETING_ALGORITHM_CN.md)。
- 本项目算法来源与适配差异：[SOURCE_NOTES.md](src/wuji_revo2_retarget/SOURCE_NOTES.md)。

需要做离线回归测试时，在工作空间根目录执行：

```bash
./scripts/test.sh
```

**不要直接对测试目录做无筛选的 pytest 收集，也不要把手动 SDK 测试脚本当启动入口。** `test_revo2_sdk.py` 导入时会连接真实 `can0` 并发送位置命令，`test_sdk_sweep.py` 会间接导入它；上面的离线测试脚本已明确排除两者。
