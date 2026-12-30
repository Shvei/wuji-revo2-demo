# Revo-Retargeting 全链路算法说明：从手套映射到 Revo2 控制

> **源码核对日期：2026-12-03。** 以当前工作区实际文件为准，而不是仅依据 README 或注释。
> 分支：`revo2_retargeting`；HEAD：`6256138527459435a40b13a095b69be4cadd66b6`。
> 当前工作区包含未提交的 Wuji 接入文件及 `revo3_thumb_retargeter.py` 修改，因此本文也覆盖这些实现；不能把它们视为该 HEAD 已提交的功能。
> 本文是算法与工程调用链说明，不代表真机验收或安全认证。官方手套 SDK 的内部骨架重建、Revo2 固件内部电机环不在本仓库中，本文只追踪到仓库实际调用的 SDK 接口。

## 目录

1. [核心结论与全局数据流](#1-核心结论与全局数据流)
2. [模块分工、启动组合和运行频率](#2-模块分工启动组合和运行频率)
3. [全链路统一的数据约定](#3-全链路统一的数据约定)
4. [手套输入：MANUS、Hex、Wuji](#4-手套输入manushexwuji)
5. [四指算法：三个屈曲角压缩成一个主动关节](#5-四指算法三个屈曲角压缩成一个主动关节)
6. [拇指算法：骨链屈曲估计与 MuJoCo IK](#6-拇指算法骨链屈曲估计与-mujoco-ik)
7. [可选算法与兼容分支](#7-可选算法与兼容分支)
8. [标定：手套标定与重定向标定](#8-标定手套标定与重定向标定)
9. [目标输出、滤波和配置生效关系](#9-目标输出滤波和配置生效关系)
10. [速度闭环：Python 后端与 C++ 后端](#10-速度闭环python-后端与-c-后端)
11. [Revo2 驱动：速度如何真正到达硬件](#11-revo2-驱动速度如何真正到达硬件)
12. [端到端伪代码与数值例子](#12-端到端伪代码与数值例子)
13. [现有边界、容易误读之处与排查顺序](#13-现有边界容易误读之处与排查顺序)
14. [验证情况与源码索引](#14-验证情况与源码索引)

---

## 1. 核心结论与全局数据流

**本项目不是把人手的每个关节一一复制给机器人，而是把高维的人手运动压缩为 Revo2 每只手的 6 个主动关节目标，再用位置误差生成速度命令。**

当前主算法 `revo3_thumb` 是一个混合方案：

- **食指、中指、无名指、小指：**优先将 MCP/PIP/DIP 的屈曲角加权，映射成各自的一个主动近端关节角。
- **拇指屈曲：**有有效 PIP/DIP/指尖骨链时，直接由两段骨向量的夹角估计。
- **拇指侧摆：**在上述屈曲角固定的条件下，使用 MuJoCo 正运动学和雅可比 IK 求解。
- **拇指骨链不完整：**退回同时优化两个主动拇指关节的 IK。
- **四指角度信息不可用：**如果 Dex 后备可用，则保留其指尖向量重定向结果。
- **最终执行：**6 维目标角经过滤波，通过 Python 或 C++ 位置误差闭环生成 `rad/s` 速度，再由驱动转换成 SDK 设备整数命令。

`revo3_thumb` 中的 “Revo3” 表示拇指算法来源/风格，不表示最终控制的是 Revo3。最终关节、限位、驱动和控制器均面向 Revo2。[S1][S2]

### 1.1 总体流程

```mermaid
flowchart TD
    M["MANUS SDK<br/>骨架 + ergonomics"] --> MP["manus_ros2<br/>ManusGlove"]
    H["Hex UDP<br/>positions + angles JSON"] --> HP["hex_glove_driver<br/>适配为 ManusGlove"]
    MP --> IN["ManusRevo2Node<br/>关键点提取 / 坐标变换"]
    HP --> IN
    W["外部 Wuji ROS 驱动<br/>21 点骨架 + 关节角"] --> WI["WujiInputAdapter<br/>校验 / 腕坐标对齐 / 精确时间配对"]
    IN --> ALG["revo3_thumb<br/>四指角度压缩 + 拇指混合 IK"]
    WI --> ALG
    ALG --> TGT["6 维目标角 rad<br/>输出限位 / 目标滤波"]
    TGT --> PY["Python Revo2TeleopController<br/>JointState 反馈 → PD 速度"]
    TGT --> CPP["C++ Revo2PidController<br/>硬件状态 → PD + 目标速度前馈"]
    PY --> FWD["joint_forward_vel_controller"]
    FWD --> HW["BraincoHandHardware.write<br/>rad/s → SDK 整数速度"]
    CPP --> HW
    HW --> API["BraincoHandApi → SessionBase<br/>stark_set_finger_speeds"]
    API --> ROBOT["Modbus / CANFD<br/>Revo2 固件与电机"]
    ROBOT --> READ["stark_get_motor_status<br/>设备状态 → rad / rad/s"]
    READ --> CPP
    READ --> JS["JointStateBroadcaster"]
    JS --> PY
```

此外存在一个旧的单体模式：`retarget_node.py` 自己完成输入、算法、滤波、反馈闭环和命令发布。它并不是当前默认的拆分式流程。[S3][S4][S5]

### 1.2 一定要区分的三个量

| 层级 | 变量 | 含义 | 单位 |
|---|---|---|---|
| 手套输入 | `finger_tips`、`thumb_pip`、`thumb_dip` | 手部关键点位置 | m |
| 重定向输出 | `q_target` | 希望 Revo2 主动关节达到的角度 | rad |
| 控制输出 | `command_velocity` | 驱动要执行的有符号速度 | rad/s |

**“重定向得到目标角”不等于“机器人已经到达该角度”。**真正闭环还要读取 Revo2 实际位置，计算误差，再持续更新速度。[S1][S4][S5][S6]

---

## 2. 模块分工、启动组合和运行频率

### 2.1 仓库模块

| 模块 | 责任 | 是否参与主算法 |
|---|---|---|
| `manus_ros2` | MANUS SDK 连接、骨架/ergonomics 缓存、发布手套消息、加载 `.mcal` | 输入层 |
| `manus_ros2_msgs` | 定义 `ManusGlove`、骨架节点、ergonomics 等消息 | 数据接口 |
| `hex_glove_driver` | 收 Hex UDP JSON，构造兼容手套消息 | 可选输入层 |
| `manus_revo2_retarget` | 输入解析、重定向算法、目标发布、Python 控制器 | 算法/控制核心 |
| `revo2_driver` | C++ 控制器、硬件接口、SDK 会话、Modbus/CANFD 通信 | 控制/硬件核心 |
| `revo2_description` | 硬件系统 URDF/xacro、初始位置、显示模型 | 硬件描述 |
| 本包 `brainco_hand/*.urdf` | 重定向使用的运动学模型 | IK/Dex 模型 |
| MuJoCo viewer、plot、bag 分析工具 | 显示目标、反馈、骨架及分析抖动 | 观察工具，不是电机闭环 |

Wuji 原生节点依赖外部的 `wuji_glove_driver`、`wuji_msgs`；这两个包的 SDK 实现并不在本仓库中。本文对 Wuji 的描述以本仓库接入端实际要求的数据接口为边界。[S7][S8][S9]

### 2.2 三种控制组合

| 组合 | 启动条件 | 重定向节点输出 | 实际速度环 |
|---|---|---|---|
| 拆分 Python | `use_split_controller:=true`，`controller_backend:=python_topic` | `JointState` 目标 | `Revo2TeleopController` → forward velocity controller |
| C++ ros2_control | `controller_backend:=ros2_control`，别名 `ros2_control_pid` / `pid` | `JointState` 目标 | `Revo2PidController` 直接写 velocity interface |
| 旧单体 | Python 后端且 `use_split_controller:=false` | 直接发布速度，或旧的位置/速度组合 | `ManusRevo2Node` 内部闭环 |

`pipeline_launch.py` 用以下逻辑决定是否只发布目标：

```python
target_only = use_split_controller or use_ros2_control_pid
```

因此选择 C++ 后端时，即使 `use_split_controller:=false`，重定向节点仍然是 target-only，不会再并行启动 Python 速度控制器。target-only 且 `hand_mode:=both` 时会拆成左右两个重定向进程，各自只初始化对应手模型。[S3]

### 2.3 真正的默认值，而不是 README 中的推荐值

- `real_hand_pipeline_launch.py` 和 `pipeline_launch.py` 的 **代码默认后端是 `python_topic`**。
- 顶层 README 推荐的 MANUS 真机命令会显式写 `controller_backend:=ros2_control`。
- `hex_real_hand_pipeline_launch.py` 的代码默认后端是 **`ros2_control`**。
- `wuji_pipeline_launch.py` 默认只启动原生预览节点，**不启动 Revo2 硬件驱动**，也默认不启动 Wuji 驱动。[S3][S10][S11][S12]

不要把“推荐命令选择了某个后端”误写成“所有 launch 都默认该后端”。

### 2.4 频率与时间关系

| 环节 | 当前默认/实现 | 说明 |
|---|---|---|
| MANUS ROS 发布 | 60 Hz | 参数 `publish_rate_hz`，发布缓存的最新 SDK 数据 |
| Hex UDP 轮询 | 每 1 ms | 轮询频率不等于源数据帧率；收到 positions 帧才发布适配帧 |
| MANUS 重定向 | 100 Hz | `create_timer(0.01, retarget_callback)`；可重复处理同一缓存输入 |
| Python 拆分控制器 | 100 Hz | `teleop_controller.yaml` 的 `control_hz` |
| 旧单体控制 | 100 Hz | `control_callback` 定时器 |
| 真机组合 launch 的硬件更新 | 20 Hz | `real_hand_pipeline_launch.py` 的 `update_rate` 默认值，传给 controller manager |
| 单独 driver launch | 缺省使用 500 Hz | `HAND_UPDATE_RATES`；组合 launch 显式传 20 会覆盖它 |
| C++ 速度环 | 跟 controller manager 一起运行 | 在默认真机组合中是配置的 20 Hz，不是 Python 的 100 Hz |
| Wuji 重定向 | 输入帧驱动 | 每个新的完整精确配对求解/发布一次，没有 100 Hz 缓存目标重发定时器 |
| Wuji watchdog | 默认每 0.1 s | `min(input_timeout / 2, 0.1)`，只检查状态，不重发目标 |

以上是配置/定时器值，不保证真机实测频率。串口 SDK 和触觉同步读取耗时也会影响实际周期。[S3][S4][S5][S7][S8][S9][S10][S13]

真机组合 launch 默认先启动驱动，16 s 后尝试切换控制器，18 s 后启动重定向，19 s 后启动 plot。控制器切换会根据后端选择 `joint_forward_vel_controller` 或 `revo2_pid_controller`。这属于启动编排，不是算法中的运动轨迹。[S10]

---

## 3. 全链路统一的数据约定

### 3.1 Revo2 的 6 维关节顺序

Python 共享契约、C++ 控制器配置与驱动 SDK 映射使用如下顺序：

| 数组下标 | 关节后缀 | 语义 | 允许范围 rad | 约等于 |
|---|---|---|---|---|
| 0 | `thumb_proximal_joint` | 拇指屈曲，算法称 MCP | `[0, 1.0472]` | 0–60° |
| 1 | `thumb_metacarpal_joint` | 拇指基部侧摆，算法称 CMP | `[0, 1.5184]` | 0–87° |
| 2 | `index_proximal_joint` | 食指屈曲 | `[0, 1.4661]` | 0–84° |
| 3 | `middle_proximal_joint` | 中指屈曲 | `[0, 1.4661]` | 0–84° |
| 4 | `ring_proximal_joint` | 无名指屈曲 | `[0, 1.4661]` | 0–84° |
| 5 | `pinky_proximal_joint` | 小指屈曲 | `[0, 1.4661]` | 0–84° |

左右手通过 `left_` / `right_` 前缀区分。例如右手的第 0 项是 `right_thumb_proximal_joint`。**模型内部关节排列不一定与这个数组顺序相同，不能直接取 MuJoCo `qpos[:6]` 当作控制输出。**[S1][S2][S6][S14]

### 3.2 手套输入顺序

重定向算法的 `finger_tip_pos` 固定为：

```text
[thumb_tip, index_tip, middle_tip, ring_tip, pinky_tip]
```

每项是三维位置。拇指额外传入 `thumb_pip_pos` 与 `thumb_dip_pos`；它们是代码接口命名，不应机械地解释成人体解剖中拇指具有与四指完全相同的 PIP/DIP 结构。[S1][S7]

### 3.3 单位与约定

| 数据 | 约定 |
|---|---|
| MANUS/算法关键点 | m |
| MANUS ergonomics、Hex 适配后的 ergonomics | 算法按 degree 使用 |
| Wuji 关节角输入 | rad，由适配器转为 degree 兼容键 |
| Revo2 目标与反馈 | rad |
| Revo2 速度命令 | rad/s |
| 拇指配置 `*_offset_deg` | degree，最终通过 `np.deg2rad` 加到关节角 |
| SDK 写入速度 | 驱动按协议配置换算、限幅、四舍五入成 `int16_t` |

正的主动关节目标表示往屈曲/正向活动范围运动；四指负速度在控制器里被当作伸展方向，可额外放大。实际方向仍必须与当前硬件反馈/固件模式一致。[S1][S4][S5][S6][S7][S9]

### 3.4 模型关节与主动电机不是同一回事

本包左右 URDF 中，拇指 distal 关节以 `1.0 × proximal` 从动；四指的 distal 关节以 `1.155 × proximal` 从动。因此模型可以展示多个指节的弯曲，但最终只下发六个主动关节，不把模型中的每个关节都作为一个电机。[S18]

拇指 MuJoCo IK 显式维护其 distal 耦合；Dex 配置保留 URDF mimic；关节 viewer 也设置从动关系以显示完整姿态。这是三个不同使用位置，不要把模型关节总数当成硬件命令维数。[S1][S20][S28]

---

## 4. 手套输入：MANUS、Hex、Wuji

### 4.1 MANUS 输入

#### 4.1.1 SDK 到 ROS

`ManusDataPublisher` 的主要流程：

1. 初始化 MANUS SDK，当前连接方式默认 integrated。
2. 注册 Raw Skeleton、Raw Device Data、Ergonomics 等回调。
3. 初始化 SDK 坐标系统；代码中的 `m_WorldSpace=true`，手运动模式设为 `HandMotion_None`，用于保持 raw skeleton 的腕旋转静态。
4. SDK 回调把最新数据放入按 glove ID 索引的缓存。
5. 60 Hz 的 `PublishCallback()` 读取各缓存快照，构造每只手的 `ManusGlove`。
6. 发现设备时创建 `manus_glove_0`、`manus_glove_1` 等话题；数字是创建顺序，不是左右手身份。
7. 由消息的 `side` 表示左右手。[S8]

`ManusGlove.msg` 包含 `raw_nodes`、`ergonomics`、原始 sensor pose 等，但**没有 `Header` 或源时间戳字段**。重定向主线用的是骨架位置与 ergonomics，不是从原始 IMU/EMF 数据自行重建骨架。[S8][S15]

#### 4.1.2 关键点提取

`ManusRevo2Node` 同时订阅 `/manus_glove_0` 和 `/manus_glove_1`，根据 `msg.side` 分流。单手模式在 `side` 不可用时有单手兜底。[S2]

| 信息 | MANUS 节点 ID |
|---|---|
| 五个指尖 | `[4, 9, 14, 19, 24]` |
| 拇指 DIP 参数点 | `3` |
| 拇指 PIP 参数点 | `2` |

当前函数没有用 `parent_node_id`、`joint_type`、`chain_type` 动态识别指尖，而是按上述 ID 选择。[S2]

#### 4.1.3 坐标与偏移

`get_offset_position()` 理论上先进行局部传感器偏移补偿：

```math
p_{offset} = p_{pose} + R(quaternion)\frac{d_{mm}}{1000}
```

随后 `_update_finger_tip_pos()` 做固定轴变换：

```math
p_{retarget}=T p_{offset},\quad
T=\begin{bmatrix}0&-1&0\\-1&0&0\\0&0&1\end{bmatrix}
```

即：

```python
p_retarget = [-y, -x, z]
```

当前所有 `axis_offset_mm` 和额外拇指平移都是零，所以**当前没有实际的非零传感器偏移补偿**。但函数仍会计算四元数旋转矩阵。[S2]

`T` 的行列式为 −1，是轴交换加符号翻转的坐标约定变换，不是纯刚体旋转。算法侧后续还有 1.13 倍缩放，不能在输入层忽略它。[S1][S2]

#### 4.1.4 输入缓存的实际行为

- 收到至少一个非零有效指尖即可把对应 `data_ready` 置为 true，并非要求每帧五指全部齐全。
- 某帧缺失的指尖会保留之前的缓存值；缺失的拇指 PIP/DIP 也不会自动清空旧值。
- `data_ready` 一旦成立，没有基于“手套源帧超时”的自动清除逻辑。
- 100 Hz retarget 定时器会持续读取缓存，即使 MANUS 新数据已经停止。[S2]

这直接影响控制器超时保护的含义：**持续重发旧输入生成的新目标消息，会让下游的“目标接收超时”无法代表“手套已经掉线”。**详见第 13 节。

### 4.2 Hex 输入

#### 4.2.1 输入与适配

`HexGloveUdpNode` 向默认 `127.0.0.1:9011`（angles）和 `:9013`（positions）发送 `CONNECT`，读取 UDP JSON。每个 socket 非阻塞，轮询周期 1 ms。[S9]

- angles 帧更新最新角度缓存。
- positions 帧更新位置缓存，并触发发布兼容 `ManusGlove`。
- 发布时使用“本次 positions + 最新 angles”，**没有严格的源时间同步或 angles 新鲜度校验**。
- 骨架键通过 `HEX_TO_MANUS_NODE_SPECS` 转成 MANUS 25 节点编号；例如 `hc_Thumb4_R → 4`，`hc_Index4_R → 9`。
- 缺失的骨架键直接跳过，不补齐整帧。[S9]

独立 Hex 驱动默认适配话题为 `/hex_glove_0`、`/hex_glove_1`；组合 `hex_real_hand_pipeline_launch.py` 默认把它们配置为 `/manus_glove_0`、`/manus_glove_1`，同时关闭真正的 MANUS publisher，从而直接复用 `ManusRevo2Node`。[S9][S11]

#### 4.2.2 Hex 的两次坐标变换

Hex 输入先乘 `position_scale`，默认 `0.01`；这是代码采用的单位缩放，接入不同源配置时必须自行确认是否相当于 cm → m。[S9]

若 `revo2_coordinate_transform=true`，适配器先做：

```python
p_adapter = [-y, -x, z] * position_scale
```

随后 MANUS 重定向节点再次做相同的 `T` 变换。因为 `T²=I`，**在未启用拇指额外标定时，两次变换相互抵消**：

```math
p_{retarget}=T(T(s p_{hex}))=s p_{hex}
```

这不是“重复变换一定出错”，而是当前组合的数据约定。若改变一侧的参数或绕过 MANUS 解析，必须重新核对净变换。[S2][S9]

Hex 适配的 pose 四元数设为单位四元数。可选拇指位置标定只作用于节点 `{2,3,4}`：

```math
p_{cal}=D M p_{adapter}+b
```

其中 `M` 是 3×3 参数矩阵，`D` 是逐轴缩放。完整组合是 `T(D M T(s p_hex)+b)`，不再简单抵消。[S9]

#### 4.2.3 Hex 角度键

| Hex 数组，每项按五指顺序 | 适配后的键 |
|---|---|
| `pitch` | `FingerMCPStretch` |
| `two_pitch` | `FingerPIPStretch` |
| `end_pitch` | `FingerDIPStretch` |
| `side` | 拇指 `ThumbMCPSpread`；其余为 `FingerSpread` |

数值计算为：

```math
\theta_{ergo}=(\theta_{hex}-\theta_{zero})\cdot angle\_scale\cdot sign
```

`zero_angles_on_first_frame` 默认 false；屈曲/侧摆方向符号按左右手分别配置。代码不自动做 rad → degree，因此源角度必须通过 `angle_scale` 配成算法所需的 degree。主算法 `revo3_thumb` 的四指映射只用 Stretch，不用这些侧摆键。[S1][S9]

### 4.3 Wuji 原生输入

Wuji 不是伪造 `ManusGlove` 的桥接，而是：

```text
TrackedPoseArray + HandJointAngles
  → WujiInputAdapter
  → RetargetSample
  → 同一个 revo3_thumb.retarget_side()
```

它复用算法参数与 Revo2 输出契约，但独立处理输入完整性、时间同步和硬件发布门控。[S7]

#### 4.3.1 骨架契约：21 个命名点

- 1 个腕点 `wrist`。
- 拇指：`cmc, mcp, ip, tip`。
- 其余四指：`mcp, pip, dip, tip`。
- 接受代码列出的 SDK 名称别名，例如 `index_finger_mcp → index_mcp`；依名字重排，不依数组索引。
- 右手骨架 `frame_id` 必须为 `r_wrist`；左手为 `l_wrist`。[S7]

校验包括：恰好 21 点、名字无未知/重复、位置有限、confidence 达到配置阈值、所有点距腕不超过默认 0.5 m、每段骨非零、掌部几何不退化。这里 `min_confidence=0.0` 只是当前参数，不意味着已经确认 SDK confidence 的统一有效范围。[S7]

#### 4.3.2 腕相对坐标对齐

```math
p_{aligned}=s R(p_{sdk}-p_{wrist})+b
```

默认：

```math
R_{right}=\begin{bmatrix}0&1&0\\1&0&0\\0&0&-1\end{bmatrix},\quad
R_{left}=\begin{bmatrix}0&-1&0\\-1&0&0\\0&0&-1\end{bmatrix}
```

参数矩阵必须满足 `RᵀR≈I` 且 `det(R)≈1`。输入层先减腕位置，不把手腕的平移当成手指动作；默认 `s=1.0`、`b=0`。**这是初始坐标对齐，不是已经完成个人手套到真机器人之间的几何标定。**后续算法仍会再乘 1.13。[S7]

#### 4.3.3 角度契约

- 右手角度 `frame_id` 为 `r_hand_emf_tx`；左手为 `l_hand_emf_tx`。
- 必须有五个唯一命名的手指。
- 拇指接受 5 个有限角度；四指各接受 4 个有效角度。四指也可使用 5 槽表示，但第 5 槽必须是零 padding。
- 四指选择下标 `(0,2,3)`，即 MCP 屈曲、PIP、DIP；下标 1 的 MCP 外展被省略。
- 对这 12 个角度分别使用符号和零位修正，再做 rad → degree：[S7]

```math
\theta_{ergo,deg}=\operatorname{rad2deg}\left(sign\cdot(\theta_{sdk,rad}-zero_{rad})\right)
```

当前 Wuji 适配器不生成 `ThumbMCPSpread/Stretch` 等拇指 ergonomics，而是将拇指骨架送给主算法：

```text
thumb_mcp → thumb_pip_pos 参数
thumb_ip  → thumb_dip_pos 参数
thumb_tip → finger_tips[0]
```

因此 Wuji 的拇指屈曲主要走骨链夹角分支，不是把 5 个拇指角直接压缩成两个机器人角。[S7]

#### 4.3.4 精确配对、时效与发布门控

`ExactFrameSynchronizer` 默认最多缓存 8 个未完成源帧：

1. skeleton 和 angles 的源时间戳必须完全一致。
2. 同一时间戳的重复消息不会刷新接收时间。
3. 时间戳必须递增；已经消费的旧帧不重放。
4. 较新配对完成时丢弃更旧的未完成缓存。
5. 非法帧被隔离，其另一半随后到达也不能重新进入配对。
6. 每个完整配对至多求解/输出一次。[S7]

节点进一步检查源帧年龄与处理耗时：

| 参数 | 默认值 | 含义 |
|---|---|---|
| `input_timeout` | 0.3 s | 从配对中最早一次接收开始，输入/处理不能超时 |
| `max_source_age` | 0.3 s | 源时间戳不能过旧 |
| `future_tolerance` | 0.05 s | 源时间戳不能明显在未来 |
| `max_solve_ms` | 100 ms | 求解超时则丢弃结果；不是可中断的实时求解器 |

每个目标消息保留源时间戳。预览输出到 `/revo2_<side>/wuji_preview/joint_states`。发送硬件目标需要同时满足：

```text
启动 publish_hardware_targets=true
AND 启动 hardware_confirmed=true
AND 当前输入有效、新鲜
AND 调用 ~/enable(SetBool) 显式使能
```

默认 `WAITING → PREVIEW`；显式使能后是 `ACTIVE`。非法输入进入 `INVALID`，超时进入 `STALE`，均锁存关闭硬件发布；新输入恢复后只回到预览，需要再次手动使能。watchdog 不重发缓存目标。[S7][S12]

**关闭目标发布不是物理急停。**下游速度归零依赖控制器超时机制，固件、通信和急停还需要独立验证。节点禁止运行时修改参数，配置变更必须重启。[S7]

---

## 5. 四指算法：三个屈曲角压缩成一个主动关节

实现：`_four_finger_targets_from_ergonomics()`。[S1]

### 5.1 为什么要压缩

每根人手四指有多个关节，而 Revo2 的每根四指只有一个主动近端关节输出。当前方案不追求三个关节完全一致，而用一个加权屈曲指标代表整根手指的“弯曲程度”。

对 `Index/Middle/Ring/Pinky` 分别计算：

```math
\theta_f=0.50\max(0,\theta_{MCP})
        +0.35\max(0,\theta_{PIP})
        +0.15\max(0,\theta_{DIP})
```

输入按 degree 使用。再归一化并映射到机器人范围：

```math
n_f=clip\left(\frac{\theta_f}{\operatorname{rad2deg}(1.4661)},0,1\right),\quad
q_f=1.4661\,n_f
```

由于分母就是机器人上限的 degree 表示，数值上等价于：

```math
q_f=clip(\operatorname{deg2rad}(\theta_f),0,1.4661)
```

**这不是把 180° 人手活动范围缩放到 84°，而是加权 degree 数值直接转 rad 后截断到机器人限位。**[S1]

### 5.2 对输入的处理

- 负角度被截成 0，表示张开/超伸不再产生负机器人目标。
- MCP/PIP/DIP 的侧摆角不参与。
- 缺失的键按零贡献处理，不会对剩余权重重新归一化。
- 只要四指中的任意一个相关键存在，就返回完整四维结果，并覆盖四指 Dex 结果。因此“有部分角度”不等于“缺失手指自动继续使用 Dex”；缺失手指可能被映射到零。
- 所有相关键都没有时，返回 `None`，主类才保留 Dex 后备或初始化零值。[S1]

### 5.3 一个数值例子

某根四指的角度为 `MCP=0.4 rad, PIP=0.6 rad, DIP=0.3 rad`。若输入先正确转成 degree，则目标为：

```math
q_f=0.50\times0.4+0.35\times0.6+0.15\times0.3=0.455\ rad
```

约 26.1°，未触碰 1.4661 rad 上限。这也是 Wuji 算法集成测试采用的确定性例子。[S16]

---

## 6. 拇指算法：骨链屈曲估计与 MuJoCo IK

实现主体：`Revo3ThumbRetargeter.retarget_side()` 与 `_solve_thumb_ik()`。[S1]

### 6.1 步骤一：建立结果基底

每帧先执行：

```python
if self._dex is not None:
    q_target = self._dex.retarget_side(side, finger_tip_pos)
else:
    q_target = np.zeros(6)
```

随后用四指角度结果覆盖 `q_target[2:6]`，再用拇指算法覆盖前两项。

注意：**当前即使四指 ergonomics 齐全，只要 Dex 后备已经成功初始化，每帧仍会先跑 Dex，而不是完全跳过 Dex 计算。**Wuji 明确传 `use_dex_fallback=False`，避免这个后备初始化和计算。[S1][S7]

### 6.2 步骤二：位置缩放与拇指 reach 修正

对五个指尖做统一缩放：

```math
\tilde p_i=1.13\,p_i
```

常量名虽然叫 `MANUS_SCALE_XZ`，实际 `_build_targets()` 把整根三维向量都乘 1.13，即 X/Y/Z 都缩放。[S1]

再计算四指指尖中心：

```math
c_4=\frac{\tilde p_{index}+\tilde p_{middle}+\tilde p_{ring}+\tilde p_{pinky}}4
```

用 `thumb_ik_position_scale=s_t` 修正拇指 reach：

```math
p_{tip}^{*}=c_4+s_t(\tilde p_{thumb}-c_4)
```

如果有拇指 PIP 参数点，也做：

```math
p_{pip}^{*}=c_4+s_t(1.13\,p_{pip}-c_4)
```

这是**围绕四指指尖中心缩放拇指相对向量**，不是简单绕腕原点缩放。当前 `retarget.yaml` 左右手均设 `s_t=1.00`；直接实例化类的默认值是 1.05。[S1][S17]

源码还留有 `_transform_manus_xyz()` 和 Z 旋转常量，但当前这条 `retarget_side → _build_targets` 主线不调用那个辅助变换函数，不能把它的旋转再算进净坐标链。[S1]

### 6.3 步骤三：拇指目标点 EMA

只对拇指 tip 目标滤波：

```math
\bar p_{tip,k}=w_{prev}\bar p_{tip,k-1}+w_{cur}p_{tip,k}^{*}
```

默认运行配置 `w_prev=0.10, w_cur=0.90`；首帧直接使用当前目标。参数加载时会将二者归一化为和为 1。

**当前 PIP 约束点不经过同样的 EMA；骨链屈曲角也不是从 EMA 后指尖计算。**这意味着拇指 tip 的平滑不等于两个拇指输出角都已同等平滑，后面还要靠关节目标滤波。[S1]

### 6.4 步骤四：有效骨链直接确定拇指屈曲

使用输入层传来的、未进行上述 tip EMA 的三个位置：

```math
u=p_{dip}-p_{pip},\quad v=p_{tip}-p_{dip}
```

```math
\theta_{bend}=\arccos\left(clip\left(\frac{u^Tv}{\|u\|\|v\|},-1,1\right)\right)
```

输入必须都是 `(3,)`，两段骨长度不小于 `1e-6`，角度必须有限。有效时，把 `proximal_fixed_q=θ_bend` 传入 IK，截到模型 proximal 范围。[S1]

因此：

- 同样的屈曲程度、不同的拇指侧摆方向，应尽量保留屈曲角，只让基部侧摆角变化。
- 该估计只得到非负的两段骨夹角，不区分带符号的超伸。
- 它是从骨链得到的启发式机器人屈曲量，不是完整的人体拇指关节辨识。[S1]

### 6.5 步骤五：建立 MuJoCo 运动学模型

每个启用侧加载本包 `brainco_hand/brainco_<side>.urdf`，缓存：

- model/data；
- 各关节 `qpos` 地址和 DOF 地址；
- 关节上下限；
- 拇指目标 body ID；
- 上一帧内部 IK 关节状态 `left_q/right_q`。

模型初始化取零位可行姿态。加载时关闭 contact，调用 `mj_forward` 与 `mj_jac` 做 FK/雅可比，**没有在重定向算法里积分机器人动力学或做接触力控制**。[S1]

#### 特别重要：这里的 “tip” 实际是哪个模型点？

`_thumb_indices()` 把 tip body 选为：

```text
right_thumb_distal_link
left_thumb_distal_Link
```

PIP body 选为 proximal link。IK 使用 `data.xpos[body_id]`，即这些 body 的世界原点，而不是直接使用 URDF 的 `right_thumb_tip/left_thumb_tip` 固定末端 link。

例如右手 URDF 的真正 `right_thumb_tip` 相对 distal link 还存在 `0 0.0265 0` 的固定偏移。因此本文的“tip 位置误差”应理解为**代码选定的模型点误差**，不能直接当作机器人实际指尖误差。[S1][S18]

### 6.6 步骤六：决定 IK 的未知量

| 输入条件 | 固定项 | IK 优化变量 |
|---|---|---|
| 有有效 tip/DIP/PIP 骨链 | `q_proximal=θ_bend` | 仅 `q_metacarpal`，1 个自由度 |
| 骨链无效或缺失 | 无固定 proximal | `q_metacarpal, q_proximal`，2 个自由度 |

每次 FK 前和求解结束后都显式设置：

```math
q_{distal}=q_{proximal}
```

这个 distal 关节是模型中的从动关节，不增加最终控制数组维数。[S1]

### 6.7 步骤七：构建加权位置误差和雅可比

拇指 tip 任务权重固定为 2.0：

```math
e_{tip}=2(p_{tip}^{target}-p_{tip}^{model}),\quad
J_{tip}=2J_{pos,tip}[:,active\_dofs]
```

存在有效 PIP 目标且 `pip_constraint_weight=w_p>0` 时叠加：

```math
e_{pip}=w_p(p_{pip}^{target}-p_{pip}^{model}),\quad
J_{pip}=w_pJ_{pos,pip}[:,active\_dofs]
```

```math
e=\begin{bmatrix}e_{tip}\\e_{pip}\end{bmatrix},\quad
J=\begin{bmatrix}J_{tip}\\J_{pip}\end{bmatrix}
```

当前运行配置 `w_p=0.10`。由于同时缩放误差和雅可比，平方误差意义下权重分别是 `4` 和 `w_p²`，不是把 PIP 任务解释为 tip 的“10% 等权误差”。[S1][S17]

这里优化的是**三维位置**，没有姿态四元数误差、物体接触约束或抓取力目标。

### 6.8 步骤八：阻尼最小二乘更新

```math
\Delta q=J^T(JJ^T+\lambda^2I)^{-1}e,\quad \lambda=0.02
```

```math
q_{active}\leftarrow clip(q_{active}+0.30\Delta q,q_{low},q_{high})
```

- 当加权误差范数 `||e|| < 5e-4` 时提前结束。
- 当前运行 YAML 限制每帧最多 5 次；类默认最多 40 次，参数合并允许范围 1–40。
- 不是每帧从零求解，而是从上一帧内部 `q` warm start。
- 到迭代上限也直接返回最后的关节值，没有发布单独的“已收敛/残差合格”状态。[S1][S17]

从动 distal 关系在 FK 中手动赋值，但雅可比只选 metacarpal/proximal 的列，没有显式把 distal 列按耦合关系加到 proximal 列。当前选点又是 distal body 原点；如果将来改为真正 tip 末端或 site，应该一起复核耦合后的有效雅可比，而不是只改 body 名称。[S1][S18]

### 6.9 步骤九：输出增益、偏移和限位

内部 IK 状态保存后，复制一份用于输出修正：

```math
q_{CMP,out}=clip(a_{CMP}q_{CMP,IK}+\delta_{common}+\delta_{CMP},limits)
```

```math
q_{MCP,out}=clip(a_{MCP}q_{MCP,IK}+\delta_{common}+\delta_{MCP},limits)
```

当前 YAML：

| 参数 | 左右手当前值 |
|---|---|
| `thumb_cmp_scale` | 1.20 |
| `thumb_mcp_scale` | 0.75 |
| `thumb_joint_offset_deg` | 6° |
| `thumb_cmp_offset_deg` | 0° |
| `thumb_mcp_offset_deg` | 0° |

最后按硬件顺序放入：

```python
q_target[0] = q_MCP_out   # proximal，屈曲
q_target[1] = q_CMP_out   # metacarpal，侧摆
```

再按共享 Revo2 限位截断。

**输出增益/偏移不写回下一帧 IK 状态**，否则会在连续帧中重复叠加标定修正。当前测试专门检查了这一点。[S1][S16][S17]

---

## 7. 可选算法与兼容分支

### 7.1 Dex 指尖向量重定向

`DexRetargeter` 是外部 `dex_retargeting` 包的封装，仓库自身并没有实现其优化器内部损失、求解器等逻辑。[S19]

当前 `brainco.yml` 对左右手配置的实际 `type` 是 `vector`：

```text
目标原点 link：每个指尖都对应 base_link
目标 task link：五个机器人 fingertip link
human indices：origin=[0,0,0,0,0], task=[4,9,14,19,24]
scaling_factor：0.80
low_pass_alpha：0.9
ignore_mimic_joint：False
```

输入先放入一个 `(25,3)` 数组，未写入位置保持零；计算：

```math
v_i^{human}=p_{task_i}-p_{origin_i}
```

把这些参考向量交给外部 `retarget()`，然后按关节名字重排到 Revo2 6 维顺序并限位。

概念上这是“让机器人 base-to-tip 向量尽量匹配缩放的人手参考向量”的优化。**具体损失、正则和滤波内部实现取决于实际安装的外部库版本，不能仅凭本仓库写成确定的公式。**[S19][S20]

注册名字 `dex`、`dex_vector`、`dex_position`、`dex_dexpilot` 都构造同一封装；实际算法类型依赖 YAML `type`。只改注册名字而不改 YAML，不会自动把 vector 改成 DexPilot。[S19]

### 7.2 `joint_thumb`：拇指也按关节语义映射

该算法保留四指加权映射，拇指则使用 ergonomics，不在 `retarget_process()` 的拇指输出阶段运行上述自由 IK。[S21]

基部侧摆归一化：

```math
n_{meta}=clip\left(sign\frac{ThumbMCPSpread-zero_{meta}}{|range_{meta}|},0,1\right)
```

默认 `sign=1`、零位 0°、range 45°。

屈曲指标：

```math
\theta_{prox}=0.45\max(0,ThumbMCPStretch)
             +0.35\max(0,ThumbPIPStretch)
             +0.20\max(0,ThumbDIPStretch)
```

```math
n_{prox}=clip\left(\frac{\theta_{prox}-zero_{prox}}{|range_{prox}|},0,1\right)
```

默认 range 80°。分别映射到 proximal/metacarpal 关节区间，再施加与主算法同名的 scale/offset 和限位。权重加载时会归一化。[S21]

边界：

- 缺少全部拇指 ergonomics 时保留 Dex 或零基底，并不会自动转回本节之外的拇指 IK。
- 它继承主类初始化，仍存在 MuJoCo 模型初始化依赖，不能简单说成“完全不需要 MuJoCo”。
- 当前 Wuji 原生节点只允许 `algorithm: revo3_thumb`，不是 `joint_thumb` 接口。[S7][S21]

### 7.3 旧拇指相似度修补

旧 Dex 单体模式使用标定的拇指姿态计算相似度：

```math
RAD=\frac1N\sum_i\frac{|a_i-b_i|}{(|a_i|+|b_i|)/2}
```

零分母项不累加，整体截到不大于 1；再用相关系数 `CC`：

```math
sim=0.3\frac{CC+1}{2}+0.7(1-RAD)
```

当外旋模板相似度超过 0.8，用系数：

```math
c=\frac{1-sim}{1-0.8}
```

将拇指屈曲向零混合，基部侧摆向上限混合。`revo3_thumb` 与 `joint_thumb` 在 `control_callback()` 中跳过此覆盖；target-only 发布主线也不经过这个旧控制回调。因此它不是当前混合算法的普遍后处理。[S2]

### 7.4 五次多项式轨迹

旧单体节点保留：

```math
q(s)=c_0+c_1s+c_2s^2+c_3s^3+c_4s^4+c_5s^5,\quad s=(t-t_0)/T
```

根据起终点位置、速度、加速度求系数。但当前代码将 `direct_follow=True`，直接跟随滤波目标，不经过五次轨迹段。拆分 target-only 主线也不调用旧控制轨迹逻辑。[S2]

`revo2_retarget.py` 则只是 `DexRetargeter` 的兼容 shim，不是当前算法的主要实现文件。[S22]

---

## 8. 标定：手套标定与重定向标定

### 8.1 两种标定不能混为一谈

| 类型 | 所在层 | 保存/输入 | 作用 |
|---|---|---|---|
| MANUS 手套标定 | `manus_ros2` / 官方 SDK | `.mcal` | 改善 SDK 生成的人手骨架和角度 |
| 拇指重定向标定 | `ManusRevo2Node` / retargeter | JSON 参数、四姿态观测 | 拟合机器人映射 scale/offset、reach 和平滑参数 |
| Wuji 手套模型标定 | 外部 Wuji SDK/驱动 | 本仓库未实现 | 本节点要求接入端已经给出可用骨架与角度 |
| Hex 初帧零角/拇指空间矩阵 | Hex 适配器 | 启动参数、初帧缓存 | 输入端角度零位和空间修正 |

**`skip_calibration` 并不等于“手套 SDK 不需要标定”。**它只管理重定向节点自己的标定流程。[S2][S8][S9]

### 8.2 当前默认不执行、不读取拇指重定向文件

`retarget.yaml`：

```yaml
skip_calibration: true
use_default_revo3_calibration: true
```

含义是：跳过交互式采集，也跳过已有 JSON，使用类默认参数，再叠加 YAML 的左右手拇指参数。[S2][S17]

若 `skip_calibration=true` 且 `use_default_revo3_calibration=false`，则尝试加载 JSON；默认路径：

```text
~/.manus_revo2/thumb_calibration_<hand_mode>.json
```

加载检查 schema、手侧、协议 `standard4_v1`、必要参数等。若不 skip，则启动线程进行采样，标定数据保存成功后才开放正常目标/控制输出。[S2]

### 8.3 四姿态采样

每只启用手依次：`open → rotate → pinch → flex`，即张开、拇指外旋、拇食捏合、拇指内收屈曲。[S2]

- 每姿态倒计时 3 s。
- 采样 1.2 s，每 0.02 s 读取一次缓存。
- 至少 3 个包含 PIP 点的样本。
- 逐坐标取中位数作为姿态位置。
- 逐坐标方差均值作为 tip/PIP noise。[S2]

这仍是对缓存采样，代码没有证明每个样本都来自新 SDK 源帧。

### 8.4 参数拟合

1. **PIP 权重由噪声决定：**

   ```math
   w_p=clip(0.25-250\sqrt{mean\_pip\_variance},0.05,0.25)
   ```

2. **搜索 reach scale：**对 `[0.85,1.30]` 中 46 个值进行四姿态 IK，选择平均 tip 模型点位置误差最小者。

3. **把 IK 角归一化到模型区间：**

   ```math
   n=clip\left(\frac{q-q_{low}}{q_{high}-q_{low}},0,1\right)
   ```

4. **拟合四姿态经验锚点：**

   | 姿态 | MCP 归一化目标 | CMP 归一化目标 |
   |---|---|---|
   | open | 0.12 | 0.25 |
   | rotate | 0.18 | 0.88 |
   | pinch | 0.72 | 0.72 |
   | flex | 0.90 | 0.35 |

   对 MCP/CMP 各拟合：

   ```math
   n'=clip(an+b,0,1)
   ```

   ```math
   L=mean((n'-n_{anchor})^2)+0.1[(a-1)^2+b^2]
   ```

   `a∈[0.5,1.6]`，111 个网格点；`b∈[-0.35,0.35]`，141 个网格点。

5. **转换成运行时 scale/offset：**

   ```math
   q'=aq+[(1-a)q_{low}+b(q_{high}-q_{low})]
   ```

   因运行时还会加 common 6° offset，专用 offset 在转换时扣除该 common 值，避免重复叠加。

6. **根据 tip 噪声设置 EMA：**

   ```math
   w_{cur}=clip(0.95-200\sqrt{mean\_tip\_variance},0.75,0.95),\quad w_{prev}=1-w_{cur}
   ```

7. 保存拟合 RMSE、采样噪声和搜索位置误差。[S1]

### 8.5 标定的真实边界

- 锚点是程序给定的经验归一化角，不是采集 Revo2 真机反馈后拟合出来的严格标定。
- `fit_rmse` 是归一化关节映射拟合误差，不是米或 degree；搜索位置误差才是模型点距离。
- 标定 `_simulate_pose_sequence()` 不传 `proximal_fixed_q`，用双变量 IK；实时运行有有效骨链时用固定 proximal 的单变量 IK。两阶段并非完全相同的求解模型。
- 标定本身不验证真实触点、抓取成功率或电机跟踪误差。[S1][S2]

---

## 9. 目标输出、滤波和配置生效关系

### 9.1 target-only 输出

默认拆分/C++ 组合中，`retarget_callback()` 每 10 ms 计算目标，调用 `_publish_target_joint_state()`：[S2][S3]

```text
/revo2_left/revo2_pid_controller/target_joint_states
/revo2_right/revo2_pid_controller/target_joint_states
```

消息：

```text
name     = 带左右前缀的六个完整关节名
position = 六个目标角 rad
stamp    = 当前 ROS 时间（MANUS 路线）
```

Wuji 发布到同一硬件目标接口时保留其源时间戳，不使用缓存重发。[S2][S7]

### 9.2 关节目标自适应 EMA

先截到共享限位，再逐关节选择滤波系数：

```math
\alpha_j=\begin{cases}
\alpha_{fast}, & |q_{raw,j}-\bar q_{prev,j}|\ge threshold\\
\alpha_{normal}, & otherwise
\end{cases}
```

```math
\bar q_j=(1-\alpha_j)\bar q_{prev,j}+\alpha_j q_{raw,j}
```

首帧直接赋值。重定向输出侧当前值：`alpha=0.45`、`fast_alpha=0.90`、`threshold=0.095993109 rad≈5.5°`。[S2][S7][S17]

### 9.3 不止一层滤波

| 位置 | 被滤波的量 | 当前配置 |
|---|---|---|
| 拇指 IK 前 | 拇指 tip 三维目标 | 前 0.1、当前 0.9 |
| 重定向输出 | 六个关节目标 | 0.45 / 0.90，阈值约 5.5° |
| Python 控制器 | 收到的六关节目标 | 0.45 / 0.90，阈值约 5.5° |
| C++ 控制器 | 收到的六关节目标 | 0.75 / 1.00，阈值 0.04 rad |
| C++ 前馈 | 差分得到的目标速度 | alpha 0.4 |
| Dex 内部 | 后备算法输出 | 配置 low-pass alpha 0.9；内部细节在外部库 |

因此默认拆分式链路有“重定向目标滤波 + 控制器目标滤波”两层关节平滑。调整一个 YAML 不会自动修改另一个后端。相同 alpha 在 20 Hz 与 100 Hz 下也有不同的时间效果。[S1][S2][S4][S5][S14][S17][S20][S23]

### 9.4 配置与优先级

| 文件/参数 | 主要控制什么 |
|---|---|
| `brainco_hand/brainco.yml` | 默认算法名字、Dex `type`、URDF 路径、Dex 向量任务 |
| `config/retarget.yaml` | 默认主算法、是否跳过标定、左右手拇指修正、输出滤波；旧单体控制参数 |
| `config/teleop_controller.yaml` | Python 拆分控制器 PD、超时、滤波、反馈修正 |
| driver `config/revo2_controllers.yaml` | C++ 控制器 PD/前馈/滤波、控制器注册、关节顺序 |
| driver `config/protocol_<protocol>_<side>.yaml` | 通信、单位模式、ROS↔设备换算、设备限幅 |
| `config/wuji_retarget.yaml` | Wuji 输入校验、同步、对齐、预览/硬件门控 |
| launch `update_rate` | controller manager 周期，不是重定向 100 Hz 参数 |

MANUS 的命令行显式值优先于 `control_config` 对应值；运行配置选出的 `algorithm` 又优先于模型配置默认算法。拇指运行参数通常是“类默认 → 可选标定文件 → YAML/命令行提供的侧参数覆盖”。[S2]

Wuji 读取 `runtime_config` 中的 `revo3_thumb` 和 `target_filter`，并允许启动 ROS 参数给出其输出滤波值；它不加载 MANUS 节点的交互式 JSON 标定流程。[S7]

---

## 10. 速度闭环：Python 后端与 C++ 后端

两者都用目标位置误差生成速度。**类名虽叫 PID，但当前 C++ 代码没有积分项；默认 `Kd=0`，主要是 P 控制加限速/前馈/制动。**[S4][S5][S14][S23]

### 10.1 反馈位置

先按关节名字重排。Python 支持完整带侧前缀名字、后缀名字；无名字且至少 6 个 position 时按约定顺序取前六个。[S4]

反馈修正：

```math
q_{actual,j}=scale_j q_{raw,j}+offset_j
```

默认各 scale=1、offset=0。[S4][S5][S14]

- Python 来自 `/revo2_<side>/revo2_joint_state/joint_states`，记录接收时间。
- C++ 直接从 hardware state interfaces 取值，不通过反馈 JointState 话题；虽然声明了 velocity 状态接口，当前 PD 导数仍由位置误差差分获得，不是直接取实测速度。[S4][S5]

### 10.2 基础 PD

```math
e_k=\bar q_{target,k}-q_{actual,k}
```

```math
\dot e_{raw,k}=\frac{e_k-e_{k-1}}{\Delta t}
```

```math
\dot e_{f,k}=(1-\beta)\dot e_{f,k-1}+\beta\dot e_{raw,k}
```

```math
v_{PD,k}=K_p e_k+K_d\dot e_{f,k}
```

当前 `β=0.25`。Python 首次 PD 使用 `dt=0.1`，之后用本地两次计算时间差且至少 1 ms；C++ 优先使用 controller manager 的 `period`。[S4][S5]

拇指两项的 PD 结果乘 `thumb_velocity_kp_scale=2.4`；无名指乘 `ring_velocity_kp_scale=1.5`。尽管参数名叫 kp_scale，代码实际缩放整个 `Kp*e+Kd*de`。[S4][S5]

### 10.3 死区

| 关节 | 当前死区 rad | 约等于 |
|---|---|---|
| 拇指下标 0、1 | 0.020943951 | 1.2° |
| 无名指下标 4 | 0.020943951 | 1.2° |
| 其余 | 0.013962634 | 0.8° |

若 `|e_j|≤deadband_j`，先把 PD 分量置零。[S4][S5][S14][S23]

### 10.4 C++ 独有：目标速度前馈

C++ 从**控制器自身滤波目标**的变化计算目标速度：

```math
\dot q_{raw,k}=\frac{\bar q_{target,k}-\bar q_{target,k-1}}{\Delta t}
```

```math
\dot q_{f,k}=(1-\alpha_{ff})\dot q_{f,k-1}+\alpha_{ff}\dot q_{raw,k}
```

```math
v_{ff}=clip(gain_{ff}\dot q_f,-max_{ff},max_{ff})
```

当前 `gain=0.4`、`alpha=0.4`、`max=1.0 rad/s`。首帧目标速度设零。[S5][S14]

顺序是：

```text
PD → 拇指/无名指比例 → PD 死区 → 加前馈
```

因此四指在位置误差落入死区时，仍可能因前馈继续运动，不能把死区解释成整个 C++ 输出必然为零。后续拇指制动和最终零速处理仍会继续作用。[S5]

Python 拆分/旧单体速度环没有这个目标速度前馈。[S2][S4]

### 10.5 四指伸展增强、总限速、最小速度与拇指制动

1. 下标 `2,3,4,5` 的速度若为负，乘 `four_finger_extension_velocity_scale=1.5`。
2. 截到 `[-velocity_max,+velocity_max]`。
3. 可配置拇指/无名指最小速度，用于死区外小输出补偿；当前两者都为 0，功能不生效。
4. 拇指误差小于制动区域时，再限制：

   ```math
   |v_{thumb}|\le \min(v_{brake,max},v_{max})\frac{|e|}{e_{brake,zone}}
   ```

   当前 `e_brake,zone=0.209439510 rad≈12°`，`v_brake,max=0.628318531 rad/s≈36°/s`。

例如拇指误差 6° 时，制动上限约 18°/s；误差越小，可用速度越小。[S4][S5][S14][S23]

### 10.6 速度跳变限制

先检查目标接近零或与当前命令反向：

```python
if zero_target or reversing:
    command_velocity = 0
```

再更新：

```math
v_{cmd,k}=v_{cmd,k-1}+clip(v_{target,k}-v_{cmd,k-1},-S,+S)
```

当前 `S=velocity_slew_rate=1.0`。

**这里没有乘 `dt`：它是每次 update 的最大速度增量，单位应按“rad/s 每周期”理解，不是严格的 rad/s² 加速度。**换控制频率后其时间效果改变。归零/反向先清零，也意味着不是始终平滑减速过零。[S4][S5]

### 10.7 两种后端当前配置对比

| 项目 | Python 拆分 | C++ ros2_control |
|---|---|---|
| 基础 `Kp` | 2.4 | 3.6 |
| `Kd` | 0 | 0 |
| 拇指有效 P 比例 | 2.4×2.4=5.76 | 3.6×2.4=8.64 |
| 无名指有效 P 比例 | 2.4×1.5=3.6 | 3.6×1.5=5.4 |
| 目标滤波 normal/fast | 0.45 / 0.90 | 0.75 / 1.00 |
| fast threshold | 0.095993109 rad | 0.04 rad |
| 目标速度前馈 | 无 | gain 0.4 / alpha 0.4 / max 1.0 |
| 总速度上限 | 2.094395102 rad/s，约 120°/s | 2.25 rad/s，约 128.9°/s |
| 目标接收超时 | 0.3 s | 0.3 s |
| 反馈超时 | JointState 接收 0.3 s | 本控制器没有独立反馈年龄检查，依赖硬件 read/框架状态 |
| 默认真机组合中的计算频率 | Python 100 Hz，硬件 20 Hz | 随硬件 manager 20 Hz |
| 输出通道 | `Float64MultiArray` → forward controller | 直接写 hardware velocity interfaces |

上述“有效 P 比例”是限速、死区、制动和前馈前的比例，不能当作最终速度保证。[S4][S5][S10][S14][S23]

### 10.8 超时与退出

- Python 尚未收到目标/反馈时暂不发命令；收到过以后若目标或反馈超时，把目标速度设零并按归零逻辑发布零速。
- C++ 尚无目标或目标超时，直接 `zero_commands()`；激活/停用也归零。
- 两者目标新鲜度都按**消息接收时间**判断，当前不使用 `JointState.header.stamp` 检查源帧年龄。
- C++ 硬件 `read()` 无数据返回错误，但控制器自身不维护“最后一次有效硬件反馈时间戳”。[S4][S5][S6]

Python 拆分控制器的 `main()` 在退出时销毁节点，没有显式发布最终零速度命令。下游 forward controller 与固件在控制进程退出后的停止行为需要单独验证，**不能把关闭 Python 进程当作已证明的停车操作**。[S4]

这些不是完整的硬件通信 watchdog 或物理急停方案。

---

## 11. Revo2 驱动：速度如何真正到达硬件

### 11.1 ros2_control 读—算—写

```text
BraincoHandHardware.read()
    ↓ SDK 原始 motor status 转 ROS 单位
controller.update()
    ↓ 写六个 velocity command interfaces
BraincoHandHardware.write()
    ↓ ROS 单位转换为 SDK 数值
BraincoHandApi → ModbusSession / CanfdSession → SessionBase
    ↓ stark_set_finger_speeds(...)
Revo2 固件
```

Python 后端则先将消息交给 `joint_forward_vel_controller`，由它把六个数组值转交相同的硬件 velocity interfaces。[S4][S5][S6][S14][S24]

驱动通过关节后缀映射 SDK motor 下标，初始化时检查重复和越界；即使硬件声明顺序变化，也会按名字把实际值放回对应的 SDK motor 槽。[S6]

### 11.2 先区分两种“速度”模式

驱动根据激活的 command interfaces 选择控制模式：

| 激活接口 | 模式 | SDK 调用 | 速度字段语义 |
|---|---|---|---|
| 只有 velocity | `kSpeedBased` | `set_finger_speeds` | 有符号设备速度，来自 rad/s 换算 |
| position + velocity | `kPOSVelocityBased` | `set_finger_positions_and_velocities` | 目标位置 + 正速度百分比 |
| 只有 position | 当前也选 `kPOSVelocityBased` | 同上 | 缺省百分比 |
| position + duration | `kPOSDurationBased` | `set_finger_positions_and_durations` | 目标位置 + 时长 |
| current / pwm | 电流/PWM 分支 | 对应 SDK 接口 | 非当前主遥操作速度环 |

**当前主线的 PID/forward velocity controller 只声明 velocity command，因此最终进入纯 `kSpeedBased`。**不能因为硬件配置里字符串 `control_mode=velocity` 就断言最终一定是纯速度；启动后的接口切换才决定实际分支。[S5][S6]

旧单体 `pd_position_speed` 试图同时发布位置和正速度百分比，它与纯 `rad/s` 控制语义不同，也不是默认的拆分速度环。其控制器组合、停止语义需要单独核对，不能直接套用本节纯速度链结论。[S2][S6]

### 11.3 纯速度写入公式

对每个 ROS 关节：

```math
v_{device}=round\left(clip(v_{ROS}\cdot velocity\_command\_scale,
velocity\_device\_min,velocity\_device\_max)\right)
```

写入 `int16_t`，正负号保留。硬件层没有再执行一遍 Python/C++ 的位置 PD。[S6]

当前**右手 Modbus** 配置：

```text
finger_unit_mode = physical
physical_velocity_command_scale = 57.29577951308232
physical_velocity_state_scale   = 0.017453292519943295
physical_velocity_device_min/max = -130 / +130
```

即源码配置按 degree/s 设备速度来换算：

```math
v_{device}\approx round(v_{rad/s}\cdot180/\pi)
```

`1 rad/s → 约57`；Python 最大约 120°/s，C++ 最大约 128.9°/s，随后还受设备 ±130 限幅。[S25]

当前**左手 Modbus，以及左右手 CANFD** 配置则默认 `finger_unit_mode=normalized`，采用基础换算：

```text
velocity_command_scale = 572.9577951308232
velocity_state_scale   = 0.0017453292519943296
velocity_device_min/max = -1000 / +1000
```

这些 normalized 配置的设备数值在 `|v|≈1.7453 rad/s` 就到 1000 上限，因此即使上层允许 2.25 rad/s，也可能提前被硬件层截断。**不能把右手 Modbus physical 的速度单位照搬到左手 Modbus 或 CANFD normalized 配置。**[S25][S26]

以上是本仓库配置和换算逻辑，是否与某台设备/固件的实际单位完全一致，仍需通过反馈实测确认。

### 11.4 反馈读回

`read()` 通过 `api_.get_motor_status()` 获取设备数组，按 SDK motor 下标映射：

```math
q_{ROS}=position_{device}\cdot position\_state\_scale
```

```math
v_{ROS}=speed_{device}\cdot velocity\_state\_scale
```

此外读取电流与电机状态用于诊断，触觉按配置节流读取，发布到 state interfaces / dynamic joint states。[S6]

当前基础位置换算仍为：

```text
position_command_scale = 572.9577951308232
position_state_scale   = 0.0017453292519943296
position_device_min/max = 0 / 1000
```

**右手 Modbus physical 配置只启用了速度 physical override；位置 physical override 仍是注释。**所以不能宣称“physical 模式下所有位置和速度已经统一按 degree 换算”。这是源码中明确保留的待真机校准边界。[S25]

### 11.5 SDK 与通信边界

`BraincoHandApi` 选择 Modbus/CANFD 会话；共同 `SessionBase` 封装：

```cpp
stark_get_motor_status(handler_, slave_id);
stark_set_finger_speeds(handler_, slave_id, speeds, finger_count);
```

当前驱动最大按 6 个 motor 下发；代码没有在 `SessionBase::set_finger_speeds()` 中额外交换拇指下标。[S24]

单位模式设置后会读回确认，最多尝试 8 次，每次等待 50 ms。Modbus 当前配置端口别名为 `/dev/revo2_hand_left/right`，baudrate 460800；slave ID 左 126、右 127。[S24][S25]

SDK 下载脚本固定版本 `v1.5.1`。这只是当前仓库脚本使用的版本，本文不称其为最新版本。[S27]

`stark_set_finger_speeds()` 在本层是 SDK void 调用；wrapper 的 `true` 主要表示参数/handler 允许调用，不是“电机已经成功到位”的证明。SDK 协议包细节与固件内部控制环不在本源码中，不能继续虚构内部 PID 或报文寄存器布局。[S24]

### 11.6 目前不是力控遥操作

- 主速度环不使用电流、触觉法向力、剪切力作控制误差。
- MANUS 有振动命令接口，但没有发现当前这条主线把 Revo2 触觉回传成手套力/振动闭环。
- MuJoCo contact 在重定向模型中关闭。

因此当前架构是**位置映射 + 位置误差驱动的速度跟踪**，不是接触力匹配、阻抗控制或双向力反馈遥操作。[S1][S4][S5][S6][S8]

---

## 12. 端到端伪代码与数值例子

### 12.1 输入与混合重定向

```python
# MANUS/Hex 路线由 100 Hz 定时器读取缓存；
# Wuji 路线只在新 skeleton/angles 精确配对后执行。
sample = adapt_glove_input(source)

q_target = dex_fallback(sample.finger_tips) if dex_available else zeros(6)

four = weighted_four_finger_angles(sample.ergonomics)
if four is not None:
    q_target[2:6] = four

scaled_tips = 1.13 * sample.finger_tips
center4 = mean(scaled_tips[1:5])
tip_target = center4 + reach_scale * (scaled_tips[0] - center4)
pip_target = center4 + reach_scale * (1.13 * sample.thumb_pip - center4)
filtered_tip = ema(previous_tip, tip_target)

fixed_prox = angle_between(
    sample.thumb_dip - sample.thumb_pip,
    sample.finger_tips[0] - sample.thumb_dip,
) if chain_valid else None

q_ik = previous_internal_ik_q.copy()
for iteration in range(max_iterations):
    if fixed_prox is not None:
        q_ik.prox = clip(fixed_prox, prox_limits)
        active_dofs = [meta_dof]
    else:
        active_dofs = [meta_dof, prox_dof]
    q_ik.distal = q_ik.prox
    fk = mujoco_forward(q_ik)
    error, jacobian = weighted_body_point_tasks(fk, filtered_tip, pip_target)
    if norm(error) < 5e-4:
        break
    dq = J.T @ solve(J @ J.T + 0.02**2 * I, error)
    q_ik.active = clip(q_ik.active + 0.30 * dq, limits)

previous_internal_ik_q = q_ik  # 保存未经输出修正的 IK 状态
q_target[0] = clip(0.75 * q_ik.prox + deg2rad(6), prox_limits)
q_target[1] = clip(1.20 * q_ik.meta + deg2rad(6), meta_limits)
q_publish = adaptive_joint_target_filter(q_target)
publish_target_joint_state(q_publish)
```

这是当前配置下的概括伪代码，不是可直接替代源码的程序；缺失 PIP 时实际会省略该位置约束，而不是强行做数组运算。[S1][S2][S7][S17]

### 12.2 速度控制与硬件

```python
actual = read_revo2_position_in_rad()
if target_receive_timeout or applicable_feedback_timeout:
    output_zero_velocity()
else:
    target = controller_target_filter(latest_target)
    error = target - actual
    derivative = error_derivative_ema(error)
    velocity = kp * error + kd * derivative
    velocity[:2] *= thumb_scale
    velocity[4] *= ring_scale
    velocity[abs(error) <= joint_deadband] = 0
    if cpp_backend:
        velocity += limited_filtered_target_velocity_feedforward(target)
    velocity[extension_joints_with_negative_velocity] *= extension_scale
    velocity = clip(velocity, -velocity_max, velocity_max)
    velocity = apply_optional_min_speed(velocity, error)
    velocity[:2] = apply_thumb_brake_cap(velocity[:2], error[:2])
    command = zero_or_reverse_reset_then_per_update_slew(velocity)
    write_velocity_command_interfaces(command)

# 以当前 Modbus physical 速度配置为例：
sdk_speed = round(clip(command * 180 / pi, -130, 130)).astype(int16)
stark_set_finger_speeds(sdk_speed)
```

C++ 控制器的 `applicable_feedback_timeout` 并不是独立反馈时间检查；硬件 read 错误由框架/驱动处理。这里必须结合选用后端理解。[S4][S5][S6][S25]

### 12.3 四指从输入到电机的例子

设某食指 MCP/PIP/DIP 为 `0.4/0.6/0.3 rad`：

1. 适配后按 degree 表达，四指加权得到目标 `0.455 rad`。
2. 假设滤波后目标仍为 `0.455 rad`，反馈位置为 `0.300 rad`。
3. 误差 `e=0.155 rad`，超过 0.8° 死区。
4. Python 默认 `Kp=2.4,Kd=0`，得到 `v=0.372 rad/s`。
5. 正向屈曲不应用伸展倍率；低于总限速。
6. 若之前命令为零，单周期 slew 上限 1.0，不改变本次 0.372。
7. Modbus physical 速度转换：`round(0.372×57.2958)=21`，下发设备整数速度 21。[S1][S4][S23][S25]

若改用 C++，基础 PD 会是 `3.6×0.155=0.558 rad/s`，此外可能加目标速度前馈，不能仍用上面的 Python 数值。[S5][S14]

---

## 13. 现有边界、容易误读之处与排查顺序

### 13.1 必须明确的限制

| 边界 | 源码实际情况 | 工程含义 |
|---|---|---|
| 输入新鲜度 | MANUS 无源时间戳，定时器可重算旧缓存 | 下游接收超时不等于手套源超时 |
| 部分骨架缺失 | MANUS 缺失点沿用缓存；Hex 跳过缺失键 | 一帧可能混合不同时间的关键点 |
| 部分角度缺失 | 任意四指 angle 键存在就覆盖完整四维 | 缺失手指可能变为零目标 |
| 输入数值校验 | Wuji 较严格；MANUS/Hex 没有相同的完整校验 | 不能把 Wuji 的保护能力归给所有输入 |
| 零四元数 | MANUS 偏移函数归一化没有零范数保护 | 即使当前偏移为零，也不能保证零 quaternion 输入安全 |
| 拇指模型点 | 使用 distal/proximal body 原点 | IK 误差不是直接的真实指尖误差 |
| 求解结果 | 达迭代上限仍返回最后 q | 输出有限/限位不代表 IK 已收敛 |
| 碰撞与接触 | contact 关闭，无主动碰撞/抓取约束 | 不能保证手指不互相干涉或安全接触物体 |
| 标定语义 | 经验锚点；标定双变量、实时可单变量 | 拟合质量不等于完整真机几何标定质量 |
| 多重平滑 | 空间 tip EMA、两层目标 EMA、可能 Dex EMA | 跟手性与抖动要按整条链调，不只改一个 alpha |
| 模式与单位 | pure speed 与 position+percentage 不同；协议配置也不同 | 必须检查真实激活接口、模式和 scale |
| 控制器健康 | C++ 没有独立反馈年龄检查；Python 用本地接收时间，退出无显式最终零速 | 不应当作完整硬件 watchdog 或停车保证 |
| 力控制 | 触觉/电流只用于观测，不参与主速度环 | 当前不是力控或双向触觉遥操作 |

这些结论来自具体代码路径，不表示本文已复现了每一个异常场景的真机表现。[S1][S2][S4][S5][S6][S7][S9]

Wuji 的 `_invalidate()` 会清配对缓存、重置输出关节滤波、禁用硬件发布，但没有显式重置 `Revo3ThumbRetargeter` 内部 IK warm-start `q` 和 tip EMA。因此恢复后的第一帧可能仍受故障前算法内部状态影响；这与“没有缓存目标重发”是两个不同问题。[S1][S7]

### 13.2 控制器不能重复占用接口

driver 默认激活：

```text
revo2_joint_state             active
joint_forward_pos_controller active
```

进入 C++ 遥操作时应切到：

```text
revo2_joint_state             active
joint_forward_pos_controller inactive
joint_forward_vel_controller inactive
revo2_pid_controller         active
```

Python 拆分则应激活 forward velocity controller，而不是 PID controller。不要同时让两个速度控制器争用同一组接口；也不要把 position controller 留在不期望的组合里，导致纯速度模式变成 position+percentage。[S10][S14]

### 13.3 沿数据流检查，不要跳着调参数

1. **手套层：**话题是否在发？side 是否正确？原始骨架和角度是否齐全？单位/符号/源帧时效是否正确？
2. **适配层：**检查净坐标变换，尤其 Hex 两次 `T`、Wuji 减腕和左右 `R`；不要重复加算法已有的 1.13。
3. **算法层：**分别看四指加权角、骨链屈曲角、拇指 IK 目标点；确认是否意外进入 Dex 或无角度零输出。
4. **目标层：**看 `/revo2_<side>/revo2_pid_controller/target_joint_states` 六项名字/角度；它是目标，不是反馈。
5. **控制层：**检查激活 controller、实际后端 YAML、Kp、死区、前馈、滤波、更新频率。
6. **反馈层：**看 `/revo2_<side>/revo2_joint_state/joint_states` 是否合理且持续更新。
7. **驱动层：**查看最终模式、`finger_unit_mode`、速度/位置 scales、SDK 整数命令和设备限幅。
8. **真机层：**最后才验证方向、极限、跟踪误差及停止行为；先无负载、低速、单手测试，准备独立停止手段。[S1–S7][S9][S10][S14][S25][S26]

可用以下只读命令观察右手 C++ 主链：

```bash
ROS2CLI_DISABLE_DAEMON=1 ros2 control list_controllers \
  -c /revo2_right/controller_manager

ros2 topic echo /revo2_right/revo2_pid_controller/target_joint_states --once
ros2 topic echo /revo2_right/revo2_joint_state/joint_states --once
ros2 topic hz /revo2_right/revo2_joint_state/joint_states
ros2 topic echo /revo2_right/retarget/debug/thumb_ik_target --once
```

最后一个话题是重定向算法的滤波拇指位置目标，并不是机器人实际指尖位置。[S2][S10]

### 13.4 显示和记录工具的位置

- `mujoco_joint_state_viewer.py`：关节目标写入 `qpos`，设置从动关系并做 FK；显示不是电机闭环。
- `mujoco_manus_overlay_viewer.py`：叠加骨架/模型，辅助检查坐标与拇指目标。
- `revo2_retarget_plot.py`：显示目标、实际位置、误差、可选命令。
- `analyze_revo2_jitter_bag.py`：分析消息间隔、目标突跳、跟踪误差、指定时间段。
- `sim_manus_glove_publisher.py`：生成合成输入，便于验证话题与算法，不代表真实手套精度。[S28]

---

## 14. 验证情况与源码索引

### 14.1 本次整理的验证范围

- 手动追踪 launch → 输入回调 → retargeter → 目标发布 → 两种速度控制器 → 硬件 read/write → SDK session。
- 对照实际 YAML，而不是仅抄类默认参数。
- 保留工作区已有修改，本文新增独立文档，不修改算法或真机配置。
- 未启动手套设备、Revo2 驱动或电机控制。

实际执行了以下无硬件测试：

| 测试文件 | 结果 | 覆盖 |
|---|---|---|
| `test_revo3_thumb.py` | 10 passed | 输出限位、四指映射、tip EMA、PIP 约束、骨链屈曲、标定拟合、输出修正与内部 IK 状态隔离 |
| `test_wuji_input.py` | 36 passed | 命名骨架、左右坐标、单位/符号、畸形帧拒绝、精确配对、去重、缓存边界、目标滤波 |
| `test_wuji_retarget_algorithm.py` | 1 passed | Wuji 原生输入进入真实 MuJoCo 混合算法，确认不初始化 Dex，四指输出 0.455 rad |
| `test_wuji_retarget_node.py` | 模块级 skipped | 当前环境缺少 `wuji_msgs`，未执行 ROS 消息传输和使能/超时节点测试 |

**合计 47 项通过；ROS 节点测试模块因缺少依赖而跳过。**

测试环境为 Python 3.10.12、NumPy 1.21.5、pytest 6.2.5、临时依赖目录中的 MuJoCo 3.17.0。没有修改全局 Python 环境或安装到仓库中。测试环境未安装 `dex_retargeting`，所以这些测试没有覆盖真实 Dex 外部优化器后备路径；C++ 控制器、串口通信、设备单位和真机停止行为也未由这些测试验证。[S16]

可在已经安装相应依赖的 Python 环境中复现核心测试：

```bash
PYTHONPATH="$PWD/src/brainco_capabilities/manus_revo2_retarget:$PYTHONPATH" \
python -m pytest -q -p no:cacheprovider \
  src/brainco_capabilities/manus_revo2_retarget/test/test_revo3_thumb.py \
  src/brainco_capabilities/manus_revo2_retarget/test/test_wuji_input.py \
  src/brainco_capabilities/manus_revo2_retarget/test/test_wuji_retarget_algorithm.py
```

### 14.2 主要函数定位

以下行号对应本次工作区快照，后续修改可能移动；应同时按函数名搜索。

| 目的 | 函数/位置 |
|---|---|
| MANUS SDK 发布入口 | `ManusDataPublisher.cpp:262` `PublishCallback()` |
| MANUS 节点输入 | `retarget_node.py:941` `_update_finger_tip_pos()`；`:1100` `glove_callback()` |
| MANUS 目标计算 | `retarget_node.py:1222` `retarget_callback()` |
| MANUS 目标发布 | `retarget_node.py:1174` `_publish_target_joint_state()` |
| 四指映射 | `revo3_thumb_retargeter.py:123` `_four_finger_targets_from_ergonomics()` |
| 骨链夹角 | `revo3_thumb_retargeter.py:146` `_estimate_thumb_proximal_from_chain()` |
| 拇指 IK | `revo3_thumb_retargeter.py:244` `_solve_thumb_ik()` |
| 混合算法入口 | `revo3_thumb_retargeter.py:801` `retarget_side()` |
| 拇指标定 | `revo3_thumb_retargeter.py:696` `solve_calibration_for_side()` |
| Python 速度环 | `teleop_controller_node.py:350` `_update_target_velocity()`；`:411` `_publish_side()` |
| C++ 速度环 | `revo2_pid_controller.cpp:257` `update()` |
| Wuji 输入对齐 | `wuji_input.py:82` `WujiInputAdapter` |
| Wuji 精确配对 | `wuji_input.py:198` `ExactFrameSynchronizer` |
| Wuji 帧处理/使能 | `wuji_retarget_node.py:206` `_process_pair()`；`:248` `_on_enable()` |
| Hex 数据映射 | `hex_glove_udp_node.py:428` `publish_one_adapter_glove()`；`:481` `make_ergonomics()` |
| 硬件反馈读取 | `brainco_hand_hardware.cpp:378` `read()` |
| 硬件命令写入 | `brainco_hand_hardware.cpp:553` `write()` |
| 模式选择 | `brainco_hand_hardware.cpp:1486` `update_control_mode_from_interfaces()` |
| SDK 速度调用 | `transport_session_base.cpp:264` `SessionBase::set_finger_speeds()` |

### 14.3 源码证据索引

本文中的 `[Sx]` 是本地源码证据，不是官方硬件规格。链接相对本文所在的仓库根目录 `docs/`。

- **[S1]** [混合算法：revo3_thumb_retargeter.py](../src/brainco_capabilities/manus_revo2_retarget/manus_revo2_retarget/retargeters/revo3_thumb_retargeter.py)
- **[S2]** [MANUS 输入、目标发布与旧单体控制：retarget_node.py](../src/brainco_capabilities/manus_revo2_retarget/manus_revo2_retarget/retarget_node.py)
- **[S3]** [基础 pipeline：pipeline_launch.py](../src/brainco_capabilities/manus_revo2_retarget/launch/pipeline_launch.py)
- **[S4]** [Python 拆分控制器：teleop_controller_node.py](../src/brainco_capabilities/manus_revo2_retarget/manus_revo2_retarget/teleop_controller_node.py)
- **[S5]** [C++ 控制器：revo2_pid_controller.cpp](../src/brainco_drivers/revo2_driver/src/revo2_pid_controller.cpp)
- **[S6]** [硬件 read/write 与模式切换：brainco_hand_hardware.cpp](../src/brainco_drivers/revo2_driver/src/brainco_hand_hardware.cpp)
- **[S7]** Wuji 原生输入：[wuji_input.py](../src/brainco_capabilities/manus_revo2_retarget/manus_revo2_retarget/wuji_input.py)、[wuji_retarget_node.py](../src/brainco_capabilities/manus_revo2_retarget/manus_revo2_retarget/wuji_retarget_node.py)、[wuji_retarget.yaml](../src/brainco_capabilities/manus_revo2_retarget/config/wuji_retarget.yaml)
- **[S8]** MANUS SDK 发布：[ManusDataPublisher.cpp](../src/brainco_capabilities/manus_ros2/src/ManusDataPublisher.cpp)、[ManusDataPublisher.hpp](../src/brainco_capabilities/manus_ros2/src/ManusDataPublisher.hpp)
- **[S9]** [Hex UDP 驱动：hex_glove_udp_node.py](../src/brainco_drivers/hex_glove_driver/hex_glove_driver/hex_glove_udp_node.py)
- **[S10]** [真机组合 launch：real_hand_pipeline_launch.py](../src/brainco_capabilities/manus_revo2_retarget/launch/real_hand_pipeline_launch.py)
- **[S11]** [Hex 组合 launch：hex_real_hand_pipeline_launch.py](../src/brainco_capabilities/manus_revo2_retarget/launch/hex_real_hand_pipeline_launch.py)
- **[S12]** [Wuji 预览 launch：wuji_pipeline_launch.py](../src/brainco_capabilities/manus_revo2_retarget/launch/wuji_pipeline_launch.py)
- **[S13]** [driver launch：revo2_system.launch.py](../src/brainco_drivers/revo2_driver/launch/revo2_system.launch.py)
- **[S14]** [controller 配置模板：revo2_controllers.yaml](../src/brainco_drivers/revo2_driver/config/revo2_controllers.yaml)
- **[S15]** 手套消息：[ManusGlove.msg](../src/brainco_capabilities/manus_ros2_msgs/msg/ManusGlove.msg)、[ManusRawNode.msg](../src/brainco_capabilities/manus_ros2_msgs/msg/ManusRawNode.msg)、[ManusErgonomics.msg](../src/brainco_capabilities/manus_ros2_msgs/msg/ManusErgonomics.msg)
- **[S16]** 测试：[test_revo3_thumb.py](../src/brainco_capabilities/manus_revo2_retarget/test/test_revo3_thumb.py)、[test_wuji_input.py](../src/brainco_capabilities/manus_revo2_retarget/test/test_wuji_input.py)、[test_wuji_retarget_algorithm.py](../src/brainco_capabilities/manus_revo2_retarget/test/test_wuji_retarget_algorithm.py)、[test_wuji_retarget_node.py](../src/brainco_capabilities/manus_revo2_retarget/test/test_wuji_retarget_node.py)
- **[S17]** [运行配置：retarget.yaml](../src/brainco_capabilities/manus_revo2_retarget/config/retarget.yaml)
- **[S18]** IK 模型：[brainco_right.urdf](../src/brainco_capabilities/manus_revo2_retarget/manus_revo2_retarget/brainco_hand/brainco_right.urdf)、[brainco_left.urdf](../src/brainco_capabilities/manus_revo2_retarget/manus_revo2_retarget/brainco_hand/brainco_left.urdf)
- **[S19]** [Dex 封装：dex_retargeter.py](../src/brainco_capabilities/manus_revo2_retarget/manus_revo2_retarget/retargeters/dex_retargeter.py)
- **[S20]** [算法模型配置：brainco.yml](../src/brainco_capabilities/manus_revo2_retarget/manus_revo2_retarget/brainco_hand/brainco.yml)
- **[S21]** [关节语义拇指算法：joint_thumb_retargeter.py](../src/brainco_capabilities/manus_revo2_retarget/manus_revo2_retarget/retargeters/joint_thumb_retargeter.py)
- **[S22]** [兼容 shim：revo2_retarget.py](../src/brainco_capabilities/manus_revo2_retarget/manus_revo2_retarget/revo2_retarget.py)
- **[S23]** [Python 控制配置：teleop_controller.yaml](../src/brainco_capabilities/manus_revo2_retarget/config/teleop_controller.yaml)
- **[S24]** SDK 包装：[brainco_hand_api.cpp](../src/brainco_drivers/revo2_driver/src/brainco_hand_api.cpp)、[transport_session_base.cpp](../src/brainco_drivers/revo2_driver/src/transport_session_base.cpp)、[modbus_session.cpp](../src/brainco_drivers/revo2_driver/src/modbus_session.cpp)、[canfd_session.cpp](../src/brainco_drivers/revo2_driver/src/canfd_session.cpp)
- **[S25]** Modbus 配置：[protocol_modbus_right.yaml](../src/brainco_drivers/revo2_driver/config/protocol_modbus_right.yaml)、[protocol_modbus_left.yaml](../src/brainco_drivers/revo2_driver/config/protocol_modbus_left.yaml)
- **[S26]** CANFD 配置：[protocol_canfd_right.yaml](../src/brainco_drivers/revo2_driver/config/protocol_canfd_right.yaml)、[protocol_canfd_left.yaml](../src/brainco_drivers/revo2_driver/config/protocol_canfd_left.yaml)
- **[S27]** [SDK 下载脚本：download_sdk.sh](../src/brainco_drivers/revo2_driver/scripts/download_sdk.sh)
- **[S28]** 观察工具：[mujoco_joint_state_viewer.py](../src/brainco_capabilities/manus_revo2_retarget/manus_revo2_retarget/mujoco_joint_state_viewer.py)、[mujoco_manus_overlay_viewer.py](../src/brainco_capabilities/manus_revo2_retarget/manus_revo2_retarget/mujoco_manus_overlay_viewer.py)、[revo2_retarget_plot.py](../src/brainco_capabilities/manus_revo2_retarget/tools/revo2_retarget_plot.py)、[analyze_revo2_jitter_bag.py](../src/brainco_capabilities/manus_revo2_retarget/tools/analyze_revo2_jitter_bag.py)、[sim_manus_glove_publisher.py](../src/brainco_capabilities/manus_revo2_retarget/manus_revo2_retarget/sim_manus_glove_publisher.py)

共享关节契约另见：[revo2_joints.py](../src/brainco_capabilities/manus_revo2_retarget/manus_revo2_retarget/revo2_joints.py)。算法注册与依赖按需加载见：[retargeters/__init__.py](../src/brainco_capabilities/manus_revo2_retarget/manus_revo2_retarget/retargeters/__init__.py)。

---

**一句话总结：输入层把手套不同数据源整理成统一的几何/角度信息；重定向层把四指压缩成四个屈曲角、把拇指映射成屈曲和侧摆两个角；控制层用 Revo2 实际位置闭环生成六个速度；驱动层再按当前协议与单位模式转换成 SDK 整数命令。**
