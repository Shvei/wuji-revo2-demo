# Wuji Glove → Revo2：可选 AGX 后端

## 1. 保留什么，新增什么

`retarget_backend:=current` 是原有默认值，`joint_thumb` / `revo2_legacy`、原始配置和桥接算法没有改变。

`retarget_backend:=agx` 启动新增的 `wuji_revo2_agx_retarget` 节点：

```
Wuji hand_skeleton（21 点、米制、原始源时间戳）
  → 校验骨架、置信度、掌面和数据新鲜度
  → AGX 整手 FK / 捏合、形状、末节方向及运动优化
  → 按关节名称重排、按模型范围归一化到当前六路角度契约
  → 原 target_joint_states / preview_position / input_fault
  → 原 Revo2 bridge（反馈速度控制或位置模式）
```

只替换目标生成层。不会使用 AGX 上游的 CAN 输出类，不会自动连接、使能或回零；现有硬件门控不变。

## 2. 首次安装与构建

在 ROS 2 Humble / Python 3.10 主机上执行：

```bash
cd ~/wuji-revo2-demo
./scripts/setup_agx.sh
./scripts/build.sh
source /opt/ros/humble/setup.bash
source install/local_setup.bash
```

安装脚本需要联网获取 Python wheels，默认创建 `.venv-agx`，不升级系统或 Conda 环境。该环境共享系统 ROS 包，但 AGX 的 NumPy / SciPy / Pinocchio / Numba / ProxQP 仅供 AGX 节点使用。无需激活 venv；glove、bridge、ros2 命令仍使用原有 ROS Python。

Launch 自动查找工作空间 `.venv-agx/bin/python`。自定义环境可指定：

```bash
AGX_VENV=/absolute/path/to/agx-env ./scripts/setup_agx.sh
ros2 launch wuji_revo2_bringup teleop.launch.py source:=mock retarget_backend:=agx \
  agx_python:=/absolute/path/to/agx-env/bin/python
```

也可设置 `WUJI_AGX_PYTHON`。只有 AGX 节点使用这个解释器。

首次节点启动包含 Numba 编译，可能需要等待数秒。编译在订阅前完成；不要在此期间使能硬件。缺少依赖时节点明确报错退出，不会偷偷退回旧算法。

## 3. 先做不连接硬件的预览

### 无设备模拟

```bash
ros2 launch wuji_revo2_bringup teleop.launch.py source:=mock retarget_backend:=agx
```

### 真手套，只生成目标

```bash
ros2 launch wuji_revo2_bringup teleop.launch.py source:=glove side:=right \
  retarget_backend:=agx rviz:=true
```

如已有手套驱动，使用 `source:=topics glove_ns:=glove`，不要启动第二个驱动。

检查：

```bash
ros2 topic echo --once /revo2_demo/preview/right/target_joint_states
ros2 topic echo --once /revo2_demo/preview/right/preview_position
ros2 topic echo --once /revo2_demo/preview/right/retarget_diagnostics
```

六路顺序仍为：拇指屈曲、拇指根部、食指、中指、无名指、小指。`preview_position` 是目标 SDK 档位，不是电机反馈。`rviz:=true` 显示的是输入手套，不代表 AGX 机器人目标姿态。

AGX 输出按整手几何折中，不保证任意单指输入都会单独改变同名电机；捏合时尤其可能同时调整拇指和另一根手指。

## 4. 真机启动（明确选择后再执行）

先完成预览，核对目标方向、SDK 行程和当前用户的 Wuji 手模，再执行：

```bash
ros2 launch wuji_revo2_bringup teleop.launch.py \
  source:=glove side:=right retarget_backend:=agx hardware:=true \
  serial_number:=你的真实SN arm_model:=你的驱动型号 \
  firmware:=你的固件协议 can_channel:=你的CAN接口
```

硬件参数、手动使能和退出步骤沿用 [README](../README.md)。不要原样复制占位符。默认仍须手动使能；建议首次仅选择 `active_channel:=thumb_tip` 或其他单通道检查。左手使用 `side:=left`。

`control_mode` 与 retargeting 后端独立。沿用现有速度控制配置时，AGX 只提供位置目标，由原反馈 PD 生成速度。AGX 内部估计的速度不是直接发送给设备的 SDK 速度。

## 5. 配置与模型边界

原方案和 AGX 的配置文件已分开：

| 内容 | 配置文件 |
|---|---|
| 原方案重定向 + 行程/速度 | `src/wuji_revo2_bringup/config/demo.yaml`（保留原样） |
| AGX 行程 + bridge 速度控制 | `src/wuji_revo2_agx_retarget/config/revo2_control.yaml` |
| AGX 输入校验 + 求解器入口 | `src/wuji_revo2_agx_retarget/config/agx.yaml` |

不传 `config:=...` 时，launch 按 `retarget_backend:=current|agx` 选择对应的控制配置。AGX 默认不再加载原方案 `demo.yaml`。显式 `config:=/绝对路径/自定义配置.yaml` 仍可覆盖所选后端的控制配置；同一后端的 retarget 和 bridge 必须使用同一套 `open_rad / closed_rad / open_cmd / closed_cmd`，launch 会同时传入同一个文件。

AGX 的 `revo2_control.yaml` 只包含行程和控制参数，如 `velocity_kp / velocity_max / sdk_speed_per_rad_s / thumb_velocity_brake_max`，不包含旧 `thumb_mode`、拇指重映射、四指角度校正参数。新文件的初始数值沿用拆分前配置，没有额外提速、改行程或做真机标定。两份控制文件此后独立维护；分别调速不会改另一份文件。

AGX 专用参数可复制 `src/wuji_revo2_agx_retarget/config/agx.yaml` 后通过 `agx_config:=/absolute/path/to/agx.yaml` 加载。**这个文件只放 `agx_*` 参数，不要放共享行程或控制参数**。

模型和优化器仍默认使用本包内未改动的 vendor profile，不读取 `/home/shvei/agx-retargeting` 工作目录，也不读取旧方案配置。可用 `agx_model_config / agx_optimizer_config` 指向独立副本。

在线调好 bridge 参数后，仅保存 AGX 文件并保留注释：

```bash
./scripts/save_demo_params.py /revo2_demo/live/right/bridge velocity_kp sdk_speed_per_rad_s --backend agx
```

保存 `agx_*` 参数时，`--backend agx` 会选择 `agx.yaml`；不要在一个默认保存命令里混合算法与控制参数。自定义启动配置需显式 `--file /同一自定义配置.yaml`。保存脚本不带 `--backend` 时仍默认原方案，无法仅凭相同的 bridge 节点名称自动区分两种后端。

| 参数 | 含义 |
|---|---|
| `agx_solver_backend` | `proxqp`（默认）或 `dogbox` |
| `agx_input_scale` | 乘在模型 profile 的输入尺度上，不修改电机行程；默认 1 |
| `agx_min_confidence` | 任一骨架点低于阈值则拒绝该帧；默认 0.1 |
| `agx_max_reach_m` | 骨架点相对手腕的最大距离，默认 0.5 m |
| `agx_model_config` | 空值使用随包 Revo2 profile；可指定兼容 profile |
| `agx_optimizer_config` | 空值使用随包原始优化参数；可指定副本 |
| `agx_require_convergence` | true 时拒绝迭代预算内未收敛的结果；默认 false，沿用上游有限、有界最佳迭代输出策略 |

参数均在启动时读取，不支持在线改变算法后端。切换方案请停机后重新启动。

算法 profile 默认保留上游捏合距离中心 0.04 m、OU 速度衰减 0.02 s 和输出角度软死区 0.15°。调优化权重可复制 vendor 的 `config/optimizer_params.yaml`，不要直接修改 vendor 文件。

AGX URDF 与当前桥接器角度上限不同；适配层通过归一化行程转换，不把模型原始角度直接发布。日志 `model_q_output_rad` 是 AGX 模型角度，`target_rad` 才是桥接器契约角度。模型必须恰好具有六个命名正确的 Revo2 独立关节，其他手型会被拒绝。

Wuji 输入保持 wrist-local 米制骨架，AGX 动态估计掌面坐标，不复用旧拇指固定坐标旋转。`thumb_mode`、四指角度符号/零位、旧拇指四姿态标定参数不会影响 AGX；输入手模仍须正确标定。

## 6. 诊断与安全边界

- `retarget_diagnostics` 提供收敛状态、求解耗时、原始模型角度、桥接目标及几何误差。
- 仅新源时间戳生成新目标，重复帧不能刷新 watchdog。
- 骨架异常、求解异常、结果非有限/越界、超过 0.30 s 的过期帧均不发布目标，并发送原 `input_fault`；中断后恢复会重置算法历史。
- 桥接器继续校验反馈新鲜度、目标新鲜度和故障状态。发生故障后按原流程检查并重新使能，不会自动恢复硬件运动。
- 允许预算耗尽时输出最佳迭代不等于已收敛；可开启严格收敛模式。诊断的误差在 AGX 模型坐标中计算，不是实机指腹接触误差。
- 本方案不保证接触、抓取力、无碰撞或模型与真机完全一致。初始 SDK 端点仍是示例值，不是本次自动标定结果。

## 7. 回到原方案

```bash
ros2 launch wuji_revo2_bringup teleop.launch.py source:=mock \
  retarget_backend:=current thumb_mode:=joint_thumb
# 或 thumb_mode:=revo2_legacy
```

不传 `retarget_backend` 也仍使用 `current`。原有默认 YAML 的拇指选项没有被覆盖。

## 8. 可重复的无硬件测试

```bash
./scripts/test_agx.sh
```

该脚本只选择新增单测、原 retarget/契约单测和左右手 DDS mock 预览，不会收集硬件操作脚本。数值参考由 `scripts/regenerate_agx_reference.py /path/to/agx-retargeting` 在原 AGX 仓库中执行求解器生成；常规测试与运行不需要那个仓库。

注意：现有 `test_revo2_sdk.py` 含有 import 时连接 `can0` 和下发位置的代码，`test_sdk_sweep.py` 又会导入它；不要把整个 bringup 测试目录直接交给 pytest，除非先排除这两个文件。本次保留它们原样，没有改写。

## 9. 右手真机一键启动脚本

```bash
./scripts/start_right_revo2_agx.sh
```

默认不要求输入 SN：SDK 会按右手筛选并连接唯一匹配的手套；若发现多只匹配设备，需通过位置参数或 `GLOVE_SN` 指定真实 SN。沿用原脚本的默认 `nero / default / can0`，但默认 **不回零、不自动使能**；CAN 接口未 UP 时会拒绝连接，不会自行配置接口。

可先用 `./scripts/start_right_revo2_agx.sh --dry-run` 查看不指定 SN 时的完整命令，也可用 `./scripts/start_right_revo2_agx.sh 你的SN --dry-run` 显式指定设备；dry-run 不会连接设备。无桌面时加 `--no-rviz`。确实需要真实启动回零时显式加 `--home`，它在尚未使能遥操时也会产生运动。参数与单通道选择见脚本 `--help`。

该脚本固定默认加载源码中的 AGX `revo2_control.yaml` 和 `agx.yaml`。自定义时分别设置 `AGX_CONTROL_CONFIG`（行程/速度）和 `AGX_CONFIG`（算法入口）。原脚本的 `DEMO_CONFIG` 不再用于 AGX；若环境里只设置了旧 `DEMO_CONFIG`，脚本会拒绝启动并提示迁移，避免默默丢失既有标定或继承原方案配置。请先把自己的行程/控制标定复制到 AGX 独立配置，再显式设置 `AGX_CONTROL_CONFIG`。

```bash
# 只检查路径和命令，不启动设备
AGX_CONTROL_CONFIG=/绝对路径/agx_control.yaml ./scripts/start_right_revo2_agx.sh --dry-run
```

正在运行的节点不会自动读取文件变化；先按原安全流程禁用、停止，再重启加载新配置。本次拆分没有自动重启、使能或回零。

## 10. 捏合效果不好时的只读诊断

当前 AGX 原始算法的捏合残差是：

```text
(机器人指定指尖位置 − 机器人拇指尖位置) − 尺度/坐标转换后的人手指尖相对向量
```

`pinch.center_distance: 0.04` 是人手指尖距离对应的 **激活权重切换中心**，不是要保留 40 mm 间隙，也不是机器人接触距离。增大权重不等于把目标投影到指腹接触点。默认模型用 `*_tip_link`，不是 `*_touch_link`；骨架指尖、URDF 指尖帧原点和真实指腹接触点不能默认视为同一个点。

新增诊断 **不改变求解器、模型、运动目标、SDK 映射或速度控制参数**，也不保证接触安全：

- `retarget_diagnostics.pinch.pairs.index/middle/ring/pinky`：逐指的人手指尖距离、AGX 相对向量目标长度、模型输出指尖距离、相对向量误差和激活权重；距离均为米。
- `pinch.near_model_limits`：输出距离模型关节上/下限不超过 0.25° 的关节。这是模型观测，不是电机机械限位检测，也不证明目标不可达。
- `pinch.model_tip_links`：实际参与任务的模型帧，供核对指尖/指腹定义。
- 诊断 FK 使用独立缓存；诊断异常记录 `pinch_diagnostics_error`，不改变原本可用的 AGX 输出。原有源时间戳超时和 bridge 安全门控仍然有效。

### 采集一个稳定捏合姿态

如果节点是在修改前启动的，先安全停止遥操，再按原流程启动以加载新增诊断。启动脚本不需要换，不要为诊断增加 `--home`。

在另一个终端运行：

```bash
./scripts/inspect_agx_pinch.sh --finger index --seconds 15
```

这只订阅右手 live 命名空间下的诊断和 bridge telemetry，**不启动遥操、不使能、不回零、不发布运动指令、不接触 SDK/CAN**。请在这段时间保持同一个拇指—食指捏合姿态，不要把张开和捏合动作混在一次采集中。无须为采集而使能设备；未使能时只分析算法目标，不把缺少 PD 误差当成跟随良好。

`--finger` 支持 `index / middle / ring / pinky`，`--side left` 自动选择左手 live 命名空间。默认在 `bags/` 保存带上海时区时间戳的 JSON；含原始诊断、bridge 快照和统计摘要。不覆盖已有文件。

仅验证骨架和模型、完全不连接 Revo2 时，可以由操作者启动预览：

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 launch wuji_revo2_bringup teleop.launch.py source:=glove side:=right \
  serial_number:=你的真实SN retarget_backend:=agx hardware:=false
# 另一个终端：
./scripts/inspect_agx_pinch.sh --finger index --seconds 15 \
  --namespace /revo2_demo/preview/right
```

预览没有 bridge 数据是正常的。其他命名空间可用 `--namespace` 指定，采集终端必须与节点使用相同的 `ROS_DOMAIN_ID`。

### 怎样区分问题

- 人手已接触但向量目标仍有长度：先核对人手标定、骨架指尖定义、机器人接触点，不能仅凭这个长度认定真实留缝大小。
- 激活后模型向量误差仍明显：检查任务冲突、模型行程约束、求解收敛和输入手型；不要优先提高电机速度。
- 已使能的相关通道 PD 误差持续较大：再检查跟随、速度比例/端点标定和反馈，不要把它全归因于 retargeting。
- 模型拟合与 PD 跟随都好但实机错位：核对 URDF 与真机几何、指腹偏置及归一化行程映射。

PD 统计来自 bridge **滤波后的目标**，不是直接与原始 AGX 目标比较。两类统计没有逐帧时间对齐，因此要保持稳定姿态，不能靠这份摘要分析快速动作中的因果或延迟。模型指尖距离也不是实机指腹间隙/接触力；接触后持续挤压时应按原流程停止遥操，不能通过盲目加大增益处理。
