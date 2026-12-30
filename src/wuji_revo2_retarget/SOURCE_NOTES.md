# 来源与适用范围

- 参考本机 `Revo-Retargeting`，分支 `revo2_retargeting`，基线 `6256138527459435a40b13a095b69be4cadd66b6` **及其当时的工作区变更**；不是只凭该提交可重现的远端版本。`wuji_input.py`、`revo2_joints.py` 来自 `src/brainco_capabilities/manus_revo2_retarget/manus_revo2_retarget/`。适配代码在此保留独立副本，不依赖原仓库路径。
- `retarget.py` 按同目录 `retargeters/revo3_thumb_retargeter.py`、`brainco_hand/brainco_{left,right}.urdf`、上一级 `config/retarget.yaml` 的**完整输入在线分支**实现。基座变换、两侧铰链原点和轴、关节范围、滤波与权重取自这些文件。屈曲固定后只剩一个自由度，直接计算 1 列位置雅可比；省去 MuJoCo/CAD 依赖，该旧路径本身不做标定拟合、缺失输入 fallback 或动力学仿真，保留用于对照。
- 2026-12-04 新增默认 `joint_thumb` Wuji 适配，算法顺序来自 `retargeters/joint_thumb_retargeter.py`（SHA256 `29e37effef2d8cb13c64867aba3d11ec92eabe55c7cd1059427603043079fbf7`）。`thumb_mapping.py` 将 Wuji CMC旋转单独映射根部，将 CMC屈曲/MCP/IP 映射为三个正屈曲输入。Wuji没有 Manus ThumbPIP，不能把两者关节名等同。归一化、权重归一、模型映射、输出scale/offset及限位沿用参考；Wuji起始权重0.15/0.60/0.25、屈曲量程60°、输出scale1.0是本项目明确的输入适配/起始调参，不是参考 Manus 默认值或真机标定。原四指加权、目标EMA、桥接速度PD不变。ROS默认使用新模式；直接 `Retargeter(side)` 保持旧路径，已有独立参考向量不需改写。
- `thumb_calibration.py` 的四姿态序列、可选择的参考锚点、仿射搜索网格/正则和scale/offset换算来自同目录 `revo3_thumb_retargeter.py`（SHA256 `5e59bc82b6ee1b2eea9b0741b9eee55c3bc30d10a6e6506f65f0cbe40acd4c37`）。Wuji关节语义路径使用操作者明确给出的角度保持区间，按归一化输入中位数拟合；不复制空间IK尺度/骨点噪声权重搜索，不推断接触，不修改反馈端点。`scripts/calibrate_thumb.py` 仅只读SQLite bag生成完整配置副本/JSON，不回放、不建节点、不启用电机、不自动覆盖demo.yaml。
- 速度外环在桥接包 `speed_control.py`。角度域算法及参数来自上述仓库 `manus_revo2_retarget/teleop_controller_node.py` 的 `_filtered_target`、`_update_target_velocity`、`_publish_side` 及 `config/teleop_controller.yaml`。`scripts/regenerate_speed_reference.py /path/to/Revo-Retargeting` 在 ROS Python 环境中直接运行原方法（内存 publisher，不建节点）生成角速度对照数据；运行 demo 不需要原仓库。速度模式直接跟踪最新映射目标，不使用位置模式的斜坡或跟随偏差停机。SDK 单位换算与输出上限、通道选择、硬件写入节流和故障锁止属于驱动适配层。
- 源包 `package.xml` 未指定明确的再分发许可证；本地 demo 不替上游模型或适配代码授予新许可证。公开分发前请核对上游授权。
- 手套消息和 C++ 节点契约来自本机 `wuji-ros2` 中的 `wuji_msgs` / `wuji_glove_driver`；驱动参考 `pyAgxArm` 提交 `d90e234ba8e408cfa964b38aa9120b3131fc9f85` 的 `docs/effector/revo2/revo2_api.md` 及 `drivers/effector/revo2/default/`；桥接层不自行实现 CAN 协议，直接调用随包驱动。

## 独立工作空间的快照布局

- `src/vendor/wuji_ros2/` 保留当前本机 `wuji_msgs`、`wuji_glove_driver`、`wuji_sdk_vendor` 的包结构与 MIT 许可；`wuji_glove_driver/driver_common` 是包内所需实现。`wuji_revo2_bringup/launch/glove.launch.py` 保留上游版权头。SDK 的共享库使用发布包自己的 LICENSE。
- `revo2_pyagx_bridge/agx_backend.py` 从 `wuji_revo2_teleop/wuji_revo2_teleop/backend.py` 复制，适配包内导入、增加速度写入；`feedback.py` 保留必要的数据结构和数值校验。未复制该包其他控制节点或已确认真机的本地配置。
- `src/vendor/pyagxarm_vendor/upstream` 是上面标明的 pyAgxArm 提交的 Python 包源码、打包元数据、README 和 LGPL 许可；ROS vendor 只改变安装方式，不改驱动逻辑。
- `wuji_revo2_retarget/test/data/reference.json` 由原程序运行左右各四个姿势生成，而不是由新实现生成；可在装有 MuJoCo、NumPy、PyYAML 的单独 Python 环境中运行 `python scripts/regenerate_reference.py /path/to/Revo-Retargeting` 重新生成。常规运行和回归测试均不需要原仓库。

- `test/data/joint_thumb_reference.json` 由 `scripts/regenerate_joint_thumb_reference.py /path/to/Revo-Retargeting` 执行上游五个纯数值函数生成（AST提取、不导入模块、无MuJoCo/ROS/硬件初始化），不是本项目新映射产生的期望值。匹配原函数默认参数和显式Wuji参数；新增四指历史隔离、完整五角传播、在线更新、四姿态仿射拟合测试。
