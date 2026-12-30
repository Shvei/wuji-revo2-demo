# Nero 腕部挂载 Revo2：classic 接入与双程序共存

## 接入方式

本工程只支持 classic CAN / pyAgxArm Revo2。两只手虽然物理安装在 Nero 腕部，主机侧仍使用 `canfl` / `canfr` 上的标准 Revo2 CAN 帧；不使用 CAN FD 隧道，也不需要专用的隧道 SDK、从站地址或 Python 环境。

已验证的反馈帧：

| CAN ID | 内容 |
|---|---|
| `0x1C0` | 左右手标识和六路电机状态 |
| `0x1C1` | 六路位置 |
| `0x1C2` | 六路速度 |
| `0x1C3` | 六路电流 |

程序不会配置 CAN、切换 CAN FD、修改固件或使能设备电机。手须供电并由上位机保持已使能状态；反馈缺失时不会启动遥操。

## 双手启动

```bash
cd ~/wuji-revo2-demo
bash scripts/build.sh
export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch wuji_revo2_bringup dual_teleop.launch.py
```

| 参数 | 左手 | 右手 |
|---|---|---|
| 手套 SN | `WG1JA01B9T8D2013` | `WG1KA06260812544` |
| CAN 接口 | `canfl` | `canfr` |
| 四指角度方向 | 默认 `-1.0` | 默认 `+1.0` |

公共默认值：`source:=glove`、`hardware:=true`、`arm_model:=nero`、`firmware:=default`、`auto_enable:=true`。双手不自动回零；输入和反馈检查通过后自动遥操，无需发送使能服务。启动前确认周围无干涉，条件满足后可能立即运动。

`hand_transport:=classic` 仅为兼容旧命令保留，可省略。其他传输模式被拒绝。原来的从站地址、主站地址和专用 Python 启动参数已移除。

需要先检查目标和反馈时，显式关闭自动使能：

```bash
ros2 launch wuji_revo2_bringup dual_teleop.launch.py auto_enable:=false
```

单手入口仍默认手动使能，需要自动遥操时可显式传入 `auto_enable:=true`。

## 与机械臂遥操共存

`dual-nero-teleop/config/config.yaml` 两侧必须保留 `effector: null`，只控制机械臂。本工程独占灵巧手控制。不要在另一套程序中同时选择 `effector: revo2` 或启动其他手控制器；同一 CAN 接口上多个接收程序可以共存，但向同一设备同时写控制指令会冲突。

本工程 CAN 锁是协作式锁，不能阻止外部程序写入。退出或禁用软件不是物理急停；遇到机械干涉、设备故障或异常运动，应使用硬件安全措施。

## 反馈与故障检查

只读查看两侧遥操状态：

```bash
ros2 topic echo /revo2_demo/live/left/bridge/telemetry
ros2 topic echo /revo2_demo/live/right/bridge/telemetry
```

`auto_enable_pending` 为真表示仍在等待启动条件；`armed` 为真表示遥操已开启。输入超时、反馈丢失、状态故障或人工禁用后保持关闭，不自动重试。排查后可人工重新使能或重新启动程序。

更改映射或标定参数前先禁用遥操；不要在已使能时修改方向或零点。左右手方向分别由 `side` 提供默认值，不要在公共 YAML 中给两侧强制写入同一套方向。
