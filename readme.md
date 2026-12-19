# DIODE ArmPilot 使用说明

本仓库使用 ROS 2 Jazzy、MoveIt 2 和 MoveIt Servo 控制双臂。默认选择右臂 `arm1`（关节 `A2_J1`–`A2_J7`，末端 `A2_J7`）；左臂为 `arm0`（`A1_J1`–`A1_J7`，末端 `A1_J7`）。共享底座电机为 `J0`。

> **安全提示：** `demo.launch.py` 默认使用 `mock_components/GenericSystem` 仿真插件，不代表连接了真机。接真机前必须按实际硬件配置明确选择硬件插件、串口及命令使能等参数，并确认机械臂周围无人、急停可用。不要在真机上照抄 mock 的命令录制/回放设置。软件停止和网页暂停都不是硬件急停。

## 1. 编译

在工作空间根目录执行：

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to diode_arm_teleop_app robot_moveit_config --symlink-install
source install/setup.bash
```

修改后需要重新编译并重启相关节点；已经运行的节点不会自动加载新代码。

## 2. 启动仿真和键盘遥控

终端 1 启动 mock 仿真：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch robot_moveit_config demo.launch.py
```

终端 2 启动键盘遥控：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run diode_arm_teleop_app ar_teleop_node --ros-args -p teleop_mode:=keyboard
```

遥控节点必须运行在可交互的前台终端中。启动时会同步当前末端状态，不会主动移动机械臂。按 `h` 查看完整按键说明：

| 按键 | 用途 |
| --- | --- |
| `1` / `2` / `3` | 选择 X / Y / Z 轴 |
| `←` / `→` 或 `↓` / `↑` | 当前轴负向 / 正向移动 |
| `s` | 循环 XYZ 位移步长 |
| `p` | 查看目标位置和姿态（不是实测位置） |
| `r` | 将遥控目标重新同步到实际末端，不发送运动指令 |
| `4` | 申请切换到 J0 角度控制模式 |
| `0` | J0 模式下请求回到模型零位；不是回零标定或急停 |
| `5` / `6` | 开始录制 / 停止并保存 |
| `7` 后按 `Enter` | 在 3 秒确认窗口内回放一次 |
| `8` | 请求停止执行；录制中则丢弃本次录制、保留旧文件 |
| `Ctrl-C` | 退出遥控节点；不是急停 |

默认控制右臂。控制左臂时，demo 与遥控节点必须指定同一只手臂：

```bash
# 终端 1
ros2 launch robot_moveit_config demo.launch.py recording_arm:=arm0
# 终端 2
ros2 run diode_arm_teleop_app ar_teleop_node --ros-args -p teleop_mode:=keyboard -p arm:=arm0
```

键盘只发出末端目标，目标是否成功到达取决于 Servo、机器人状态反馈、碰撞/奇异点/关节限位检查和实际控制器。目标改变不等于机械臂已到位；发生保护停止时先松开输入，检查状态并重新同步。不要同时用 RViz 执行规划和遥控节点控制同一条手臂。

## 3. 可选：手机姿态控制

键盘位置控制不依赖手机。需要手机控制末端姿态时，保持键盘节点运行并在同一 Wi-Fi 下用手机浏览器打开节点打印的 HTTPS 地址（默认端口 `8443`）。接受一次自签名证书提示，允许运动传感器权限，并在网页中点“开始手机控制”。浏览器需要保持前台；手机暂停或断开不会阻止键盘继续控制位置。首次使用或更换手机/握法时，按网页步骤完成方向设置。

手机网页只需用来传姿态，不需要用它录制或回放动作。标定步骤、历史方案保存以及常见故障处理见 [`src/diode_arm_teleop_app/docx/readme.md`](src/diode_arm_teleop_app/docx/readme.md)。

## 4. 键盘动作录制与回放

录制和回放在遥控终端完成，不需要手机：

1. 确认当前控制的手臂及运行模式；先退出 J0 和手机方向标定模式。
2. 按 `5` 开始录制，使用 `1`/`2`/`3` 和方向键移动。
3. 按 `6` 停止并保存。录制通过验证后才会替换旧文件。
4. 松开方向键并等机械臂停稳；按 `7`，再在 3 秒内按 `Enter`，确认回放一次。
5. 观察终端提示和 `/semi_auto/status`；“已接受”只表示请求已接收，不代表动作已完成。

默认文件位于 `~/.config/diode_arm_teleop_app/motion_arm1.json`（左臂为 `motion_arm0.json`）。回放先规划到录制起点并检查碰撞，再连续播放一次，最后停在录制终点；不会自动返回起点或循环。回放期间键盘暂锁定，终端会打印 `acquiring/planning/validating/approach/playback/done` 等阶段，按 `8` 请求停止并等待状态确认；`8` 无法替代硬件急停。可用 `recording_speed`、`recording_acceleration`（默认 0.2，范围 `(0, 0.5]`）调整接入/回放限速。

仿真录制使用通过 Servo 安全检查后发送给关节控制器的命令作为**虚拟运动参考**；真机录制使用 `/joint_states` 实际反馈。文件会记录数据来源，命令来源文件默认不能在反馈模式下执行。仿真回放仅由 `demo.launch.py` 在 `mock_components/GenericSystem` 下自动授权；独立启动录制节点时，命令回放默认关闭。真机示教应从实际反馈重新录制。虚拟状态不会伪造 `/joint_states`，回放仍依赖控制器反馈和运行时安全检查。

回放默认关闭。**仅在确认使用 mock 仿真时**，在终端 1 启动 demo 时显式授权回放：

```bash
ros2 launch robot_moveit_config demo.launch.py \
  hardware_plugin:=mock_components/GenericSystem recording_execute_enabled:=true
```

如果 demo 已经以默认参数启动，需要先按安全流程停止该 demo，再用上面的命令启动；运行中的节点不会自动加载新参数。不要把这个 mock 命令照搬到真机。

详见 [`docs/motion_recording.md`](docs/motion_recording.md)，包含控制来源、参数、限制和手动服务调用方法。

## 5. 运行状态与故障排查

```bash
# 半自动录制/回放状态
ros2 topic echo /semi_auto/status --once --full-length
# ROS 节点与控制器状态
ros2 node list
ros2 control list_hardware_components
```

`move_group` 提示未配置 3D 传感器/octomap 更新插件时，表示没有 3D 传感器输入；若当前不使用 3D 环境感知，可先确认其余节点和控制器正常。具体目标点可达性取决于末端姿态、关节状态和碰撞场景；请查看 [`src/robot_moveit_core/readme.md`](src/robot_moveit_core/readme.md) 的可达范围说明，不要把示例目标直接用于未经验证的真机运动。

**mock 全是 0、录制全是 0 或 Servo 提示奇异点（singularity）**：mock 默认起始位姿是全零伸直姿态，处于运动学奇异点，MoveIt Servo 会安全停机，键盘目标不会变成关节运动。`initial_positions.yaml` 已把双臂 mock 起始位姿设为弯曲的非奇异姿态（`J2=0.5, J4=1.2, J6=0.5` rad）；该姿态远离 `A2_J2/A2_J4` 等自碰撞接触区；修改配置后必须重新编译并重启 demo 才会生效。RViz 红色只表示真实碰撞；Servo 的自碰撞/场景碰撞提前减速距离已设为其允许的最小值 0.1 mm，与 RViz 的真实碰撞判定对齐，不再因相距几毫米就报警减速，真实碰撞时仍会硬停（隔离验证：7 mm 间距姿态全程无告警，真实碰撞触发 `Collision detected, emergency stop`）。若仍出现碰撞停止，说明已经真正进入碰撞区域，请检查告警和 RViz。没有关节运动的录制在按 `6` 保存时会被拒绝并保留旧文件，同时自动结束本次录制，可直接按 `5` 重新录制（也可按 `8` 丢弃）。Servo 的奇异点阈值已按本机雅可比条件数标定（`lower_singularity_threshold=40`、`hard_stop_singularity_threshold=80`，见 `hello_moveit.cpp`）；真奇异姿态仍会硬停。不要关闭 Servo 的奇异点/碰撞/限位检查。
