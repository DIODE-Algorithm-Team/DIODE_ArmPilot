# 键盘动作录制与回放（v27.1.3 调试）

串口暂不参与本功能，不需要手机操作录制或回放。

- **未连接真机（mock）**：录制 MoveIt Servo 通过安全检查后，发给所选手臂关节控制器的关节命令，作为虚拟运动。
- **真机模式**：仍然录制 `/joint_states` 的实际关节反馈，不拿命令冒充实际到位。

文件用 `source: servo_command` / `feedback` 区分来源。原始键盘末端目标如果被 Servo 拒绝、没有发给控制器，就不会被当作关节运动记录。

## 启动

先正常退出自己正在运行的旧节点，再编译；已经运行的进程不会自动加载新参数。不要同时运行两个 demo 或两个录制节点。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select diode_arm_teleop_app robot_moveit_core robot_moveit_config --symlink-install
source install/setup.bash
```

终端 1：启动 mock 机械臂，显式授权本次调试回放：

```bash
source install/setup.bash
ros2 launch robot_moveit_config demo.launch.py \
  hardware_plugin:=mock_components/GenericSystem \
  recording_execute_enabled:=true
```

`demo.launch.py` 根据 `hardware_plugin` 自动选择录制来源：仅 `mock_components/GenericSystem` 使用命令录制并允许回放命令轨迹；其他插件使用实际反馈，且不允许执行命令来源文件。，启动本身不会运动。

终端 2：启动键盘控制（不需要打开手机网页）：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run diode_arm_teleop_app ar_teleop_node --ros-args -p teleop_mode:=keyboard
```

默认右臂 `arm1`。左臂需在终端 1 加 `recording_arm:=arm0`，终端 2 加 `-p arm:=arm0`。两端控制臂不一致时录制/回放请求会被拒绝。

## 键盘操作

在**终端 2**按键，不需要输入命令或每次按回车：

| 按键 | 功能 |
| --- | --- |
| `5` | 开始录制 |
| `1` / `2` / `3` + 方向键 | 和以前一样控制 X / Y / Z，边移动边录制 |
| `6` | 停止录制并保存；验证和写盘成功才替换旧文件 |
| `7`，再在 3 秒内按 `Enter` | 确认回放一次；其他按键或超时取消确认 |
| `8` | 请求停止执行；如果正在录制则丢弃本次内容，保留旧文件 |
| `h` | 显示按键说明 |

先退出 J0 和手机方向标定模式，再录制。录制期间不占用遥控控制权。回放前松开方向键并等机械臂停稳。

回放会重新读取当前位置，规划到录制起点、检查碰撞，再播放一次，**停在录制终点**，不自动返回、不无限循环。终端的“已接受”不是运动已完成；最终结果看 `/semi_auto/status`。`8` 是软件停止，不替代硬件急停。

## 命令录制如何处理时间

mock 命令按关节目标的时间进行线性插值，约 20 Hz 采样；松开键盘后的停顿会记录成保持同一位置，而不是把下一段运动摊进整个停顿。录制前已经收到的命令也用于确定虚拟起点；没有命令时以当前反馈初始化。这是**命令参考轨迹的近似**，不声称复现电机动力学或控制器的插值算法。

虚拟状态只供录制使用，不伪造 `/joint_states`，不改变 Servo 的反馈或安全检查。回放仍检查真实/仿真控制器反馈；如果控制器反馈没有随执行更新，会中止，不能靠命令值假装执行成功。

## 单独启动录制节点（可选）

仅当 demo 设置了 `use_recording:=false`，没有录制节点时使用；所连 `hello_moveit` 须支持自动控制互锁：

```bash
# 仅 mock 调试：明确授权 mock 命令录制和回放
ros2 launch robot_moveit_config semi_auto.launch.py \
  arm:=arm1 record_source:=servo_command allow_command_replay:=true execute_enabled:=true
# 真机：保留默认 record_source:=feedback，不能选择 servo_command 冒充硬件状态
```

旧文件未标 `source` 时按反馈录制兼容。**命令来源文件默认不能执行**；须同时选择命令来源并显式授权 mock 回放。接入真机时应使用 demo 自动选择的反馈来源，重新示教，不直接复用 mock 文件。

## 当前边界和安全行为

- 只录制所选单臂 **7 个关节**，不含 J0、另一臂、夹爪。录制和回放时这些其他关节须保持参考位置。
- 每臂一个文件：`~/.config/diode_arm_teleop_app/motion_arm1.json`（左臂 `motion_arm0.json`）。可用 `recording_file` 指定其他路径。旧的全零文件不会自动变成有效动作，须重新录制。停止录制时若整段没有关节变化，会拒绝保存并保留旧文件，同时自动清除录制状态，可以直接按 `5` 重新录制；先检查 Servo 是否因奇异点/碰撞/限位停机（碰撞提前减速距离已降至最小值 0.1 mm，与 RViz 实际碰撞判定对齐，真实碰撞仍硬停）。
- 最长 10 分钟 / 12000 帧。两种模式都要求新鲜完整的关节反馈；采样中断超过 250 ms、非法数值、过大跳变会导致录制失败。失败/未完成录制不覆盖旧文件，并自动清除本次录制状态。
- 回放使用保守的限速/限加速度重定时：整段连续运动按运动块平滑后统一时间缩放，不再在每个采样点停一下；保持停顿结构且不加速播放，**不承诺与示教等速**，短动作可能变慢。`recording_speed` / `recording_acceleration`（默认 0.2，范围 `(0, 0.5]`）可调整限速。静止文件不能执行。
- 每次回放重新规划接入路径并检查全机器人碰撞；检查是离散采样，不是连续碰撞证明。执行失败、场景变化、反馈失效或停止时不自动续播或返回。
- 回放期间锁定键盘运动、手机与 J0；键盘终端会打印 `acquiring/planning/validating/approach/playback/done` 等阶段，按 `8` 可请求停止并等待状态确认；结束后手机保持暂停，下一次键盘位移从实际末端重新同步。
- 心跳丢失会请求取消并保持遥控锁定；未确认停稳不自动解锁。真机须有独立急停/看门狗；未做实机验证。

## 终端查看状态 / 手动调用服务

```bash
ros2 topic echo /semi_auto/status --once --full-length
ros2 service call /semi_auto/record_start std_srvs/srv/Trigger '{}'
ros2 service call /semi_auto/record_stop std_srvs/srv/Trigger '{}'
ros2 service call /semi_auto/replay std_srvs/srv/Trigger '{}'
ros2 service call /semi_auto/stop std_srvs/srv/Trigger '{}'
```

手动调用 `replay` 会直接申请执行，不经过键盘的 Enter 确认。`preview` 仅规划和检查，不发送运动指令。早期四阶段原路返回试验保留在 `/semi_auto/run`；键盘回放不调用它。已有手机接口保留兼容，但上述操作完全不依赖手机。
