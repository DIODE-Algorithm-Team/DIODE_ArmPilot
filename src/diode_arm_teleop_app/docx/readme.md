1. 终端 1：ros2 launch robot_moveit_config demo.launch.py
2. 终端 2：ros2 run diode_arm_teleop_app ar_teleop_node --ros-args -p teleop_mode:=keyboard
3. 在终端 2按 1、2、3 选择 X/Y/Z，再按 ←/→ 调整位置；按 s 切换步长，按 p 查看当前坐标。
4. 每次调整后等机械臂完成当前动作再继续输入，避免目标排队。若要用手机姿态控制朝向，再打开节点打印的 HTTPS 地址并点“开始”。

# 可选：旧版 ARPose App（浏览器模式无需安装/配置此 App）

连接手机
1. 查电脑 IP（手机和电脑必须同一 Wi-Fi，192开头的是本机虚拟地址）：
hostname -I
10.201.196.20
https://10.201.196.20:8443/
2. 打开 ARPose → 右上角设置（扳手）：
   - IP Address：电脑的局域网 IP
   - Port：8765
   - Robot Profile：选 OMX Arm（只有 OMX/PIPER 才会强制按 clutch，且 Home 姿态默认单位四元数）
   - Home / Limits / Scale 改成下面这台机器人的值

┌───────────────────────┬────────────────────┐
│         项目          │       建议值       │
├───────────────────────┼────────────────────┤
│ Home X / Y / Z        │ -0.40 / 0.0 / 1.20 │
├───────────────────────┼────────────────────┤
│ Home 四元数 (x,y,z,w) │ 0, 0, 0, 1         │
├───────────────────────┼────────────────────┤
│ X 下限 / 上限         │ -0.45 / -0.30      │
├───────────────────────┼────────────────────┤
│ Y 下限 / 上限         │ -0.10 / 0.10       │
├───────────────────────┼────────────────────┤
│ Z 下限 / 上限         │ 1.15 / 1.25        │
├───────────────────────┼────────────────────┤
│ Motion Scale          │ 1.0                │
└───────────────────────┴────────────────────┘

先在这个小盒子里试，确认方向和手感后，再逐步放大到 X[-0.50,-0.20]、Y[-0.20,0.20]、Z[1.10,1.35]。记住：这台臂的可达范围是绕肩点 (-0.148,-0.033,1.422) 半径 ≤0.5 m，z 低于约 1.0 m 一定够不到。

环境依赖
sudo apt install python3-websockets        # 版本 10.4，节点已兼容
python3 -c "import websockets; print(websockets.__version__)"


# 键盘位置模式（手机只提供姿态，位置用键盘调）

终端 2 改成：

ros2 run diode_arm_teleop_app ar_teleop_node --ros-args -p teleop_mode:=keyboard

按键：
  1 / 2 / 3        选择 X / Y / Z 轴
  ← / →            当前轴 减小 / 增大 一个步长（↑/↓ 也可以）
  s                循环步长 5 / 10 / 20 / 50 / 100 mm
  p                打印当前轴、步长、位置、姿态（这是目标，不是实测位置）
  r                将目标位置/姿态重新同步到实际末端，不发送运动指令
  Ctrl-C           退出

说明：
- 键盘位置无需手机输入：忽略手机/网页的位置，只使用电脑键盘即可移动；手机/浏览器只在你需要改变末端姿态时才需要。
- 启动时先锁定末端当前位姿，不会因默认单位四元数而自动旋转；第一次按键后才发送 MoveIt 目标。
- 位置起点优先取 TF 里 A1_J7 的当前位姿；取不到则用 keyboard_start_x/y/z
  （默认 -0.40 / 0.0 / 1.20），所以建议先起机器人再起本节点。
- 活动范围默认 X[-0.55, 0.00]、Y[-0.35, 0.30]、Z[1.05, 1.75]，
  可以用 keyboard_min_x / keyboard_max_x ... 覆盖。
- 必须在真实终端里运行（节点会打开 /dev/tty），nohup / 后台 / 服务里键盘无效。
- 手机端建议选 Mobile Robot 配置（不按 clutch 也持续发姿态）；继续用 OMX 的话，
  要按住 clutch 才能更新姿态，松开后沿用最后一次姿态。
- 每按一次键，目标位置立即更新；/arm0/targetpose 默认最多 5 Hz（间隔 0.2 s），不再等待停稳。
  距离死区默认 5 mm、姿态死区默认 1°；键盘默认步长 10 mm，执行器只保留最新待处理目标。
  目标刷新率不是实际到位频率，机械臂仍需完成当前规划/执行。


# 手机端零安装：浏览器姿态页面

keyboard 模式默认会在 8443 端口起一个 HTTPS 页面（不需要装任何 App）：

ros2 run diode_arm_teleop_app ar_teleop_node --ros-args -p teleop_mode:=keyboard

手机操作：
1. 手机连到和电脑同一个 Wi-Fi/热点；
2. 电脑上 `hostname -I` 查 IP（例如 10.206.199.114）；
3. 手机 Chrome 打开 `https://<IP>:8443/`；
4. 自签名证书警告 → “高级” → “继续前往”（只需一次）；
5. 页面点“开始”，如果弹出运动传感器权限就允许；
6. 保持页面在前台（页面会申请屏幕常亮），手机竖直握持。

页面只读取手机姿态（deviceorientation），不访问相机、不需要标定平面/原点；
位置仍然在电脑键盘上用 1/2/3 + ←/→ 调。

常用参数：
  -p web_ui:=false                 关闭网页（keyboard 模式默认开启）
  -p web_port:=8443                网页/姿态端口
  -p web_cert_dir:=~/.cache/ar_teleop_web   自签名证书位置
  -p web_cert_regen:=true          电脑 IP 变了以后重新生成证书
  -p web_orientation_map_qx:=...   姿态坐标映射，默认沿用 ARPose 的
                                   (0.707,0,-0.707,0)；方向不对时调这里
                                   （例如映射改成 0,0,0,1 就是不额外旋转）

注意：
- 浏览器要求 HTTPS 才提供 deviceorientation，所以必须用 https://，证书是自签名的。
- 如果页面一直“等待传感器数据”：确认是 https、已允许传感器、浏览器为 Chrome/Edge；
  部分浏览器/系统会禁用网页传感器。
- “重新对准”会把当前手机姿态作为新的零位；机器人起来、摆好姿态后再点一次。

# 手机姿态已收到，但实际末端没有跟随

`MoveIt target sent` 只表示目标消息已发出。先确认 RViz MotionPlanning 的橙色目标球
随手机输入移动，再观察实际 TF 和关节状态；两者分别代表目标状态与机器人状态。
当前手臂由 MoveIt Servo 连续跟踪，不再等待整段 plan/execute。若目标不动，按 `r`
同步实际末端并重新对准手机；若 Servo 报碰撞、奇异点或关节限位保护，停止输入，
待关节状态稳定后再从小步目标开始。目标超出控制器范围时会拒绝，不能据此断言全局不可达。

输入停止或手机断开后，桥接会停止续发，Servo 在命令超时后平滑停止。`r` 不会清除已执行的目标，
也不是急停；出现异常时使用机器人硬件急停和现场安全流程。当前已在 mock 仿真验证，
实际手机网络和实机响应仍需独立测量。


# 手臂连续跟随：MoveIt Servo

当前手臂已从每目标一次 plan/execute 改为 MoveIt Servo：输入只保留最新位姿，
Servo 以 100 Hz 生成短时域关节轨迹，经执行器检查后送至 ros2_control。
不会等上一整段规划完成后再处理下一目标；J0 仍使用独立、碰撞检查的单关节规划。

- 手机/键盘目标桥接默认最多 5 Hz，Servo 控制器输出为 100 Hz；两者不是同一个频率。
- 默认不停稳等待，启动时只同步实际末端，不自行发送手臂运动。
- 初次触发的姿态/位置死区默认 1° / 5 mm。已经开始跟随时，活跃手机输入会维持目标心跳，
  即使姿态没变；输入停止后不永久续发。
- 每条 Servo 位姿命令使用接收时间戳，不通过重新盖章使旧输入无限续命；
  Servo 命令超时为 0.35 s，适配器另行检查输入与关节反馈新鲜度。
- 保留 Servo 碰撞检查、奇异点减速/停车和关节限位。发送到控制器前还检查轨迹格式、
  数值、关节范围、相对当前单关节幅度（最多 0.2 rad）及未来轨迹时域（最多 0.25 s）。
- 目标位置相对实际末端超过 `max_target_translation`（默认 0.30 m）时拒绝；
  这是 gross-jump 拒绝门限，不是允许一次跨越障碍，也不是旧版 60 mm 分段规划限制。
- `teleop_velocity_scaling` 默认 0.8，必须在 (0, 1] 内，仍受模型关节限制约束。
  旧版 `max_target_rotation`、`max_joint_excursion`、`max_joint_travel`、
  `enable_local_ptp_recovery` 不再控制手臂 Servo。旧启动接口中的
  `teleop_acceleration_scaling` 也不再控制手臂 Servo；不要按旧版参数解释当前行为。

**起步姿态：** 默认全伸直位形可能触发 hard singularity stop，此时不会靠继续累计键盘/手机目标
强行脱离。先停止遥操作输入，在 RViz 中通过碰撞检查的 Plan/Execute 到合适的弯曲姿态，
等执行完毕再按 `r` 同步实际末端、在手机网页重新对准，然后从小位移/小角度开始。
不要同时用 RViz Execute 和遥操作。测试脚本里的弯曲姿态准备只用于隔离 mock，
没有为遥操作加入自动摆姿态动作，也没有关闭碰撞/奇异点保护。

失败不等于机械上绝对不可达：Servo 是局部跟随，不会像全局规划器一样绕障碍寻找另一条路。
若出现碰撞/限位/奇异点提示，停止输入，待关节稳定后重新选择起点与小步目标；
不能把 RViz 橙色目标变化当作机器人已经到位，也不能把它当作可执行路径的证明。

隔离 mock 已测：三轴各 5 mm、5° 旋转、20 Hz 变化目标下连续约 100 Hz 输出，
停止输入停车、NaN/大跳跃拒绝、J0 互锁与旧目标不重放。
实际 PTY 键盘还验证了三轴各 10 mm、HTTPS 和 ARPose WebSocket 保持姿态及断流停车。
这些是有限仿真案例，不是全工作空间成功率、手机传感器/无线网络延迟或实机验证。

# 底部电机 J0 单独角度遥控

使用同一个键盘终端，不需要另开遥控程序；更新后须重启 demo 和遥控节点：
```bash
# 终端 1（mock 仿真）
source install/setup.bash
ros2 launch robot_moveit_config demo.launch.py
# 终端 2（真实交互终端）
source install/setup.bash
ros2 run diode_arm_teleop_app ar_teleop_node --ros-args -p teleop_mode:=keyboard
```

- `4`：申请进入 J0 角度模式。看到 `[J0] angle mode` 后才可发角度；进入时不主动运动，目标取实际角度。
- `→` / `↑`：增加目标角度；`←` / `↓`：减小目标角度。默认每次 1°。
- `s`：J0 模式的角度步长在 1° / 2° / 5°间循环，与 XYZ 位移步长独立。
- `p`：显示 J0 实际角度、目标角度、步长、反馈是否新鲜。发出请求不是执行成功，需看实际角度或执行器日志。
- `0`：请求回到模型零位；不是回零标定，也不是急停。离零超过 10°时不执行，先用方向键分段接近零。
- `1` / `2` / `3`：申请退出 J0 模式并切回 X / Y / Z。成功后自动同步实际末端位置和姿态；手机输入继续锁定，保持手机静止，在网页点重新对准后才恢复（ARPose App 则重对准/clutch 后再按 `r` 确认恢复）。
- `r`：仍是同步末端实际位姿，不会退出 J0 模式或取消正在执行的轨迹。
- `Ctrl-C`：退出遥控终端；不是急停，已经接受的轨迹可能继续执行。

模式互锁：进入/退出需要执行器服务确认，若显示 busy，等待当前运动结束后重按模式键。
申请切换时立即暂停桥接向手臂发目标；J0 模式下手机姿态不会驱动手臂。
执行器也拒绝错误模式的目标，切换时丢弃上一模式未执行目标，且串行执行双臂/J0 遥操作轨迹。
退出后若 TF 同步失败则保持暂停，重新按 1/2/3 重试。该互锁仅覆盖本 hello_moveit 执行器，
不覆盖 RViz 的 Execute、直接发送控制器 action、或其他程序；不要与这些运动入口同时操作。

J0 是双臂共用的上游关节，转动它会带动两条手臂和两个末端改变空间位姿，
并不会补偿保持夹爪原地不动；正负方向以模型 J0 轴为准，不预设为左右/顺逆时针。
为保守起步，遥控限制为模型零位 ±30°，单个目标距离实际角度最多 10°，
J0 速度/加速度缩放固定为 0.15，独立于手臂的 0.8；这不是硬件允许范围的认证。
通过独立 MoveIt `j0` 规划组、OMPL 单关节规划与 `j0_controller` 执行；不需要末端 IK，
只接受单调的起点到目标角度路径，绕行会被拒绝。保留模型碰撞检查、
关节限位及轨迹连续性校验。只完成 mock 仿真验证前，不应直接用于实机。

ROS 接口（弧度，不是度；仅向已确认的 J0 模式发送）：
- `/teleop/j0_mode`：`std_srvs/srv/SetBool`，true 进入，false 退出。
- `/teleop/j0_active`：锁存的 `std_msgs/msg/Bool` 模式状态。
- `/j0/target_angle`：`std_msgs/msg/Float64`，绝对模型角度。
- `/joint_states`：实际 J0 位置；控制器 action 为 `/j0_controller/follow_joint_trajectory`。

可复现的集成检查（确认只有 mock；脚本会发送运动）：
```bash
ROS_DOMAIN_ID=49 ros2 launch robot_moveit_config demo.launch.py use_rviz:=false
# 另一个 source 后的终端
ROS_DOMAIN_ID=49 python3 src/robot_moveit_core/test/check_j0_teleop.py
```
手臂 Servo 与 RViz 目标球检查使用 RViz mock：
```bash
ROS_DOMAIN_ID=49 ros2 launch robot_moveit_config demo.launch.py use_rviz:=true
# 另一个 source 后的终端
ROS_DOMAIN_ID=49 python3 src/robot_moveit_core/test/check_servo_teleop.py --require-rviz
# 顺序运行：真实 PTY 键盘 + HTTPS + ARPose WebSocket + 实际 RViz 目标
ROS_DOMAIN_ID=49 python3 src/robot_moveit_core/test/check_j0_teleop.py --require-rviz
```
不启动 RViz 时，可用 `check_j0_teleop.py --with-servo` 测试完整输入链路而跳过 RViz 断言。
测试先确认 domain 49 与 mock 插件，再以碰撞检查的 PTP 准备非奇异起点；脚本会发送运动，
只能在专门的 mock 实例使用，不要与其他遥操作/RViz Execute 同时运行。

本轮真实 PTY 键盘和 HTTPS/WebSocket 手机集成回归在隔离 mock 中通过：J0 角度序列、三轴键盘、
手机保持姿态、断流停车、Servo 连续输出和实际 RViz 交互目标均有对应状态断言。

# 手机手臂目标的 RViz 交互目标

手臂目标通过 RViz MotionPlanning 的 InteractiveMarker `POSE_UPDATE` 反馈更新橙色交互目标球，
与用户拖动规划球使用同一反馈通道。该反馈只改变 RViz 的目标状态，不代表机器人已经到位；
实际关节运动由 MoveIt Servo 和控制器反馈体现。已在隔离 mock 中通过
`/rviz_moveit_motion_planning_display/robot_interaction_interactive_marker_topic/get_interactive_markers`
确认 `EE:goal_A1_J7` 的位置随 5 mm 输入改变约 5 mm。该实现不启用 RViz 外部 plan/execute 控制。
