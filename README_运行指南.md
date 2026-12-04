# 第三版方板搬运 · MATLAB 与 Gazebo Classic 联合仿真

Windows 上的 MATLAB 运行 3.2 关节力矩 MPC，Ubuntu 上的 Gazebo 独立计算双臂与板的运动。你需要在虚拟机正式工作区新建一个包 `~/ros_workspace/src/plate32_sim`。本目录的 `vm/plate32_sim` 就是它的完整内容。`matlab` 中两个文件只在 Windows 运行。先按《01_虚拟机逐文件写入.md》逐个录入，再按下文启动。

## 1　核实当前环境

在 Ubuntu 的新终端执行。以下命令沿用虚拟机中已经安装好的 ROS 2 Humble、Gazebo Classic 11 和既有工作区。每次新开终端都先加载环境。

```bash
source /opt/ros/humble/setup.bash
source ~/ros_workspace/install/setup.bash
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}  RMW=${RMW_IMPLEMENTATION:-default}"
ros2 pkg prefix --share elite_description
ros2 pkg prefix --share dualarm_transport
ls "$(ros2 pkg prefix --share dualarm_transport)/meshes/pgc140"
pkg-config --modversion gazebo
python3 -c "import numpy, scipy, ament_index_python"
```

本次跨机验证使用域 42 和 Fast DDS。终端 A、B 显式设置 RMW_IMPLEMENTATION，仅对本次终端有效。虚拟机交互终端的 .bashrc 原有 Cyclone DDS 配置可保留。

在这台虚拟机核实过原有的五个目录。当前 `dualarm_transport/launch/simulate_dualarm_effort.launch.py` 启动 Classic。新场景只读引用 `elite_description/meshes/ec66` 和 `dualarm_transport/meshes/pgc140`。新包不启动旧的 Python MPC、HOLD 控制器、杆模型或旧双臂 launch；新模型自身的插件统一向 12 个仿真关节施力。运行新实验应只有一套 `/plate32` 发布者和一个 MATLAB 控制端。

## 2　建包、编译及静态核验

完成逐文件录入后，在 Ubuntu 运行：

```bash
cd ~/ros_workspace
colcon list --names-only | grep '^plate32_sim$'
colcon build --packages-select plate32_sim --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 pkg executables plate32_sim
ros2 run plate32_sim start_plate.py --world-only /tmp/plate32_review.world
gz sdf -k /tmp/plate32_review.world
grep -E 'left_rigid_grasp|right_rigid_grasp|plate32_bridge|max_step_size' /tmp/plate32_review.world
```

编译末尾应有 `1 package finished`，可执行文件为 `plate32_sim start_plate.py`。生成器要成功解析全部网格、通过两侧 TCP 位置和姿态检查。生成后的 SDF 包含两个固定抓取关节、1 ms 物理步长和本包的插件绝对路径。改动 C++、Python 或模型文件后重新编译、重新 source，然后重启本实验。

## 3　Ubuntu 终端 A：启动方板和双臂

```bash
source /opt/ros/humble/setup.bash
source ~/ros_workspace/install/setup.bash
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=0
export GAZEBO_MASTER_URI=http://127.0.0.1:11482
ros2 run plate32_sim start_plate.py
```

默认是带界面的 Classic，双臂应各在板的一边，板水平、偏航 45°。终端中的 `Ready: paused` 表示插件可以收发。保持暂停，**由 MATLAB 逐拍推进**。点击播放、重置时钟或手工单步会打断当前实验的采样序号。若虚拟机图形慢，在同一位置用 `ros2 run plate32_sim start_plate.py --headless` 代替最后一条命令；两种模式使用相同的物理世界。

## 4　Ubuntu 终端 B：只读核实通信

```bash
source /opt/ros/humble/setup.bash
source ~/ros_workspace/install/setup.bash
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=0
ros2 topic list -t | grep /plate32
ros2 topic info -v /plate32/state
ros2 topic echo --once /plate32/state
```

两个话题都用标准消息 `std_msgs/msg/Float64MultiArray`，Windows 无需生成自定义 ROS 消息。状态即使在暂停时也大约每 0.2 秒重发。初始序号、仿真时间是 0，位置分量应为 (0, 0, 0.4)。包下标见第 7 节。

## 5　Windows MATLAB：先核实初态，再运行

使用 R2023b 和 Robotics System Toolbox、Optimization Toolbox、ROS Toolbox。保持现有虚拟机通信网卡设置。下面整个代码块可在 MATLAB 命令窗口分段执行。

```matlab
cd('D:\myChatGPT\Transport3\3.2Gazebo\matlab')
check = run_gazebo32(0,42)             % 只接收并核对，不推进
smoke = run_gazebo32(0.10,42)          % 五拍；读取返回的 completed、simulated_s
assert(smoke.completed,'%s',smoke.stopReason)
plot_gazebo32(smoke.file)
```

五拍完成后 Gazebo 停在 0.100 s。要从同一初态运行论文的完整实验，在终端 A 按 Ctrl+C 结束**这个新进程**，等它退出，在同一终端重新执行第 3 节最后的启动命令，看到新的 `Ready: paused` 后运行：

```matlab
report = run_gazebo32(20,42);
assert(report.completed,'%s',report.stopReason)
disp(report)
plot_gazebo32(report.file)
```

20 s 对应 1000 次求解、1001 个实际状态。计算过程按墙钟可能持续数分钟。结束后仿真自动停在 20.000 s，仍可观察最终姿态。在终端 A 按 Ctrl+C 正常退出。每次试验的 MAT 文件按时间戳写入 `matlab/results`。中途主动中断 MATLAB 时，Gazebo 做完已经接收的那一拍即停；重启本实验世界后再从零开始。程序捕获的求解或通信异常会写出已确认拍数及 stopReason。MATLAB 工程不在默认相邻位置时，可把 `3.2[MPC修改]` 的绝对路径作为第三个参数传入。

## 6　如何对照论文和现有 MATLAB

| 项目 | 新实验的实现位置与含义 |
|---|---|
| 式（16）、（18）至（23） | Windows 直接调用相邻 3.2 工程原有 `jointDynamics`、`eulerStep`、`solveJointMPC`。状态依序为左 q、左 dq、右 q、右 dq，优化绝对力矩，实际只发送首列。 |
| 参考与权重 | `planarPose` 按世界轴生成 60 s anchored 曲线，实验取前 20 s；采样 0.02 s、预测 5 步，Q=P=1000I、R=0.01I，每拍限幅变化为 0.36 N·m。静态等分负载力矩作为首拍变化率基准。 |
| 独立物理对象 | Gazebo ODE 在重力下积分相同 URDF 的惯量和关节，板的质量 0.15 kg，边长 0.30 m、厚 0.01 m。使用固定基座、固定夹指开度和两端刚性约束。两个腕部和各自掌部是同一组合刚体。 |
| 场景的简化 | 从已经抓好的 q0 开始，不模拟靠近、闭指、摩擦接触或碰撞；世界中的网格用于外观。固定链的质量和惯量都计入。仿真轴摩擦及阻尼取零，对齐 3.2 名义动力学。 |
| Gazebo 的关节零点 | 以 q0 装配初态，Gazebo 铰链读数为相对位移，限位也作同一偏移。插件回传 q=q0+相对位移。图中板位姿、速度从 Gazebo 的板 link 独立读取。 |
| 计时 | `timing_s` 的三行分别为 QP、含构建预测模型的 MATLAB 控制时间、命令到确认的通信与步进墙钟时间。三行单位为 s。物理时间来自状态包。 |

`report.completed` 只表示走完了请求时长。查看 `report.peakXYZ_mm`、`rmsXYZ_mm`、`peakAngle_deg` 和 `peakActualViolation` 判断表现。实际超限量 9 项的顺序见主程序。MAT 文件 `log.oneStepError` 两行为相同力矩下的预测对实测的位置差（m）、转角差（rad）；`predictedClosure` 和 `measuredClosure` 四行分别为两臂恢复的板位置、转角、线速度、角速度差。Gazebo 求解器内部约束修正与原 MATLAB 对象的显式关节投影属于不同实现。本实验记录实测闭链残差。

## 7　核对收发协议

以下均为 MATLAB 的 1 起始下标，数组连续，左臂关节 1–6 在前、右臂 1–6 在后。

| 话题 | 下标 | 数据 |
|---|---|---|
| /plate32/command | 1、2、3:14 | 世界会话号、请求的下一拍序号、12 个绝对力矩 N·m |
| /plate32/state | 1:3 | 会话号、已完成拍数、Gazebo 仿真时间 s |
| 同上 | 4:15、16:27 | 两臂 q（rad）、dq（rad/s） |
| 同上 | 28:30、31:34 | 板质心世界位置 m、世界姿态单位四元数 wxyz |
| 同上 | 35:37、38:40 | 板的世界线速度 m/s、物理角速度 rad/s |
| 同上 | 41:52 | 刚完成该拍的力矩命令回显 N·m；初始全零 |

世界暂停等待命令。每条新命令在 20 个连续 1 ms 子步上施加同一组力矩，随后回传结果。同一会话和序号只推进一次。QP 计算期间物理时间静止。需查 API 时可对照 [Gazebo Classic World::Step 源码](https://github.com/gazebosim/gazebo/blob/gazebo11/gazebo/physics/World.cc) 和 [MATLAB ROS 2 receive](https://www.mathworks.com/help/ros/ref/ros2subscriber.receive.html)。

## 8　故障定位

| 现象 | 检查 |
|---|---|
| 找不到 mesh | 在已 source 原工作区的终端重新执行第 1 节。报错打印缺失的具体文件；核对原安装目录及文件名大小写。 |
| Gazebo 已 Ready，MATLAB 首包超时 | 先在 Ubuntu 终端 B 查状态。核对 MATLAB 第二参数与 Ubuntu 的 ROS_DOMAIN_ID 一致、ROS_LOCALHOST_ONLY=0，并沿用此前验证成功的 VMware 虚拟网卡、DDS 发现与防火墙配置。 |
| GUI 点击播放后报告时钟错误 | 退出此次新场景，按第 3、5 节重新开始。 |
| MATLAB 提示已经步进或会话变化 | 先确认只有一个 `/plate32/state` 发布者，按 Ctrl+C 结束该实验，重启同一个场景，再运行 MATLAB。 |
| 控制器在某步不可行 | 打开返回的 MAT，核对最后确认的两臂 q、dq、板姿态和实际超限量，查看 stopReason。应使用本次 Gazebo 的实测结果评估；纯 MATLAB 仿真的误差数字只用于基线对照。 |

## 9　本机 20 s 联调记录

Windows MATLAB R2023b 实际连接了 Ubuntu Gazebo Classic 11.10.2 的无窗口服务端，域号为 42。MATLAB 收到 1001 个采样状态和全部 1000 拍回执。实测时钟间隔均为 0.020 s，12 路回显力矩逐拍与发送值一致。虚拟机正式源码目录留给手工录入。

| 指标 | 本次 Gazebo 实测 |
|---|---:|
| 三维位置误差峰值 / 均方根 / 20 s 末值 | 0.330287 / 0.249148 / 0.179584 mm |
| 姿态误差角峰值 | 0.028548° |
| 20 s 实际板质心（世界系） | (0.09948471, −0.00493795, 0.40013850) m |
| 最大关节力矩占限幅比例 | 22.5801% |
| 九类实测约束最大超限量 | 各项均为 0 |
| 同一力矩下一步位置预测误差峰值 | 0.041906 mm |
| QP / 完整控制计算 / 通信与步进耗时中位数 | 0.2224 / 696.50 / 25.97 ms |

可直接查看 matlab/results/verified_20s.png，或在 Windows 的 matlab 子目录运行 `plot_gazebo32(fullfile(pwd,'results','verified_20s.mat'))` 重画。上述数据来自无窗口验证；带界面入口共用同一个场景生成器和插件，GUI 渲染未在本轮检查。
