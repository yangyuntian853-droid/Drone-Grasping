# AUBO 实机持续跟踪控制器（独立初版）

新目录内的全部算法与接口代码为 C++17。未修改原 WSL 工作区、cpp_upgrade、SDK 或桌面 vision。
没有连接控制柜，没有上电、松刹车或发送运动指令。

该程序不是固定轨迹演示：持续接受真实视觉目标，执行粗/精分级、−Y 侧面跟随与速度同步，直到取消或故障。
默认保持面外 80 mm，不触发吸盘、不做最后贴合。速度同步与完整接近就绪分别记录。
这版侧重真实 SDK 接口与运行生命周期适配，没有修复之前诊断出的速度预测滞后。

## 读取的本地 SDK

根目录是 `C:/Users/AW/Desktop/aubo_sdk-0.17.1-Win64+5610bc0/aubo_sdk-0.17.1-Win64+5610bc0`。

| 已读取 | 使用信息 |
|---|---|
| `share/example/c++/example_servoj.cpp` | RPC 30004、RTDE 30010、Script 30002；示例实际采用 RTDE 寄存器与控制器 Lua 的 5 ms 循环 |
| `example_startup.cpp` | 上电、松刹车、Running 状态；本程序不调用 poweron/startup/poweroff |
| `example_rtde.cpp` | setTopic/subscribe、R1 字段、回调解析顺序 |
| `example_math.cpp`、`include/aubo/math.h` | RPY 与四元数、坐标变换接口 |
| `include/aubo_sdk/rpc.h` | connect/login、请求超时、断开 |
| `include/aubo_sdk/rtde.h` | 反馈订阅、输出字段查询 |
| `include/aubo/robot/motion_control.h` | servoJoint、followJoint、speedJoint、stopJoint |
| `robot_state.h` | TCP 位姿、关节位置/速度、模式、安全状态 |
| `robot_config.h` | 实际位置/速度/加速度限位、当前 TCP 偏移 |
| `robot_algorithm.h` | SDK FK/IK 返回 tuple<vector<double>, int> |
| `runtime_machine.h`、`type_def.h` | 运行时 start/stop/getStatus 与状态枚举 |
| SDK CMake 导出文件与示例 CMake | 实际导入目标是 `aubo_sdk::aubo_sdk`，Win64 .lib/.dll |

没有套用新版 SDK 中本地头文件不存在的 enableServoMode/setServoMode 接口。
本版采用 SDK 暴露的 RPC servoJoint，20 ms 周期；不声称它与官方 Lua/RTDE 5 ms 后端性能相同。
0.17.1 SDK 与现场控制器固件的匹配、直接 RPC 伺服的准备条件必须由现场联调确认。
新版本在线文档仅作补充，以此版本本地头文件和实际控制器返回值为准。

## 接线与准备

电脑通常通过有线以太网连接控制柜所在网络，目标是控制器 IP，不应直接假设示教屏 IP 就是服务地址。
根据示教器显示的控制器地址配置同网段、无冲突的电脑地址；不要覆盖原网卡设置或猜测 IP。
本程序读取端口为 RPC 30004 与 RTDE 30010；所选后端不上传脚本，不使用 30002。
按现场控制器版本设置远程控制权限，使用示教器手动完成准备、检查 TCP/负载、解除制动。
跟踪入口要求 Running/Normal、安全限位内、无其他运行时、机器人静止。
手动将正确标定的 TCP 朝 +Y，置于视觉目标预备点 150 mm 内；软件没有全局避障规划。
模式启动后只拥有自己启动的运行时；拒绝接管正在运行的其他程序。
软件 stopJoint 为尽力停止，网络中断时无法保证返回成功，不能代替控制柜安全回路与现场急停。

## 构建：Windows x64 + MSVC

此机仅找到 MSYS2 g++，未找到 MSVC/Windows CMake。不能用 MinGW 的 C++ ABI 链接 MSVC SDK 后声称兼容。
已用 g++ 完成 SDK 头文件语法检查，控制核心离线测试可独立运行；**实机 exe 尚未完成 MSVC 链接**。
在安装带 C++ 工作负载、Windows SDK 和 CMake 的 VS 2022/Build Tools 后，打开 x64 Native Tools 命令行：

```powershell
cd E:\gazebo\wsl\ubuntu24\aubo_real_control
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 -DCMAKE_PREFIX_PATH="C:/Users/AW/Desktop/aubo_sdk-0.17.1-Win64+5610bc0/aubo_sdk-0.17.1-Win64+5610bc0"
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

生成 `build/Release/aubo_control.exe`，CMake 自动复制 SDK DLL。SDK 可能另需对应的 VC 运行库。
Linux SDK 必须另用官方同版本 Linux 包，本目录不会拿 Windows DLL 给 WSL 使用。

## 操作入口

先复制配置并填现场数据，尤其 IP、getRobotNames 对应的名字、TCP、真实工作空间和对象尺寸。
示例中的空间数值仅为格式示例，不能直接当作实机工作空间。`calibrated false` 阻止跟踪。

```powershell
Copy-Item controller.example.conf controller.conf
$env:AUBO_USER = '填写账号'
# 在 PowerShell 安全读取口令，避免把口令写入文件或命令历史文本
$credential = Get-Credential -UserName $env:AUBO_USER -Message 'AUBO controller credentials'
$env:AUBO_PASSWORD = $credential.GetNetworkCredential().Password
.\build\Release\aubo_control.exe inspect controller.conf
```

inspect 只查询连接、当前关节状态、真实限位和 TCP，不发运动指令。
按实际 TCP 填好 expected_tcp，并完成相机、基座、负载和工作空间配置后，将 calibrated 改为 true。
然后启动已接好真实相机的视觉生产者，再运行：

```powershell
.\build\Release\aubo_control.exe track controller.conf --execute
# Ctrl+C 取消；本次进程按 stopJoint → 自己拥有的 runtime stop → disconnect 退出
Remove-Item Env:AUBO_PASSWORD
```

跟踪没有演示时长，不读预录轨迹，也不自动返回 home。没有有效输入时最多等待 30 s；
运行中观测超龄、反馈过期、IK/SDK 错误、模式变化、越界或周期超时，退出该次会话，需重新启动。

## 真实视觉输入协议

UDP 只绑定 `127.0.0.1:55001`，每包一行 ASCII：

```text
TARGET_V1 sequence capture_unix_seconds x y z vx vy vz sigma nx ny nz
```

位置和速度必须位于**真实机器人基坐标系**，单位 m、m/s，sigma 为位置标准差（m），
法向为对象所选侧面的外法向 `(0,-1,0)`。p 为对象中心，侧面点由 target_half 沿 −Y 偏移。
capture_unix_seconds 是采集时间，不是发送时间；使用电脑同一时钟域，并在源端做好硬件时间戳换算。
连续递增序号与采集时间；拒绝非有限、乱序、错误法向和过期数据。启动需六帧有效观测。
本程序不直接使用 Gazebo 的 /vision/target，也不接受未知相机坐标系。
真实 D405 图像采集、手眼标定和观测发布器尚未接入，不能凭此代码声称已实现实机视觉闭环。
已有预测器应在视觉端产生 p/v/sigma；这里只做相同的恒速度延迟外推，不把这个外推称为已修复预测滞后。

## 实机后端与限制

RTDE 50 Hz 记录 q/TCP/robot_mode/safety_mode/runtime_state，用接收时间作新鲜度检查；
TCP 速度为相邻反馈的主机时间差分，精度会受网络抖动影响，后续应对接控制器采样时间和速度反馈。
控制循环使用 steady_clock 20 ms，IK 走 RPC；计算超过 18 ms 或总周期超过预算立即停止。
Windows 通用系统与 RPC 不提供硬实时保证，因此该后端用于首次低速联调，不是已经验收的实时伺服产品。
物理关节限位与最大速度/加速度查询自实际控制器，联调缩放默认 0.1，另限制到 0.3 rad/s 和 1 rad/s²。
位置/朝向使用当前真实 TCP，检查其 +Z 已朝 +Y 后保持原 RPY，未强制套用仿真法兰偏移。
不更改控制器 TCP、负载、网络参数、安全配置、I/O 或电机状态。
使用 SDK IK 替代仿真 KDL 雅可比执行适配，跟踪算法框架不升级；数值行为需用实机反馈重新整定。
没有真空控制、负压密封确认、碰撞规划、自动退离或实机验证记录。

## 离线验证与文件

```powershell
.\core_tests.exe
```

6 项离线测试通过，检查观测格式、TCP 法向、双阈值滞回、速度同步驻留、禁止仅凭接近判定同步、软件关节速度/加速度限制。
`src/main.cpp` 已对本地 0.17.1 头文件通过 g++ -fsyntax-only。未链接/运行 SDK 程序，未连接任何设备。
日志 `aubo_control.csv` 输出模式、视觉年龄、间隙、切向误差、速度误差、同步与周期时间。

补充官方资料：[ServoJ](https://docs.aubo-robotics.cn/aubo_sdk_docs/zh/guide_sdk/7_servoj_func_test.html)、
[TCP 位姿定义](https://docs.aubo-robotics.cn/arcs_api/en/group__RobotState.html)。
