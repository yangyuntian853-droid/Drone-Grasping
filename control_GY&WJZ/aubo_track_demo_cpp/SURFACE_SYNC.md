# −Y 面跟踪与速度同步模式

目标在 X–Z 平面摆动，所选侧面外法向为 −Y，工具 Z 轴朝 +Y。
目标侧面点 = 视觉估计中心 + (0,-0.03,0)。绕 Y 的摆动不会改变该面的法向。
这采用台架已知平面先验，不是从单个正方形面恢复任意三维物体姿态。

粗级以 15 Hz 的异步 IK 接近面外 80 mm 预备位置；100 mm 内且预测质量合格后
进入精级。精级不再周期求位置 IK，而用 KDL 雅可比、视觉估计速度、实际关节速度
及笛卡尔位置/朝向反馈生成连续关节参考，限制速度和加速度。
精级控制按仿真时间最高 60 Hz 调度（4 ms 物理步长下实际约 50 Hz），避免原来慢放时每仿真秒运行约 120 次决策。
对当前配置，退回门限为至少 150 mm 的自适应双阈值；失去目标保持，重新确认后恢复。

默认最终目标是速度同步，保持 80 mm 间距，不自动吸附或向内推进。
SYNC_READY 是持续状态，不是锁存成功：任一条件不满足立即失效。
需同时满足：切向误差 <12 mm、三维相对速度 <0.05 m/s、间距误差 <10 mm、
工具朝向误差 <8°、当前时刻预测 2σ <25 mm、观测新鲜，并连续保持 0.25 s。
相对速度来自视觉估计速度与实测关节速度的雅可比变换，尚不是独立真值评价。

```bash
source /opt/ros/jazzy/setup.bash
cd ~/aubo_ws
source install/setup.bash
ros2 launch aubo_track_demo grading_track_cpp.launch.py duration:=60.0
```

另开终端观察同步状态：

```bash
source /opt/ros/jazzy/setup.bash
source ~/aubo_ws/install/setup.bash
ros2 topic echo /approach/state
```

开启同步后的末段推进（依然无吸附执行）：

```bash
ros2 launch aubo_track_demo grading_track_cpp.launch.py duration:=60.0 enable_final_approach:=true
```

同步稳定后参考间距以 35 mm/s 收拢，最终保留 10 mm；未同步时暂停推进。
加入基于间隙、预测不确定度和工具边缘朝向的法向闭合速度参考上限。
这些是运动参考约束，不构成碰撞安全证明；实际约束会受雅可比阻尼、限幅、
轨迹插值和物理响应影响。没有吸盘、负压反馈或实际接触成功确认。

阶段：OBSERVE → APPROACH → MATCH_SPEED ↔ SYNC_READY。
开启最终接近后另有 SOFT_APPROACH、SUCTION_APPROACH_READY。
CSV /tmp/grading_track.csv 新增 gap_mm、tangent_mm、speed_error_mps、closing_mps、sync_ready、phase。
9 项 C++ 测试覆盖原滤波/状态机、面方向、同步驻留、无默认推进、观测失效与近面制动。
原文件备份：~/aubo_ws/surface_backup_20261205。

同步就绪单独发布到 /tracking/sync_ready（std_msgs/Bool），失败或结束立即撤销。精级只对齐面法向，释放绕工具轴的自转；使用连续、有界的关节参考与零速制动尾段。


速度同步目标单独发布 /tracking/velocity_synchronized：相对速度 <0.05 m/s，观测新鲜且当前 2σ <25 mm，连续 0.25 s。该目标与位置对齐许可分开；速度合格而位置未对齐时显示 VELOCITY_SYNCHRONIZED，仍不允许末段推进。
本版 r0 的旧距离触发伸出逻辑已由完整同步许可替代，不再仅凭进入 30 mm 自动伸出。


最终验证：9 项 C++ 用例通过，20 s RGB-D 整机仿真接受 614 帧，实际出现 4 次 VELOCITY_SYNCHRONIZED。精级速度误差中位数约 0.0546 m/s，切向误差中位数约 34.0 mm；完整 sync_ready 未触发。因此第一版已实现并验证速度目标的短时达成，尚未稳定同时达到位置和速度同步，不能声称已具备最终吸取精度。开启末段接近的完整运动过程本轮没有验证。
