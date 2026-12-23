# Drone-Grasping：机械臂控制分支

本分支 `aubo_control` 保留当前 D405 与 AUBO i16 实机抓取控制及其依赖，入口见 [d405_pick_control](d405_pick_control/README.md)。

## 移动板仅跟随

[连续滚动区域 MPC](d405_pick_control/README.md)使用自适应预测与双频 ServoJ，在标定接触位上方约 80 mm 跟随。该档禁止写入 IO。运行入口在 [software 分支](https://github.com/yangyuntian853-droid/Drone-Grasping/tree/software)，视觉和标定在 [vision 分支](https://github.com/yangyuntian853-droid/Drone-Grasping/tree/vision/d405_hardware_vision)。

## 当前内容

- `d405_pick_control/capture_sim/pick_control.py`：固定板抓取、移动板抓取、预测拦截与实时跟随，以及轨迹和关节参考检查。
- `github_follow.py`、`moving_board.py`：粗细分级跟随、目标运动估计和悬停预测。
- 控制柜 SDK/RPC、独立反馈、数字 IO、相机、手眼标定与视觉依赖。
- `d405_pick_control/tests/`：使用模拟反馈的离线回归测试。

完整网页、启动入口和现场配置见 [software 分支](https://github.com/yangyuntian853-droid/Drone-Grasping/tree/software)。视觉与标定归档见 [vision 分支](https://github.com/yangyuntian853-droid/Drone-Grasping/tree/vision/d405_hardware_vision)。MPC 基座补偿仿真见 [base_compensation 分支](https://github.com/yangyuntian853-droid/Drone-Grasping/tree/base_compensation)。

## 预测跟随

`intercept` 入口预测候选悬停点，再转为实时速度跟随，保持约 80 mm 法向间隙，低于 55 mm 中断，不写入 IO。`moving` 入口单独负责移动板吸取。

执行端每 60 ms 检查并发送关节参考，保留逆解连续性、关节平滑、反馈过期和距离检查。预测跟随不属于 MPC；MPC 实验在独立的基座补偿分支。

## 启动与验证

本分支是控制模块归档，完整监控网页按 [software 分支启动说明](https://github.com/yangyuntian853-droid/Drone-Grasping/blob/software/README.md) 启动。实机标定和现场配置保留在现场电脑，不随本次清理变更。

从 `d405_pick_control` 目录运行离线测试：

```powershell
python -m pip install -r requirements.txt pytest==9.2.0
python -m pytest -q
```

## 历史代码

已清理早期未完成的 C++ 实机原型、重复 ROS 模型、Gazebo 跟踪 demo、旧诊断数据和本分支独立的 AuboSim 演示封装。清理前版本保留在 Git 历史提交 `78ae868`，可按需取回。当前实机控制算法及参数没有在本次清理中修改。
