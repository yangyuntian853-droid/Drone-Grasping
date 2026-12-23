# D405 实机视觉与手眼标定

这个目录归档腕部 D405 的 RGB-D 采集、AprilTag 36h11 ID 0 检测、深度平面姿态估计和 AUBO 手眼标定。原 `capture_sim/` 中的 MuJoCo 视觉、仿真和视点搜索保留原有入口。

| 文件 | 用途 |
| --- | --- |
| `capture_sim/d405.py` | 深度和彩色对齐、相机探测、标签图生成、实测观测记录 |
| `capture_sim/vision.py`、`capture_sim/pick_vision.py` | 标签角点、深度约束姿态、抓取参考重建 |
| `capture_sim/handeye.py`、`capture_sim/aubo_calibration.py` | 法兰反馈插值、静态取样和手眼外参求解 |
| `capture_sim/aubo_target.py` | 将曝光时刻的目标观测转换到机械臂基座坐标，可输出 `TARGET_V1` |

## 自适应预测与悬停跟随

[AdaptiveForecast](capture_sim/adaptive_mpc.py)接收 [MovingBoard](capture_sim/moving_board.py) 的带曝光时间的估计，对平移和转动分别加权。拟合变差时减小预测提前量。只向规划器提供过滤后的副本，原始速度检查和图像时间戳保持独立。仅跟随时可以按控制档指定速度上限，近距离判断和默认阈值仍沿用原值。

执行 `python -m pytest -q tests/test_moving_vision.py tests/test_adaptive_forecast.py` 可离线验证预测、异常值和时间戳。

## 静抓动视觉与预测

[位姿解算](capture_sim/pick_vision.py)支持通过 `refine_ambiguous=True` 对近正视标签的两组 IPPE 候选分别优化。两解一致且通过角点和深度校验时使用优化结果。移动板模式还会根据标签倾角将内部深度换算到中心，减小单点噪声。

[MovingBoard 和 HoverIntercept](capture_sim/moving_board.py)接收按曝光时间对齐的基座坐标系观测。每帧包含时间戳、标定吸取位的 4×4 变换、板面向外法线和中心深度，使用秒与米。估速使用近 420 ms 的样本。悬停预测评估未来 120 至 700 ms 的候选位姿，预测不会更新观测时间戳。

本目录可用 `python -m pytest -q tests` 运行姿态、深度、异常值和预测测试，需先安装依赖与 pytest。完整的相机同步和机械臂执行见 [software 分支](https://github.com/yangyuntian853-droid/Drone-Grasping/tree/software)。

## 安装与采集

在本目录使用 Windows 上的 Python 3.12。打印标签后将命令里的 60 改为实际黑框边长，单位 mm。

```powershell
python -m pip install -r requirements.txt
python -m capture_sim.d405 marker
python -m capture_sim.d405 probe
python -m capture_sim.d405 observe --tag-mm 60
python -m capture_sim.aubo_calibration --help
python -m capture_sim.aubo_target --help
```

机械臂联调、完整标定步骤和网页入口见 [软件分支文档](https://github.com/yangyuntian853-droid/Drone-Grasping/tree/software)。本机采集内容默认写入 `outputs/`。
