# D405 实机视觉与手眼标定

这个目录归档腕部 D405 的 RGB-D 采集、AprilTag 36h11 ID 0 检测、深度平面姿态估计和 AUBO 手眼标定。原 `capture_sim/` 中的 MuJoCo 视觉、仿真和视点搜索保留原有入口。

| 文件 | 用途 |
| --- | --- |
| `capture_sim/d405.py` | 深度和彩色对齐、相机探测、标签图生成、实测观测记录 |
| `capture_sim/vision.py`、`capture_sim/pick_vision.py` | 标签角点、深度约束姿态、抓取参考重建 |
| `capture_sim/handeye.py`、`capture_sim/aubo_calibration.py` | 法兰反馈插值、静态取样和手眼外参求解 |
| `capture_sim/aubo_target.py` | 将曝光时刻的目标观测转换到机械臂基座坐标，可输出 `TARGET_V1` |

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
