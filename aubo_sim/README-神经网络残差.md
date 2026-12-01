# 岭回归与神经网络残差预测

此前实验使用 `control_method:=jacobian predict_method:=ridge_nn` 启用小型残差网络。当前默认启动使用岭回归与雅可比反馈前馈补偿，神经网络实验数据作为研究记录保留。

```bash
source /opt/ros/jazzy/setup.bash
source ~/aubo_ws/install/setup.bash
ros2 launch aubo_sim aubo_gazebo.launch.py wave:=true compensate:=true \
  wave_mode:=multisine heave:=0.242 roll:=0.194 pitch:=0.192 period:=6.0 \
  sensor_delay_ms:=30 cmd_delay_ms:=10 control_method:=jacobian predict_method:=ridge_nn
```

## 模型与公式

保留原来的 50 Hz、12 阶在线 RidgeVAR。网络使用 NumPy 在 CPU 上推理，网络层为 39 → 64（tanh）→ 15，共 3535 个可训练参数。15 个输出分为五组，分别预测 20、50、100、150、200 ms 的三轴残差。

状态为 `y=[升沉,横摇,纵摇]`。对于每个预测步长 h，输入特征由最近 12 个重采样状态和当前岭回归预测组成。

```
x_h = [vec((历史状态 - 最新状态) / 滚动标准差),
       (岭回归预测_h - 最新状态) / 滚动标准差]     # 36 + 3 = 39 维
u_h = (x_h - 训练特征均值) / 训练特征标准差
f(u_h) = tanh(u_h W1 + b1) W2 + b2
r_h = 滚动标准差 × 验证集混合权重_h × clip(f(u_h)的第h组, -0.25, 0.25)
最终预测_h = 岭回归预测_h + r_h
```

各轴独立标准化。特征归一化后限制在 ±8 内。训练使用未来状态与岭回归预测的差作为标签，损失为标准化残差 MSE，并加入权重 L2 正则化。使用 Adam 训练全部网络权重，按验证集误差选择最佳轮次和各轴混合权重。

运行中只进行前向推理，网络权重固定。控制器的测量延迟、前馈、关节限位和运动学均沿用已验证实现。模型加载失败会记录告警并回退到岭回归。数据不足、预测步长为零或超过 200 ms 时使用岭回归。网格内的残差按时间线性插值，零时刻残差固定为零。

## 数据划分与复现

- 合成训练数据使用种子 100–111，验证使用 200–203，测试使用 300–303。每条记录长度约 40 秒，周期为 4–9 秒，覆盖不规则谱和三频波，以及三轴不同相位。合成观测经过带噪声的高度/IMU 融合模型。
- Gazebo 训练记录位于 `data/residual/train_actual20.npz` 和 `train_irregular.npz`，来自种子 7 的不同波形。
- Gazebo 验证记录位于 `data/residual/validation_seed43.npz`，周期为 5.2 秒，种子 43。整段记录用于验证。
- 闭环独立测试使用种子 71、周期 5.7 秒，未参与训练或模型选择。

特征只包含预测时刻已获得的状态。未来解析真值或已记录的平台真值只用于离线训练标签和误差统计。训练、验证和测试按整段记录划分。

从源码目录重新训练使用以下命令，依赖 Python 3 与 NumPy。

```bash
cd ~/aubo_ws/src/aubo_sim
OPENBLAS_NUM_THREADS=1 python3 scripts/train_residual.py \
  --recording data/residual/train_actual20.npz \
  --recording data/residual/train_irregular.npz \
  --validation-recording data/residual/validation_seed43.npz \
  --output /tmp/residual_mlp.npz --report /tmp/residual_training.json
```

使用 `residual_model_path:=/tmp/residual_mlp.npz` 可加载重新训练的权重。

## 当前验证结果

合成测试集的 50 ms 升沉预测 RMSE 从 2.70 mm 降至 2.36 mm。150–200 ms 升沉预测仍有退化，因此当前权重需要继续扩充海况覆盖。合成测试详情保存在 `models/training_report.json`。

20 cm / 10° 三频工况中，岭回归与混合模型的位置 RMSE 分别约为 2.60 mm 与 3.63 mm，峰值分别约为 7.11 mm 与 10.22 mm。姿态 RMSE 分别约为 0.112° 与 0.065°。这组海况曾用于网络训练，结果只能用于检查训练工况闭环行为。

独立种子 71、周期 5.7 秒的不规则海况中，岭回归与混合模型的位置 RMSE 分别为 1.29 mm 和 1.62 mm，峰值分别为 3.47 mm 和 6.98 mm。姿态 RMSE 分别为 0.036° 和 0.029°，实时因子均约为 0.99。当前网络在这组测试中改善了姿态误差，同时增大了位置误差。闭环统计文件位于 `docs/residual_metrics/`。

网络已完成接入，可以选择和复现。当前权重的性能随海况和评价指标变化，默认使用岭回归。所有闭环数据均为 i16 仿真结果，统计模拟时间 16–40 秒，传感器延迟 30 ms、指令延迟 10 ms。
