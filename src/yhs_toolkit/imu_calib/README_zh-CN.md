# IMU Calibration & Evaluation Tool

这是一个 IMU 内参标定与质量评估工具。基于 Allan 方差法计算 IMU 的噪声参数（高斯白噪声与零偏不稳定性），并提供了可视化脚本和质量评估报告生成功能。

该工具主要用于为 VIO/LIO 算法提供 IMU 标定参数 (`gyr_n`, `gyr_w`, `acc_n`, `acc_w`)。

## 主要功能

- **高效计算**：基于 Ceres Solver 进行 Allan 方差曲线拟合。
- **多维度可视化**：
  - **Allan 方差图**：支持 `deg/h` (陀螺仪) 和 `m/s²` (加速度计) 单位，清晰展示实测数据与拟合曲线的重合度。
  - **噪声散点图**：支持高斯核密度估计，直观展示原始数据的噪声分布、量化效应及轴间对称性。
- **自动化评估报告**：
  - 自动分析 Allan 曲线平滑度和散点图对称性。
  - 生成 **0-100 分** 的量化评分。
  - 输出 HTML 仪表盘报告、JSON 数据文件及 TXT 文本报告。
  - 提供具体的改进建议。

## 依赖项

该项目在 **Ubuntu 16.04 (ROS Kinetic)** 下测试通过。

### C++ 依赖

- ROS Kinetic/Melodic/Noetic
- Ceres Solver
- OpenCV

### Python 依赖 (Python 2.7)

- numpy
- matplotlib
- scipy

```bash
sudo apt-get install python-numpy python-matplotlib python-scipy
```

## 使用步骤

### 编译

```bash
catkin_make # or catkin build
source devel/setup.bash
```

### 录制数据

将 IMU **静止放置**（避免震动），录制 2~4 小时的 ROS bag。

```bash
rosbag record /your_imu_topic -o imu_data.bag
```

> **注意**：建议通电静置 20 分钟待传感器热平衡后再开始录制，以避免温漂影响。

### 运行

修改 `run.launch` 文件中的话题名和保存路径，然后启动：

```bash
roslaunch imu_calib run.launch
```

以 100 倍速回放数据（加速计算过程）：

```bash
rosbag play -r 100 imu_data.bag
```

*程序结束后，会在设定路径下生成带有时间戳的文件夹，包含 `data/` (txt数据) 和 `result/` (yaml参数)。*

### 可视化与评估

进入脚本目录：

```bash
cd src/imu_calib/scripts
```

**绘制 Allan 方差图**

修改 `draw_allan.py` 中的默认配置参数。然后运行：

```bash
python2 draw_allan.py
```

**绘制噪声散点图**

修改 `draw_scatter.py` 中的默认配置参数。然后运行：

```bash
python2 draw_scatter.py
```

**生成评估报告**

修改 `generate_report.py` 中的默认配置参数。然后运行：

```bash
python2 generate_report.py
```

## 输出结果

```
result/.
  ├── allan_variance
  │   ├── acc_all_allan.png           # 加速度计 allan 方差图
  │   ├── acc_all_analysis.json
  │   ├── acc_analysis_summary.json
  │   ├── acc_x_allan.png
  │   ├── acc_x_analysis.json
  │   ├── acc_y_allan.png
  │   ├── acc_y_analysis.json
  │   ├── acc_z_allan.png
  │   ├── acc_z_analysis.json
  │   ├── gyr_all_allan.png           # 陀螺仪 allan 方差图
  │   ├── gyr_all_analysis.json
  │   ├── gyr_analysis_summary.json
  │   ├── gyr_x_allan.png
  │   ├── gyr_x_analysis.json
  │   ├── gyr_y_allan.png
  │   ├── gyr_y_analysis.json
  │   ├── gyr_z_allan.png
  │   └── gyr_z_analysis.json
  ├── imu_param.yaml                  # 标定结果
  ├── report
  │   ├── imu_calibration_report.html # HTML 格式评估报告
  │   ├── imu_calibration_report.json # 评估报告 JSON 文件
  │   └── imu_calibration_report.txt  # TXT 格式评估报告
  └── scatter_matrix
      ├── scatter_analysis_acc.json
      ├── scatter_analysis_gyr.json
      ├── scatter_gradient_acc.png    # 加速度计散点图
      └── scatter_gradient_gyr.png    # 陀螺仪散点图
```

|         | Allan 方差 | 散点矩阵 |
|---------|-----------|---------|
| 陀螺仪   | ![gyr_allan](./doc/gyr_allan.png) | ![scatter_gyr](./doc/scatter_gyr.png) |
| 加速度计 | ![acc_allan](./doc/acc_allan.png) | ![scatter_acc](./doc/scatter_acc.png) |

```yaml
%YAML:1.0
---
type: IMU
name: MY_IMU
Gyr:
   unit: " rad/s"
   avg:
      gyr_n: 4.1892545352283962e-04
      gyr_w: 1.7685230556854641e-06
   x:
      gyr_n: 6.4015841398381505e-04
      gyr_w: 2.7238709182063601e-06
   y:
      gyr_n: 3.2456174099382268e-04
      gyr_w: 1.0108242974745528e-06
   z:
      gyr_n: 2.9205620559088119e-04
      gyr_w: 1.5708739513754795e-06
Acc:
   unit: " m/s^2"
   avg:
      acc_n: 1.5342938979308713e-02
      acc_w: 2.5871441015063080e-04
   x:
      acc_n: 1.2899846940481009e-02
      acc_w: 2.4079158516825946e-04
   y:
      acc_n: 1.5194181614115922e-02
      acc_w: 1.3541483494270372e-04
   z:
      acc_n: 1.7934788383329212e-02
      acc_w: 3.9993681034092917e-04
```

| Param | Yaml | Symbol | Units |
|-------|------|--------|-------|
| Gyroscope White Noise | `gyr_n` | $\sigma_{g}$ | $\frac{rad}{s}\cdot\frac{1}{{\sqrt{Hz}}}$ |
| Accelerometer White Noise| `acc_n` | $\sigma_{g}$ | $\frac{m}{s^2}\cdot\frac{1}{{\sqrt{Hz}}}$ |
| Gyroscope Bias Instability | `gyr_w` | $\sigma_{bg}$ | $\frac{rad}{s}\cdot\sqrt{Hz}$ |
| Accelerometer Bias Instability | `acc_w` | $\sigma_{ba}$ | $\frac{m}{s^2}\cdot\sqrt{Hz}$ |

## 结果解读

### Allan 方差图

- **拟合效果**：实测曲线（十字）应与拟合曲线（实线）高度重合。
- **单位说明**：陀螺仪图表 Y 轴为 `deg/h`，在生成的 `yaml` 参数文件中已自动转换为标准 `rad/s`，可直接用于算法。

### 噪声散点图

- **理想形态**：应呈现圆形、中心密度高（红色）、边缘密度低（蓝色）的高斯分布。
- **异常形态**：
  - **空心圆**：存在环境震动。
  - **拖尾**：存在温度漂移。

### 评估报告

打开生成的 `imu_calibration_report.html`，您将看到：

- **综合评分**：基于数据质量的 0-100 打分。
- **问题诊断**：自动检测斜率异常、对称性差、离群点等问题。
- **改进建议**：针对发现的问题给出建议。

> 评估报告得分结果仅作参考，具体评估标准请参阅  [标定结果评估指南](./doc/Calibration_Result_Evaluation_Guide_CN.md)。

## 参考

- 本项目基于 [GitHub: gaowenliang/imu_utils](https://github.com/gaowenliang/imu_utils) 进行开发和增强。

- [Allan Variance: Noise Analysis forGyroscopes](https://www.nxp.com.cn/docs/en/application-note/AN5087.pdf)
- [An introduction to inertial navigation](https://www.cl.cam.ac.uk/techreports/UCAM-CL-TR-696.pdf)

