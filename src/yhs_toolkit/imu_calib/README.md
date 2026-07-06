# IMU Calibration & Evaluation Tool

This is an IMU intrinsic calibration and quality evaluation tool. It calculates IMU noise parameters (Gaussian white noise and bias instability) based on the Allan variance method, and provides visualization scripts and quality assessment report generation capabilities.

This tool is primarily used to provide IMU calibration parameters (`gyr_n`, `gyr_w`, `acc_n`, `acc_w`) for VIO/LIO algorithms.

## Main Features

- **Efficient Computation**: Performs Allan variance curve fitting based on Ceres Solver.
- **Multi-dimensional Visualization**:
  - **Allan Variance Plot**: Supports units of `deg/h` (gyroscope) and `m/s²` (accelerometer), clearly showing the coincidence between measured data and the fitted curve.
  - **Noise Scatter Plot**: Supports Gaussian kernel density estimation, visually presenting the noise distribution, quantization effects, and inter-axis symmetry of raw data.
- **Automated Assessment Report**:
  - Automatically analyzes Allan curve smoothness and scatter plot symmetry.
  - Generates a quantized score from **0 to 100**.
  - Outputs HTML dashboard report, JSON data file, and TXT text report.
  - Provides specific improvement suggestions.

## Dependencies

This project has been tested on **Ubuntu 16.04 (ROS Kinetic)**.

### C++ Dependencies

- ROS Kinetic/Melodic/Noetic
- Ceres Solver
- OpenCV

### Python Dependencies (Python 2.7)

- numpy
- matplotlib
- scipy

```bash
sudo apt-get install python-numpy python-matplotlib python-scipy
```

## Usage

### Build

```bash
catkin_make # or catkin build
source devel/setup.bash
```

### Recording Data

Place the IMU **stationary** (avoid vibration) and record a ROS bag for 2~4 hours.

```bash
rosbag record /your_imu_topic -o imu_data.bag
```

> **Note**: It is recommended to power on and let the sensor stabilize for 20 minutes to reach thermal equilibrium before starting recording to avoid temperature drift effects.

### Run

Modify the topic name and save path in the `run.launch` file, then launch:

```bash
roslaunch imu_calib run.launch
```

Play back the data at 100x speed (to accelerate the computation process):

```bash
rosbag play -r 100 imu_data.bag
```

*After the program finishes, it will generate a timestamped folder at the specified path, containing `data/` (txt data) and `result/` (yaml parameters).*

### Visualization and Evaluation

Navigate to the script directory:

```bash
cd src/imu_calib/scripts
```

**Draw Allan Variance Plot**

Modify the default configuration parameters in `draw_allan.py`. Then run:

```bash
python2 draw_allan.py
```

**Draw Noise Scatter Plot**

Modify the default configuration parameters in `draw_scatter.py`. Then run:

```bash
python2 draw_scatter.py
```

**Generate Assessment Report**

Modify the default configuration parameters in `generate_report.py`. Then run:

```bash
python2 generate_report.py
```

## Output Results

```
result/.
  ├── allan_variance
  │   ├── acc_all_allan.png           # Accelerometer allan variance plot
  │   ├── acc_all_analysis.json
  │   ├── acc_analysis_summary.json
  │   ├── acc_x_allan.png
  │   ├── acc_x_analysis.json
  │   ├── acc_y_allan.png
  │   ├── acc_y_analysis.json
  │   ├── acc_z_allan.png
  │   ├── acc_z_analysis.json
  │   ├── gyr_all_allan.png           # Gyroscope allan variance plot
  │   ├── gyr_all_analysis.json
  │   ├── gyr_analysis_summary.json
  │   ├── gyr_x_allan.png
  │   ├── gyr_x_analysis.json
  │   ├── gyr_y_allan.png
  │   ├── gyr_y_analysis.json
  │   ├── gyr_z_allan.png
  │   └── gyr_z_analysis.json
  ├── imu_param.yaml                  # Calibration result
  ├── report
  │   ├── imu_calibration_report.html # HTML format assessment report
  │   ├── imu_calibration_report.json # Assessment report JSON file
  │   └── imu_calibration_report.txt  # TXT format assessment report
  └── scatter_matrix
      ├── scatter_analysis_acc.json
      ├── scatter_analysis_gyr.json
      ├── scatter_gradient_acc.png    # Accelerometer scatter plot
      └── scatter_gradient_gyr.png    # Gyroscope scatter plot
```

|         | Allan Variance | Scatter Matrix |
|---------|-----------|---------|
| Gyroscope   | ![gyr_allan](./doc/gyr_allan.png) | ![scatter_gyr](./doc/scatter_gyr.png) |
| Accelerometer | ![acc_allan](./doc/acc_allan.png) | ![scatter_acc](./doc/scatter_acc.png) |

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

| Parameter | Yaml | Symbol | Units |
|-------|------|--------|-------|
| Gyroscope White Noise | `gyr_n` | $\sigma_{g}$ | $\frac{rad}{s}\cdot\frac{1}{{\sqrt{Hz}}}$ |
| Accelerometer White Noise| `acc_n` | $\sigma_{g}$ | $\frac{m}{s^2}\cdot\frac{1}{{\sqrt{Hz}}}$ |
| Gyroscope Bias Instability | `gyr_w` | $\sigma_{bg}$ | $\frac{rad}{s}\cdot\sqrt{Hz}$ |
| Accelerometer Bias Instability | `acc_w` | $\sigma_{ba}$ | $\frac{m}{s^2}\cdot\sqrt{Hz}$ |

## Result Interpretation

### Allan Variance Plot

- **Fit Quality**: The measured curve (crosses) should highly coincide with the fitted curve (solid line).
- **Unit Explanation**: The Y-axis of the gyroscope chart is in `deg/h`. In the generated `yaml` parameter file, it has been automatically converted to standard `rad/s` and can be directly used by algorithms.

### Noise Scatter Plot

- **Ideal Shape**: Should present a circular, Gaussian distribution with high density in the center (red) and low density at the edges (blue).
- **Abnormal Shapes**:
  - **Hollow Circle**: Indicates environmental vibration.
  - **Tailing**: Indicates temperature drift.

### Assessment Report

Open the generated `imu_calibration_report.html`. You will see:

- **Comprehensive Score**: A 0-100 score based on data quality.
- **Problem Diagnosis**: Automatically detects issues like abnormal slope, poor symmetry, outliers, etc.
- **Improvement Suggestions**: Provides suggestions for identified problems.

> The evaluation report score is for reference only. For specific evaluation criteria, please refer to [Calibration Result Evaluation Guide](./doc/Calibration_Result_Evaluation_Guide_EN.md).

## References

- This project is developed and enhanced based on [GitHub: gaowenliang/imu_utils](https://github.com/gaowenliang/imu_utils).

- [Allan Variance: Noise Analysis for Gyroscopes](https://www.nxp.com.cn/docs/en/application-note/AN5087.pdf)
- [An introduction to inertial navigation](https://www.cl.cam.ac.uk/techreports/UCAM-CL-TR-696.pdf)