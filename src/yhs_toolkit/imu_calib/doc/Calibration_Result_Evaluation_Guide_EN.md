# Calibration Result Evaluation Guide

## 0 Preface

**IMU** intrinsic calibration is fundamental for running high-precision SLAM systems. However, a successful calibration run that generates results does not guarantee that those results are usable. Incorrect calibration parameters can cause localization system drift, initialization failure, or even trajectory divergence.

To ensure the validity of calibration parameters, we need to evaluate visualization results from both the **frequency domain** and **time domain** perspectives. This guide will instruct you on reading and analyzing the following two types of charts:

- **Allan Variance Plot**: Describes the IMU's long-term stability, white noise level, and bias instability. This is the core basis for evaluating the accuracy of calibration parameters.
- **Scatter Plot**: Describes the distribution pattern and quantization characteristics of raw IMU data. This serves as an auxiliary tool for checking hardware status and recording environment.

---

## 1 Evaluating the Allan Variance Plot

Judging the quality of calibration results via the Allan variance plot primarily involves two dimensions:

- **Whether the calibration was successful** (how well the fitted curve matches the measured data).
- **The inherent performance of the IMU sensor** (lower curve values are better).

The detailed criteria are as follows:

---

### 1.1 Judging "Whether the Calibration was Successful"

Compare the **cross marks (Meas, measured)** and the **solid line (Sim, fitted)** in the plot.

- **Ideal State**:
  - The solid line (Sim) passes almost perfectly through the center of the cross marks (Meas), or they are highly coincident. This indicates that the noise parameters (Q, N, B, K, R) calculated by the calibration program can very accurately describe the physical characteristics of this IMU.

- **Non-Ideal State**:
  - If the solid line and the cross marks are **far apart** (e.g., the line is above and the crosses are below), the calibration calculation diverged or is incorrect.
  - If the shape of the cross marks is very odd (e.g., contains many large peaks and valleys) while the solid line is a smooth curve, it indicates severe interference during data acquisition (vibration, temperature changes). This calibration data is invalid.

---

### 1.2 Judging "How Good the Sensor Performance Is"

Assuming a good fit from step one, now examine the position and shape of the curve. The Allan variance plot typically exhibits a **"U" shape** or **"V" shape** (or just the left half of a descending line).

#### 1.2.1 Examining the "Left Descending Slope" (White Noise / Angle Random Walk)

On the left side of the chart (for small $\tau$, e.g., 0.1s ~ 10s), the curve usually descends with a slope of -0.5.
- **What it represents**: **Gaussian White Noise**. In the YAML results, this corresponds to `gyr_n` (unit: rad/s/√Hz) or `acc_n`.
- **How to judge**:
  - The **lower** the curve, the smaller the white noise and the higher the sensor accuracy.
  - The value at approximately $\tau = 1$ is roughly the magnitude of this noise.
  - **Impact**: White noise determines the integration error over short periods. If this value is too large, VIO/LIO algorithms will "drift" even when stationary due to noise.

#### 1.2.2 Examining the "Bottom Valley" (Bias Instability)

The lowest point of the chart, or where the curve begins to flatten.
- **What it represents**: **Bias Instability**. In the YAML results, this corresponds to `gyr_w` (unit: rad/s²/√Hz or rad/s) or `acc_w`.
- **How to judge**:
  - This is the **most critical** metric for evaluating IMU quality.
  - The **lower** the valley, the more stable the IMU's bias is, and the less it drifts over time.
  - The farther to the right the time $\tau$ corresponding to the valley bottom is, the longer the stable period.
  - **Impact**: This value determines the cumulative error of a SLAM system after long-term operation. High-end gyroscopes have very low and very wide valleys.

#### 1.2.3 Examining the "Right Ascending Slope" (Rate Random Walk)

On the right side of the chart (for large $\tau$, e.g., > 100s), the curve starts to rise.
- **What it represents**: **Rate Random Walk**. Usually caused by temperature changes, sensor aging, or low-frequency noise from internal electronic components.
- **Note**: Since calibration time is typically only 2-4 hours, the right-side ascent may not be obvious, or the data ends before it starts rising. This is normal.

---

### 1.3 Common Case Analyses

#### Example A: Perfect Curve

- **Shape**: Like a smooth "bowl bottom."
- **Features**: Straight descent on the left, gentle transition in the middle, slow rise on the right. Sim line and Meas points completely coincide.
- **Conclusion**: **Calibration is very successful, sensor quality is normal.**

#### Example B: Only the Left Half (Continuously Descending)

- **Shape**: A diagonal line plunging to the bottom right, with no flattening trend.
- **Features**: Indicates insufficient acquisition time, or the sensor's Bias Instability is extremely low (which is good).
- **Conclusion**: **Calibration is usable**. In this case, take the rightmost point as the Bias Instability value. Although it might be overestimated, it is conservative and safe for VIO/LIO.

#### Example C: Curve with "Spikes" or "Waves"

- **Features**: Measured data points (Meas) fluctuate up and down, are not smooth, forming sine waves or sharp peaks.
- **Causes**:
  - **Vibration**: The machine is shaking, or other objects nearby are vibrating.
  - **Temperature Drift**: The IMU was just powered on during calibration, and its temperature was rising rapidly, causing the Bias to change dramatically.

- **Conclusion**: **Calibration failed, recommended to redo**.
  - **Corrective Action**: Let the IMU power on and stabilize for 20 minutes to reach thermal equilibrium before recording data; ensure it is placed on a stable floor or table.

#### Example D: Fitted Line and Data Points Do Not Coincide

- **Features**: The data points form one line, and the fitted line runs parallel above or below it.
- **Causes**: The optimization algorithm fell into a local optimum, or there are gaps/packet loss in the data.
- **Conclusion**: **Results are not credible**. Check the ROS bag for frame drops.

---

### 1.4 Summary: How to Interpret the Generated Images

- **Check the Fit**:
  - See if the **Sim (solid line)** closely follows the **Meas (crosses)** for the red, green, and blue curve pairs. If yes, the calibration parameters are usable.
- **Read the Values (Estimate)**:
  - Look at the Y-axis value corresponding to the lowest point of the curve.
  - Consumer-grade IMU:
    - Gyr Bias Instability is typically in the order of $10^{0}$ to $10^{2}$ deg/h.
    - Acc Bias Instability is typically in the order of $10^{-3}$ to $10^{-2}$ m/s².
  - Industrial-grade IMU:
    - Values are 1-2 orders of magnitude lower than above.
    - Gyr Bias Instability is typically in the order of $10^{-2}$ to $10^{0}$ deg/h.
    - Acc Bias Instability is typically in the order of $10^{-5}$ to $10^{-4}$ m/s².
- **Check Consistency**:
  - The curves for the X, Y, and Z axes should be relatively close. If one axis is significantly higher than the others (e.g., 10 times higher), that axis may be damaged or have installation issues.
- **Summary in One Sentence**:
  - **Better fit is better coincidence, lower curve is better, wider valley is better, no spikes or waves is good.**

---

## 2 Evaluating the Scatter Plot

Judging the quality of raw IMU data via the scatter plot primarily involves three dimensions:

- **Noise Distribution Characteristics** (whether they conform to the Gaussian distribution assumption).
- **Measurement Resolution Limitation** (whether quantization effects exist).
- **Environmental Interference and Drift** (whether vibration or temperature drift exists).

The detailed criteria are as follows:

---

### 2.1 Judging "Noise Distribution Characteristics"

Observe the shape of point clusters and the color gradient.

- **Ideal State**:
  - **Shape**: Presents a perfect **circle** (XY, YZ, XZ planes should all approximate circles).
  - **Density**: The central area is warmest (red/yellow) with the highest density; colors gradually become cooler (blue/purple) towards the periphery, with density decreasing.
  - **Meaning**: This indicates the noise perfectly conforms to a **Gaussian White Noise** distribution. Most SLAM algorithms assume Gaussian noise; such data is most favored by algorithms.

- **Non-Ideal State**:
  - **Shape**: Shows a clear **ellipse** or **elongated shape**. This indicates inconsistent noise levels between two axes or uncalibrated coupling between them.
  - **Multiple Peaks**: If there are two or more bright centers (red points), the data is bimodal, possibly due to sensor malfunction or periodic electromagnetic interference.

---

### 2.2 Judging "Measurement Resolution Limitation"

Directly observe the raw data points.

- **Obvious Quantization**:
  - **Feature**: Data points are arranged in a clear **grid pattern**, **stripe pattern**, or the entire plot only has a few scattered "crosses" or "dot matrices".
  - **Cause**: The sensor's resolution (LSB) is insufficient, or the true physical noise in a static state is less than 1 LSB. The data can only jump between a few fixed digital values (e.g., 0.001, 0.002).
  - **Conclusion**: This is **normal**. Although not aesthetically pleasing, it does not indicate sensor damage.

- **High Resolution**:
  - **Feature**: Even when zoomed in, the points appear as a cloud without a distinct grid feeling.
  - **Conclusion**: Indicates the sensor uses high-precision ADC, or its internal noise is large enough to "drown out" the quantization steps.

---

### 2.3 Judging "Environmental Interference and Drift"

Observe the edge morphology and overall trend of the scatter plot.

- **Temperature Drift**:
  - **Feature**: The graph is not circular but has a long tail like a **comet**; or the central high-density area is elongated.
  - **Cause**: The IMU temperature was increasing during data recording, causing the Bias to change continuously.
  - **Recommendation**: Power on and let it stabilize for 20 minutes to reach thermal equilibrium, then re-record.

- **Environmental Vibration**:
  - **Feature**: The graph presents a **hollow circle**, or the overall range is abnormally large.
  - **Cause**: There was vibration in the environment during data acquisition, or the IMU was placed unsupported.
  - **Recommendation**: The IMU must be firmly fixed to a stationary plane.

---

### 2.4 Common Case Analyses

#### Example A: Perfect "Heat Cluster"
- **Appearance**: Like a glowing sun or a round cloud of mist. Red in the center, blue at the edges, with smooth transitions.
- **Conclusion**: **Excellent data quality**. Clean noise, conforms to Gaussian distribution, no drift, no vibration.

#### Example B: Sparse "Checkerboard"
- **Appearance**: Very few points, arranged in neat crosses or a nine-square grid.
- **Conclusion**: **This is normal**. This is a typical digital quantization effect. As long as the Allan variance plot is normal, this data is still usable.

#### Example C: Tailed "Comet"
- **Appearance**: Very dense at one end, with a tail extending from the other end.
- **Conclusion**: **Bias is drifting**. This data can fool algorithms into thinking the machine is moving slowly. **Unusable, need to re-record** (wait for thermal equilibrium).

#### Example D: Flattened "Pancake"
- **Appearance**: Narrow in the X-axis direction, wide in the Y-axis direction (or a slanted ellipse).
- **Conclusion**: **Inconsistent axial performance**. Possibly the Y-axis is damaged, or the Y-axis is subjected to directional vibration interference. Check hardware mounting.

---

### 2.5 Summary: How to Interpret the Generated Images

- **Overall Impression**:
  - If you see **3 relatively round clusters** (XY, YZ, XZ), it indicates good consistency across the IMU's three axes.
- **Check the Range**:
  - Look at the coordinate axis values.
  - **Gyroscope**: For stationary state, a scatter distribution range within $\pm 0.005$ rad/s is excellent; if above $\pm 0.02$ rad/s, the noise is relatively high.
  - **Accelerometer**: For stationary state, a distribution range within $\pm 0.05$ m/s² is excellent.
- **Check the Center**:
  - The reddest (highest density) area should be close to the coordinate origin (0,0). If it deviates from the origin, the mean-removed Bias is relatively large.
- **Summary in One Sentence**:
  - **Round is better than flat, a red center is better than hollow, concentrated is better than scattered, no tail is better than having a tail.**

---

## 3 Comprehensive Evaluation

### 3.1 Evaluation Weighting

When judging whether a calibration result is usable, please follow this weighting distribution:

- **Allan Variance Plot (Weight 80%)**:
  This is the **absolute standard** for determining whether the four parameters `gyr_n`, `gyr_w`, `acc_n`, `acc_w` in the YAML file are accurate. As long as the fitted line and measured line in the Allan variance plot have high coincidence and the curve shape is normal, these calibration parameters can be used.
- **Scatter Plot (Weight 20%)**:
  It is mainly used for troubleshooting. If the Allan variance plot is abnormal (e.g., a spiky curve), we need to check the scatter plot to confirm the presence of environmental vibration, temperature drift, or sensor failure.

### 3.2 Evaluation Decision Process

1.  **Check the Fit**: Do Sim and Meas coincide in the Allan variance plot?
  - No -> **Recalibrate directly**.
  - Yes -> Proceed to next step.
2.  **Check the Environment**: Does the scatter plot show "tailing" (temperature drift) or "hollow" (vibration)?
  - Yes -> **Recommend recalibration** (stabilize longer, secure better).
  - No -> Proceed to next step.
3.  **Check the Values**: Is the lowest point value in the Allan variance plot within a reasonable range?
  - Yes -> **Calibration successful, parameters usable**.