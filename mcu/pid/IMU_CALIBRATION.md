# Multi-position IMU calibration

The main firmware pauses its DMP angle estimation during manual calibration and reads the MPU6050 at ±2 g and ±250 degrees/s. Calibration starts from the offset register values read at startup, before applying the configured offsets. Each pose uses 200 raw readings spaced about 5 ms apart. The firmware rejects a pose if any accelerometer axis spans more than 0.05 g or any gyroscope axis spans more than 3 degrees/s during sampling. Accepted poses must differ from one another by at least 0.25 g in the measured acceleration vector.

## Accelerometer sphere fit

Gravity produces a vector with approximately constant magnitude in each stationary pose. With a constant bias, the pose averages lie on a sphere centered at the bias vector. This model estimates additive bias and assumes similar scale across the axes. [STMicroelectronics application note DT0059](https://www.st.com/resource/en/design_tip/dt0059-ellipsoid-or-sphere-fitting-for-sensor-calibration-stmicroelectronics.pdf)

The sketch subtracts the mean pose from each of the 12 accelerometer averages. For the resulting centered vectors `q`, it solves `mean(q qᵀ) · d = mean(q |q|²) / 2` by Gaussian elimination with partial pivoting. The bias is the mean pose plus `d`. Small pivots indicate inadequate coverage in three dimensions. The sketch also checks that the fitted radius is within 0.10 g of 1 g and that the RMS radial error is at most 0.035 g.

## Gyroscope bias and register values

The gyroscope bias is the arithmetic mean of the raw gyro readings from all accepted stationary poses. The angular rate in those poses is approximately zero. [Tedaldi et al., multi-position IMU calibration](https://albertopretto.altervista.org/papers/tpm_icra2014.pdf)

The measured biases describe the remaining error with the initial offset registers in place. The sketch converts each bias into a correction and adds it to the corresponding initial register value. One register unit corresponds to 8 accelerometer output counts or 4 gyro output counts in the selected ranges. Accelerometer corrections are rounded to an even register delta to preserve the temperature compensation bit.

## Verification

The firmware samples a distinct pose before and after writing the computed offsets. It checks register readback, acceleration magnitude within 0.06 g of 1 g, and angular rate magnitude at most 1 degree/s. It also checks that the corrected acceleration agrees within 0.04 g with the original pose reading minus the fitted bias. When verification passes, the firmware reloads the DMP with the new offsets and saves them to ESP32 flash. On failure or cancellation, it reloads the DMP with the previous offsets. The motors remain disabled throughout the procedure.

The original single-position Balancio sketch was based on Jeff Rowberg's MPU6050 example and Robert R. Fenichel's offset finder.
