# Balancio Kit

This is a fork of the Balancio Kit project created by [LINAR](https://github.com/udesa-ai).

## ESP32 firmware

The `mcu` firmware balances the robot, calibrates its MPU6050, and accepts pitch PID changes over BLE. It starts with a state-feedback controller that holds position and heading. With the motors disabled, send `1`, `2` or `3` over serial to choose the LQR, the model predictive controller or the pitch PID, `E` for another state estimator, or `?` for all the commands. Hold **BOOT** until the green LED lights and release it to drive a 0.5 m square with rounded corners to the left with the model predictive controller, after 8 seconds of standing. The model predictive controller buzzes a little. A choice lasts until the next restart. BLE driving and PID tuning need the PID. On startup it flashes the red, green, and blue LEDs in sequence twice, loads the board's saved settings or the defaults in the code, and starts with the motors disabled.

A board from rev 1.1 on has a power button. Press it until the LEDs flash to switch the robot on. Hold it for a second to switch it off: the motors stop, the run is saved, and the LEDs light up. With USB connected the board stops too, but the ESP32 stays powered until the next press. These boards also measure the battery: with the motors disabled, compare the voltage in the serial output with a multimeter, then send `V` to scale the motor commands to the 7.6 V that the gains were tuned at. Send `V` again to stop. The choice is saved.

Build and upload from the repository root. Replace `<port>` with the board's serial port.

```sh
pio run -d mcu
pio run -d mcu --target upload --upload-port <port>
pio device monitor --port <port> --baud 115200 --dtr 0 --rts 0
```

The serial monitor shows the lean from upright in radians and degrees at about 10 Hz. In YAT use 115200 baud, 8 data bits, no parity, 1 stop bit, and inactive DTR and RTS. If you see `waiting for download`, release **BOOT** and press **EN/RESET**. [ESP32 boot mode guide](https://docs.espressif.com/projects/esptool/en/latest/esp32/advanced-topics/boot-mode-selection.html)

## Controllers and estimators

The balancing code is a library without hardware, `mcu/lib/balancio`. Controllers and state estimators are plugins: [derive from `Controller` or `Estimator`](mcu/lib/balancio/README.md), add it in `mcu/src/plugins/app_plugins.h`, and it is in the serial menu and in the simulator, which compares them all on 20 robots fitted to real runs:

```sh
make simulate
build/simulate tools/robots.txt all
build/simulate tools/robots.txt mpc/kalman-fitted 25 1
```

`make test` checks what decides whether the motors turn. The last command takes a controller and an estimator, 25 seconds, and a shove of 1 rad/s every 4 seconds.

## IMU calibration

With the motors disabled, send `C` over serial to start. Rest the board in 12 different orientations, including tilted and upside-down poses. Send Enter for each pose and keep the board still until it is accepted. Use one additional orientation for verification. Send `Q` at a pose prompt to cancel. Successful calibration saves the verified offsets on the ESP32 and resumes pitch monitoring. [Calibration algorithm](mcu/IMU_CALIBRATION.md)

## Pitch PID tuning

Close any other BLE controller connected to the robot. Keep the robot on its wheels with room to move. Send `3` over serial to select the PID. Start the tuner, set the robot upright, and press the hardware enable button when prompted. The script measures recovery from small, repeatable pitch commands as it tests gains around the current settings. Exceeding the tuning tilt or sustained PWM limit, losing telemetry, or canceling the session stops the motors and restores the previous gains. Keep the hardware enable button within reach.

```sh
python -m pip install bleak
python pc/pid_tuner.py --address <robot-address> --save
```

- Omit `--save` to keep verified gains only until the next reset. After a successful run, press the enable button again to resume normal balancing.
- If the robot falls during automatic tuning, the tuner pauses and skips the interrupted candidate. Set the robot upright and press the hardware enable button again to resume the search. The tuner keeps results from completed trials and waits for you to re-enable it. Use `Ctrl+C` to cancel.
- Use `--gains 700 3500 6` to test a specific P, I, and D through the same workflow. Replace the example values with the gains you want to try.
- Use `--watch` to view pitch error from vertical and motor PWM without changing gains. Install `pygame` and add `--plot` for live graphs.
- If the robot falls during the baseline test, the tuner pauses and retries the baseline after you re-enable the motors. Start from gains that can keep it near upright so the script can compare candidate settings.

For normal driving, install `pygame` and `bleak` and run `python pc/control.py`. Set the robot addresses at the top of that script.

## Motor reversals near upright

The serial output reports the PID request and the signed left and right motor PWM under `PWM req/L/R`. `flips L/R` counts sustained command reversals since boot, `battery` is its voltage (0 on board rev 1.0, which can't measure it), and `t` is the ESP32 time in milliseconds. Compare those counts and the pitch trace while balancing in place. The IMU measures chassis tilt. Measuring gear play directly requires observing wheel motion relative to the drive side. [Siemens backlash measurement guide](https://docs.tia.siemens.cloud/r/en-us/v21/using-s7-1500-motion-control-s7-1500-s7-1500t/using-s7-1500/s7-1500t-axis-functions-s7-1500-s7-1500t/axis-functions-s7-1500-s7-1500t/mechanics-s7-1500-s7-1500t/backlash-compensation-s7-1500-s7-1500t)

The firmware sends small PWM requests directly to the driver. If the robot still rocks when the motors reverse, disable the motors and send `B` in YAT to cycle the short reversal assist through 0, 4, 8, 12, and 16 PWM counts. It starts at 0 after every reset. Compare one step at a time with the same PID gains and use the smallest setting that improves the pitch trace. The boost tapers over 20 ms after a sustained reversal and applies to low motor commands while the steering command is zero. Too much compensation can itself contribute to oscillation. [Experimental study of drivetrain-friction compensation on a balancing robot](https://www.eng.yale.edu/grablab/pubs/vasudevan2013.pdf)
