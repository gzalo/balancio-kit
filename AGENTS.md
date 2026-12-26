# Balancio Kit

This fork of LINAR's Balancio Kit contains firmware for a self-balancing ESP32 robot with an MPU6050 and two Python BLE clients.

## Entry points

- `mcu/pid/` is the PlatformIO project for the `esp32dev` board. `src/main.cpp` starts the hardware, tests the RGB LED channels, and runs the nominal 100 Hz control loop paced by `src/timer.cpp`. It balances with `include/balance.h` by default. Send `Q` over serial with the motors disabled to switch to the pitch PID, which uses `PID_v1.h`.
- `mcu/pid/include/config.h` defines board pins, default PID gains, the upright pitch, and fallback IMU offsets. The main firmware loads board-specific offsets and pitch gains from ESP32 flash when saved values are available.
- `mcu/pid/include/balance.h` is the state-feedback controller: a Kalman filter on the raw gyro and accelerometer estimates lean and speed through the motor model, and an LQR with a 28 ms input delay drives the wheels. Its gains were fitted to one robot at 7.6 V. The DMP angle overshoots by about 17 % in motion, so this controller does not use it.
- `mcu/pid/include/run_log.h` records each state-feedback run to the unused `spiffs` flash partition once the motors stop. `D` over serial sends the stored runs. Recording stops when its slots are full.
- `mcu/pid/src/imu.cpp` sets up MPU6050 DMP angle estimation. `src/imu_calibration.cpp` runs the stationary sphere fit and gyro bias calculation when the operator sends `C` over serial with the motors disabled. See [IMU_CALIBRATION.md](mcu/pid/IMU_CALIBRATION.md).
- `pc/control.py` drives up to two robots using Pygame and Bleak. Set `ROBOT1_ADDRESS` and `ROBOT2_ADDRESS`. The first robot uses the arrow keys and the second uses WASD or a joystick.
- `pc/pid_tuner.py` uses Bleak for manual gain trials, automatic pitch tuning, and telemetry. `--save` stores verified gains on the ESP32. `--watch` is read-only. `--plot` uses Pygame to graph pitch error and PWM.

## Build and verify

```sh
pio run -d mcu/pid
pio run -d mcu/pid --target upload --upload-port <port>
pio device monitor --port <port> --baud 115200 --dtr 0 --rts 0
python -m py_compile pc/control.py pc/pid_tuner.py
```

The main firmware prints pitch in radians and degrees while the board is stationary or balancing. Hardware tests are needed to validate sensor orientation, motor behavior, and the performance of tuned gains. `mcu/pid/compile_commands.json` is a generated clangd compilation database with absolute paths. Keep local path changes out of code patches. See the [README](README.md) for operator steps.

## Control and BLE

- The controller uses the MPU6050 DMP roll as robot pitch. The nominal upright reference is `kUprightPitch` in `config.h`. The button on GPIO0 toggles motor control while the firmware is running. The firmware boots with the motors disabled.
- The `Balancio` GATT service keeps the legacy motion characteristic with two little-endian floats (`<ff`, pitch offset and turn command) and the legacy `F1` and `F0` fall notifications.
- The pitch tuner uses a separate characteristic with UUID `12345678-1234-1234-1234-1234567890ac`. Requests have an ASCII opcode and one-byte request ID. `G` also carries three `float32` gains. `R` reads state, `B` begins tuning, `H` keeps a session alive, `E` starts the bounded pitch pulse, `K` applies gains until reset, `S` saves them, and `X` aborts. `H` has no application-level reply.
- Replies use `<cBBBfff>` for tag `A`, request ID, status, flags, and the applied gains. Telemetry uses `<cBffI>` for tag `T`, flags, pitch error in radians, mean applied motor PWM, and ESP32 sample time in milliseconds. The flags mark motor enable, a fresh IMU reading, an active tuning session, and an active test pulse.
- During tuning, the ESP32 uses the upright reference and zero steering. On disable, disconnect, heartbeat timeout, sensor loss, excessive tilt, or sustained PWM saturation, it stops the motors and restores the pre-session gains. Finish stops the motors before committing any flash changes. Test changes to those paths against both the tuner and the legacy controller.
- The board drives the motors with a DRV8833. GPIO23 is its `nSLEEP`, shared by both motors, so each wheel has PWM on its own two IN pins, in slow decay to match the motor model. The firmware's left motor is the right wheel seen from behind, and its positive PWM drives backward. `balance.h` uses the robot's own front, and `main.cpp` converts.
- State feedback ignores the BLE motion command and refuses pitch tuning. Switch to the PID with `Q` to use either.
- Temporary serial commands, with the motors disabled: `M` (motor identification) and `N` (count wheel turns) spin the wheels and need them off the ground. `G` toggles a 1 m drive 8 s after enabling. `L` streams every IMU sample and duty.
- Motor PWM follows the requested duty through zero. The per-wheel reversal counters detect changes in commanded direction. Send `B` over serial with the motors disabled to cycle a temporary reversal assist starting from 0 on each boot. Compare pitch and actual motor output in the serial trace before choosing a setting.
