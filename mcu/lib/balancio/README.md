# balancio

Balances a two-wheeled robot. It turns IMU samples into motor commands and has no hardware code, so the same library runs on the ESP32 and in the simulator.

```
                              guidance: where it should be
                                          │
                                          v
ImuSample ──> estimation: where it is ──> control: what to do ──> MotorCommand
                  ^                       ^                            │
                  └───────────────────────┴────── CommandHistory ──────┘
```

| Part | What it does |
|---|---|
| [`Balancer`](include/balancio/balancer.h) | Runs one controller with one estimator. Start here. |
| [`estimation::Estimator`](include/balancio/estimation/estimator.h) | Works out lean, speed and heading. `kalman-fitted`, `kalman-model` and `dmp`. |
| [`control::Controller`](include/balancio/control/controller.h) | Decides what the motors do. `lqr`, `mpc` and `pid`. |
| [`guidance::Tracker`](include/balancio/guidance/tracker.h) | Where the robot should be, and how far off it is. It follows a [`guidance::Path`](include/balancio/guidance/path.h): a line, a square, a figure 8 or your own. |
| [`Plugins`](include/balancio/plugins.h) | The controllers and estimators that come with the library, added to a balancer. |
| [`Robot`](include/balancio/robot.h) | The sizes and gains of one robot. This Balancio, unless you change them. |
| [`ImuSample`](include/balancio/estimation/sample.h), [`RobotState`](include/balancio/robot_state.h), [`MotorCommand`](include/balancio/control/command.h) | What they exchange, with units and signs. |

## Use it

```cpp
#include <balancio/plugins.h>

balancio::Plugins plugins;
auto &balancer = plugins.balancer;

balancer.use(plugins.mpc);               // Or with another estimator: use(plugins.mpc, plugins.kalmanFitted)

// Every 10 ms, also with the motors off:
balancer.sense(sample);

// To start:
if (balancer.canStart()) balancer.start();

// Then on every sample:
const balancio::control::MotorCommand command = balancer.step();

// To stop, and always when hasFallen():
balancer.stop();

// To go somewhere:
balancer.path().straight(1.0f).drive();     // [m]
balancer.path().square(0.5f).drive();
balancer.path().figure8(1.0f).drive();
```

## Use it on another robot

`Robot` starts as this Balancio. Change what is different and give it to the plugins:

```cpp
balancio::Robot robot;
robot.wheelRadius = 0.040f;              // [m]
robot.lqr.lean = 1.1f;
balancio::Plugins plugins{robot};
```

In this repository that goes in [`mcu/src/plugins/app_plugins.h`](../../src/plugins/app_plugins.h), for the firmware and the simulator. [`robot.cpp`](src/robot.cpp) has all the numbers of this one.

- The gains don't follow from the measurements. Another robot needs its own.
- The MPC still plans with the masses and sizes of this Balancio. To change those, edit [`tools/mpc_codegen.py`](../../../tools/mpc_codegen.py) and run it.
- The loop runs at 100 Hz and the motors react 3 samples late. Those are constants in [`robot_model.h`](include/balancio/robot_model.h), because the gains depend on them.

## Add a controller

1. Derive from `control::Controller`:

   ```cpp
   class LeanController : public balancio::control::Controller {
   public:
     LeanController() : Controller("lean") {}

     void start() override {}

     balancio::control::MotorCommand step(const balancio::RobotState &state, const balancio::guidance::Tracker &,
                                          const balancio::control::CommandHistory &) override {
       const float duty = 3.0f * state.leanFromBalance + 0.1f * state.leanRate;
       return {duty, duty};
     }
   };
   ```

2. Give it to the balancer, with the estimator it works best with. The library stays as it is, and its own controllers are added the same way:

   ```cpp
   struct AppPlugins : balancio::Plugins {
     LeanController lean;
     AppPlugins() { balancer.add(lean, kalmanFitted); }
   };
   ```

   In this repository that is [`mcu/src/plugins/app_plugins.h`](../../src/plugins/app_plugins.h). Put your files next to it.
3. Compare it with the others: `make simulate && build/simulate tools/robots.txt all`.

It then has a number in the robot's serial menu. Pass `control::Traits` to the constructor if it needs other lean limits or doesn't follow a path.

## Add an estimator

1. Derive from `estimation::Estimator`. This one follows the gyro, and lets the accelerometer correct its drift:

   ```cpp
   class GyroEstimator : public balancio::estimation::Estimator {
   public:
     GyroEstimator() : Estimator("gyro", {false}) {} // Traits: it doesn't estimate the speed

     void start() override { state_.heading = 0; }

     void update(const balancio::estimation::ImuSample &sample, const balancio::control::MotorCommand &) override {
       const float lean = state_.leanFromVertical + sample.leanRate * balancio::kSamplePeriod;
       state_.leanFromVertical = state_.leanFromBalance = lean + 0.01f * (-sample.accelForward - lean);
       state_.leanRate = sample.leanRate;
       state_.turnRate = sample.turnRate;
       state_.heading += sample.turnRate * balancio::kSamplePeriod;
     }

     balancio::RobotState state() const override { return state_; }

   private:
     balancio::RobotState state_;
   };
   ```

2. Add it with `balancer.add(gyro)`, or together with a controller.
3. The simulator shows how far off each estimator is: `build/simulate tools/robots.txt all`. `E` over serial switches to it.

Two optional functions let it learn: `learnAtRest()` with the motors off, for the bias of the gyro, and `learnFromPath()` in a run, for the lean at which the robot balances.

## Add a path

Derive from `guidance::Path` and say how long it is and how much it bends to the left at each point:

```cpp
class Circle : public balancio::guidance::Path {
public:
  explicit Circle(float radius) : radius_(radius) {}
  float length() const override { return 6.2832f * radius_; }
  float curvature(float) const override { return 1 / radius_; }

private:
  float radius_;
};

balancer.path().follow(Circle(0.3f)).drive();
```

There is nothing to register. For a sharp bend, let the curvature grow over a few centimeters, as `guidance::Square` does.
