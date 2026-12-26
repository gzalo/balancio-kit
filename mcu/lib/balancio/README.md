# balancio

Balances a two-wheeled robot. It turns IMU samples into motor commands and has no hardware code, so the same library runs on the ESP32 and in the simulator.

```
ImuSample ──> Estimator ──RobotState──> Controller ──> MotorCommand
                  ^                         ^               |
                  |                    PathTracker          |
                  └────────── CommandHistory ───────────────┘
```

| Part | What it does |
|---|---|
| [`Balancer`](include/balancio/balancer.h) | Runs one controller with one estimator. Start here. |
| [`state::Estimator`](include/balancio/state/estimator.h) | Works out lean, speed and heading. `kalman-fitted`, `kalman-model` and `dmp`. |
| [`control::Controller`](include/balancio/control/controller.h) | Decides what the motors do. `lqr`, `mpc` and `pid`. |
| [`PathTracker`](include/balancio/path_tracker.h) | Where the robot should be, and how far off it is. |
| [`Plugins`](include/balancio/plugins.h) | The controllers and estimators that come with the library, added to a balancer. |
| [`types.h`](include/balancio/types.h) | What they exchange, with units and signs. |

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
const balancio::MotorCommand command = balancer.step();

// To stop, and always when hasFallen():
balancer.stop();

// To go somewhere:
balancer.path().straight(1.0f).drive();     // [m]
```

## Add a controller

1. Derive from `control::Controller`:

   ```cpp
   class LeanController : public balancio::control::Controller {
   public:
     LeanController() : Controller("lean") {}

     void start() override {}

     balancio::MotorCommand step(const balancio::RobotState &state, const balancio::PathTracker &,
                                 const balancio::CommandHistory &) override {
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

Derive from `state::Estimator`, fill in `state_` in `update()` and `start()`, and add it with `balancer.add(myEstimator)`, or together with a controller. The simulator shows how far off each one is. `E` over serial switches to it.
