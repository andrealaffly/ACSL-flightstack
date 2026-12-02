# Flightstack Changes (vs. upstream `andrealaffly/ACSL-flightstack`)

_Author: Giorgio A. Orlando - 2026-07-24_

This document tracks every file added or modified in this checkout relative to the
upstream flightstack repository, to support running the C++ flightstack as the
controller in a Software-In-the-Loop (SIL) loop against the PyChrono simulator.

## New Files

- **`src/sil/sil_interface.cpp`** and **`include/flightstack/sil/sil_interface.hpp`**
  New `SilInterface` class. Advertises the ROS2 service `/sil/compute_control`. On each
  call it injects the simulator-provided state into `VehicleState` (`populateVehicleState`),
  captures the drone's first reported pose as a position/yaw offset (mirroring what the
  hardware odometry callback does), runs the real flightstack controller pipeline
  (`runFlightstackController` → `MultiThreadedNode::controller_callback()`), and returns
  the resulting 8 per-motor thrusts (Newtons) remapped into the simulator's X8 motor index
  order. Compiled only when `SIL_MODE` is defined.

- **`params/control/*/gains_*.json.bak`** (funnel_two_layer_mrac, hybrid_two_layer_mrac,
  mrac, pid, two_layer_mrac) - backup copies left behind from gain-tuning iterations.
  Not consumed by the build; candidates for deletion.

## Modified Files

### Build system

- **`CMakeLists.txt`**
  - Added a `SIL_MODE` CMake option (`-DSIL_MODE=ON`). When ON: links against
    `uav_interfaces` instead of `px4_msgs`, uses system Boost instead of the vendored
    `include/boost` tree, adds `include/flightstack/sil` to the include path, compiles
    `src/sil/sil_interface.cpp` and excludes the hardware-only mocap and Pixhawk
    odometry/actuator translation units, and defines the `SIL_MODE` preprocessor macro.
  - Added a `SELECTED_CONTROLLER` cache variable (`PID` / `MRAC` / `TwoLayerMRAC` /
    `FunnelTwoLayerMRAC` / `HybridTwoLayerMRAC`) so the controller can be chosen at build
    time (`-DSELECTED_CONTROLLER=...`), e.g. driven by the `CONTROLLER_TYPE` env var
    through `docker-compose.yml`, instead of only via the hardcoded `#define` in
    `config.hpp`.

### Controller selection

- **`include/flightstack/config/config.hpp`**
  `SELECTED_CONTROLLER` is now only `#define`d as a fallback (`__PID__`) if not already
  provided by the build (`-DSELECTED_CONTROLLER=...` from `CMakeLists.txt`), so the
  CMake-level controller selection takes precedence over the source-level default.

### SIL/hardware branching in the node

- **`include/flightstack/multi_threaded_node.hpp`** / **`src/multi_threaded_node.cpp`**
  All Pixhawk-specific members (odometry subscriber, actuator motors publisher, vehicle
  command/offboard publishers, `arm()`/`disarm()`) are wrapped in `#ifndef SIL_MODE`.
  In `SIL_MODE`, a `SilInterface` member (`sil_interface_`) is instantiated instead, and
  `SilInterface` is declared a `friend` of `MultiThreadedNode` so it can drive
  `controller_callback()` and read internal state directly. `vehicle_state_`,
  `user_defined_trajectory_`, `control_`, `timestamp_initial_`, `time_current_`, and
  `global_params_` were hoisted out of the hardware-only block so they exist in both
  modes. `updateCurrentTimeInSeconds()` is a no-op in `SIL_MODE` - the simulator injects
  `time_current_` directly (`SilInterface::populateVehicleState`) instead of deriving it
  from the wall clock.

- **`src/main.cpp`**
  Added a `SIL_MODE` branch at the top of `main()`: spins a `MultiThreadedExecutor` on the
  node and waits for `/sil/compute_control` calls, skipping the hardware EKF2/offboard
  startup sequence used in the non-SIL path entirely.

- **`src/config/config.cpp`**
  `GlobalParameters` construction now wraps `ARM_START_TIME_SECONDS` and
  `TAKEOFF_START_TIME_SECONDS` in `#ifdef SIL_MODE` / `#else` branches. In `SIL_MODE`
  both gates are set to 0.01 s, because the simulator clock starts at 0 and the
  simulator starts flying the trajectory immediately. The hardware branch keeps the
  original delays (arm at 5.0 s, takeoff at 10.0 s).

### Controller pipeline

- **`include/flightstack/control/control.hpp`** / **`src/control/control.cpp`**
  Added `compute_U1_RollDes_PitchDes_SIL(cim, yaw_user)`, a variant of
  `compute_U1_RollDes_PitchDes` that explicitly rotates the translational control vector
  into the desired-yaw heading frame (via `cim.mu_translational_raw_global`) before
  extracting `pitch_desired`/`roll_desired`, rather than assuming yaw ≈ 0. Each controller
  (`pid.cpp`, `mrac.cpp`, `two_layer_mrac.cpp`, `funnel_two_layer_mrac.cpp`,
  `hybrid_two_layer_mrac.cpp`) now calls this `_SIL` variant (passing
  `cr.user_defined_yaw`) instead of the original, in all build modes.

- **`src/control/control_callback.cpp`**
  `postIntegrationAlgorithm()` is now invoked only `#if (SELECTED_CONTROLLER ==
  __HYBRID_TWO_LAYER_MRAC__)`, replacing the previous `if constexpr
  (ControlType::has_post_integration_algorithm_)` compile-time trait check.

- **`src/control/funnel_two_layer_mrac/funnel_two_layer_mrac.cpp`** /
  **`src/control/hybrid_two_layer_mrac/hybrid_two_layer_mrac.cpp`**
  In `computeOuterLoop()`, `outer_loop_D_filtered` now always goes through the
  `outer_loop_D_filter_` low-pass filter (`outer_loop_D_filter_.process(csim_.outer_loop_D)`),
  the same as `pid.cpp`/`mrac.cpp`/`two_layer_mrac.cpp` - the earlier `#ifdef SIL_MODE`
  bypass that used the raw derivative term directly in SIL has been removed, so all five
  controllers now handle the derivative term identically regardless of build mode.


### Logging

- **`src/control/*/logging_*.cpp`** (pid, mrac, two_layer_mrac, funnel_two_layer_mrac,
  hybrid_two_layer_mrac) - all `std::filesystem::copy(...)` calls that snapshot gains/safety
  parameter files into the run's log directory now pass
  `std::filesystem::copy_options::overwrite_existing`, so re-running a mission no longer
  throws if the target log file already exists.

### Parameters / tuning

- **`params/config/config.json`** - active trajectory switched from
  `bean_trajectory0p3.json` to `rollercoaster_trajectory1p2.json`.
- **`params/control/outer_loop_safety_mechanism.json`** - `maximum_roll_angle` and
  `maximum_pitch_angle` raised from 45° to 55°.
- **`params/control/pid/gains_pid.json`**, **`params/control/mrac/gains_mrac.json`**,
  **`params/control/two_layer_mrac/gains_two_layer_mrac.json`**,
  **`params/control/funnel_two_layer_mrac/gains_funnel_two_layer_mrac.json`**,
  **`params/control/hybrid_two_layer_mrac/gains_hybrid_two_layer_mrac.json`** - gain
  retuning for all five controllers (large diffs; values only, no structural change).
