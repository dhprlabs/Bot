# bno08x_driver Patches

These files contain local modifications to the upstream `bno08x_driver` package:
- Source: https://github.com/bnbhat/bno08x-ros2-driver

## Changes Made

### `bno08x_ros.cpp` + `bno08x_ros.hpp`
- Added support for `SH2_GAME_ROTATION_VECTOR` (6-DOF, gyro+accel only)
- Replaces default `SH2_ROTATION_VECTOR` (9-DOF, magnetometer-fused)
- **Why:** Indoor magnetic distortion from motors/batteries causes yaw drift with the
  9-DOF rotation vector. The 6-DOF game rotation vector eliminates this by ignoring
  the magnetometer entirely, relying only on gyro integration + accel tilt correction.

## How to Apply

If you re-clone or update the `bno08x_driver` submodule, copy these files back:

```bash
cp bno08x_driver_patches/bno08x_ros.cpp bno08x_driver/src/bno08x_ros.cpp
cp bno08x_driver_patches/bno08x_ros.hpp bno08x_driver/include/bno08x_driver/bno08x_ros.hpp
colcon build --packages-select bno08x_driver
```
