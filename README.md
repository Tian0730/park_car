# park_car

STM32F407 smart parking car project, generated with STM32CubeMX and built with CMake.

## Modules

- `Core/Tian's fictions/algorithm/` — control loop, scheduler, PID, IMU (AHRS), encoder speed, mixer, OLED (SSD1306), track following, wheel distance

## Build

```bash
cmake --preset <preset-name>
cmake --build build/Debug
```