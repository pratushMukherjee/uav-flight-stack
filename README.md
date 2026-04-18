# uav-flight-stack

Multi-rate C++17 quadrotor flight controller with cascaded PID control, a
15-state EKF for sensor fusion, a hand-rolled MAVLink v2 subset parser, a
6-DOF SITL physics simulator, and a Python Tkinter ground control station.

## Highlights

- **C++17 flight control software.** Cascaded position -> velocity -> attitude
  -> rate PID loops running at 50/100/500 Hz, with derivative-on-measurement
  and back-calculation anti-windup.
- **15-state error-state EKF.** `[p_n, v_n, q_nb, b_a, b_g]` with strapdown
  IMU prediction (IMU as control input), GPS position+velocity update, baro
  altitude update, magnetometer yaw update, chi-squared innovation gating,
  Joseph-form covariance update.
- **Quad-X mixer.** 4x4 wrench-to-motor allocation with thrust-preserving
  moment saturation.
- **6-DOF SITL.** Body-frame RK4 integrator at 500 Hz with rotor thrust,
  linear drag, ground effect, rate damping, first-order motor lag, and noisy
  sensor simulation (IMU, GPS, baro, mag).
- **MAVLink v2 subset.** Byte-state-machine parser for HEARTBEAT, ATTITUDE,
  GLOBAL_POSITION_INT, RC_CHANNELS_OVERRIDE, COMMAND_LONG, STATUSTEXT with
  CRC-16/X.25 + per-message "CRC extra" byte.
- **Python Tkinter GCS.** `gcs/gcs.py` — UDP listener on port 14550 with an
  artificial horizon, altitude tape, and RC-override keyboard input. Pure
  Python stdlib (no pymavlink / matplotlib dependency).

## Build (Windows, MinGW-w64)

```bash
cd /c/Users/tsmm/Desktop/lockheed/uav-flight-stack
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++
cmake --build build -j
```

## Test

```bash
ctest --test-dir build --output-on-failure -LE net   # headless / non-network
ctest --test-dir build --output-on-failure -L net    # UDP smoke tests
ctest --test-dir build --output-on-failure           # all
```

The Python GCS parser test is registered with ctest via
`add_test(test_gcs_parser ... -m unittest discover ...)` and uses stdlib only.

## Headless SITL smoke

```bash
./build/fcs_sitl.exe flight_plans/hover_30s.json --duration 5 --no-udp
```

## GCS (interactive)

```bash
python gcs/gcs.py               # open UDP 14550 listener + HUD
./build/fcs_sitl.exe flight_plans/hover_30s.json --duration 30
```

Keyboard bindings in GCS:
- `W/S`: throttle up/down
- `A/D`: yaw left/right
- `Arrow keys`: pitch/roll
- `Space`: re-center sticks

## Arduino sketch

`arduino/telemetry_sketch/telemetry_sketch.ino` is **reference only** — it is
shipped as source to show how STATUSTEXT frames off the same MAVLink stream
can drive status LEDs on an AVR board. It is intentionally not included in
the CMake/CTest build.

## Directory layout

See `project_plan.md` for the full tree and phase-by-phase plan.
