# uav-flight-stack — Project Plan

## Goal

Ship a self-contained quadrotor flight software stack end-to-end: controls,
estimation, mixing, physics, sensor sim, MAVLink, SITL app, and a Tkinter GCS
that all build clean and pass ctest on Windows + MinGW-w64 natively.

## Phases

1. **Skeleton.** CMake, gitignore, FetchContent, Python find_package, CI.
2. **Math + util.** Vec3, Quat, Clock, RNG (deterministic seed), Logger.
3. **PID + cascaded controllers.** Position -> velocity -> attitude -> rate,
   with derivative-on-measurement and back-calculation anti-windup.
4. **Quad-X mixer.** Wrench-to-motor allocation, thrust-preserving moment
   saturation.
5. **Estimation.** Quaternion complementary filter, 15-state EKF with chi2
   innovation gating, Joseph-form covariance update, GPS-loss regression.
6. **SITL physics.** 6-DOF RK4 dynamics, motor lag, aero drag + ground
   effect, sensor sim (IMU, GPS, baro, mag).
7. **MAVLink v2.** Byte-FSM parser, CRC-16/X.25 with per-message CRC extra,
   subset of common.xml messages.
8. **SITL app.** `fcs_sitl` runs full stack with FakeClock, hover + square
   end-to-end tests.
9. **Python GCS.** Tkinter HUD, UDP listener, RC override, stdlib MAVLink
   decoder + unittests wired into ctest.
10. **Flight plans, golden logs, Arduino ref sketch, docs.**

## Acceptance

- `ctest --output-on-failure` exits 0 for both `-L net` and `-LE net`.
- 90+ ctest tests (C++ GTest count + Python unittest count).
- `fcs_sitl.exe` runs headless on hover_30s without crash.
- Clean `git status`.
