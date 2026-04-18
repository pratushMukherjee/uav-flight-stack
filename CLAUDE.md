# CLAUDE.md — uav-flight-stack

Notes for future Claude sessions working on this project.

## Conventions

- C++17 strict warnings (`-Wall -Wextra -Wpedantic -Werror`) on project
  targets only — never on FetchContent dependencies. See
  `cmake/CompilerWarnings.cmake`.
- Python: stdlib only (socket, struct, unittest, tkinter). Do not add
  requirements.txt deps.
- Tests: seeded RNG, FakeClock — no wall-clock-dependent behavior.
- All C++ dependencies are vendored via `FetchContent_Declare` in
  `cmake/FetchDeps.cmake`.

## Coordinate frames

- NED world frame.
- Body frame: x-forward, y-right, z-down.
- Attitude quaternion `q_nb` rotates body vectors into NED.

## Running locally (Windows / MinGW-w64)

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
```

## Test labels

- `cpp`: C++ GoogleTest tests (headless)
- `python`: Python unittest tests (stdlib only)
- `net`: UDP-touching tests — exclude in CI sandboxes with `-LE net`
