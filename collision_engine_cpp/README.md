# Standalone C++ collision engine

A C++17 static library for planar contact between oriented rectangles. Compute both bodies’ loads or evaluate one body against prescribed moving obstacles and indexed static walls. Only the C++ standard library is required at runtime.

See the [technical reference](docs/collision_engine.md) for the API, coordinate conventions, equations, wall grouping, validation and benchmark results.

## Build and test

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
./build/collision_example
./build/collision_benchmark
```

With a multi-config generator, executables are typically under `build/Release/`. CTest uses the checked-in fixture file, so a C++ build and test require neither a Python installation nor the simulator checkout. To integrate with CMake, use `add_subdirectory(path/to/collision_engine_cpp EXCLUDE_FROM_ALL)` and link `collision_engine::collision_engine`. The two files in `src/` ending in `.cpp` can also be compiled directly with C++17 and `include/` on the include path. Use IEEE double precision and disable fast math and floating-point contraction for closest parity with Python. The CMake target sets the relevant contraction option for GCC, Clang and MSVC.

## Usage

See [the integration example](examples/integration.cpp). Build the wall index once and call `evaluate_ego` with fresh world-frame center-of-mass states each step. Use `resolve_collision` for both sides of a pair or `detect_contact` for geometry alone. The caller advances time and applies the returned loads.
