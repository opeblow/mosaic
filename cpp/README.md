# C++ Core (Optional)

Planned native kernels (C++17):
- `sim_core`: deterministic fixed-step stepping / RNG bridge
- `dynamics`: kinematic bicycle model
- `geometry`: distance, polygon intersection, ray/occlusion helpers
- `collision`: collision checks

Build is optional on Windows; Python reference implementations are the default fallback.

```powershell
cmake -S cpp -B cpp/build -DCMAKE_BUILD_TYPE=Release
cmake --build cpp/build --config Release
ctest --test-dir cpp/build --output-on-failure
```
