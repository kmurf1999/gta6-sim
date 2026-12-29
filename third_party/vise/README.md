# VISE SDK Placement (Windows Build)

This directory holds the official **VISE** (`letilav0/VISE`) C11/C++20 plugin SDK headers required when building the Windows `.asi` plugin (`GTA6SIM_BUILD_PLUGIN=ON`).

## Setup on Windows

1. Obtain the matching VISE release/SDK from `letilav0/VISE` compatible with GTA VI `1.0.2.1` (`game_scarlett_master.exe`, PE timestamp `1794606036`).
2. Copy the SDK headers into `third_party/vise/include/`:
   - `third_party/vise/include/vise.h`
   - `third_party/vise/include/vise.hpp`
   - `third_party/vise/include/vise_builtins.hpp`
3. Note: `third_party/vise/include/*.h*` is git-ignored so proprietary/external SDK headers are never committed into this repository.
4. Prefer the **C11 ABI** (`vise.h` / `ViseApi` C struct) at the `IGameAdapter` boundary to avoid MSVC/GCC ABI mismatches and keep `scrGuid` / `scrVector3` 16-byte marshaling explicit.
