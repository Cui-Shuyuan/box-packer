# Development guide

## Prerequisites

- C++20 compiler (g++ 11+ or a recent clang)
- GNU Make on Linux, or PowerShell on Windows
- Python 3.10+ for integration tests and tools

## Build

The default Makefile and PowerShell builds enable `-Wall -Wextra -Wpedantic`.
Keep the CLI and C++ tests free of warnings. If you override `CXXFLAGS` or
`CPP_TEST_CXXFLAGS`, include these options in the replacement flags.

### Linux

```bash
make -j"$(nproc)"
```

The output is `bin/cavity-packer`.

Useful overrides:

```bash
make CXX=clang++ CXXFLAGS='-std=c++20 -Wall -Wextra -Wpedantic -O2 -g -pthread' cavity-packer
make BIN=./cavity-packer cavity-packer
```

### Windows

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\build.ps1
```

The output is `bin\cavity-packer.exe`. `build.ps1` also accepts `-Compiler`
and `-Fast`.

Build objects and dependency files are written under `.build-tmp/obj/`.

## Tests

```bash
make test
make test-cpp
```

`make test` runs the Python integration suite. `make test-cpp` builds and runs
the focused CPU kernel tests.

## Debugging

Linux:

```bash
./bin/cavity-packer --help
./bin/cavity-packer --input examples/small_demo.json --output runs/demo \
  --threads 2 --time 5
```

Windows:

```powershell
.\bin\cavity-packer.exe --help
.\bin\cavity-packer.exe --input examples\small_demo.json --output runs\demo `
  --threads 2 --time 5
```

Use `--no-scad` to skip SCAD generation and `--no-checkpoint` for short
diagnostic runs. The layered engine also supports `--debug-profile` and
`--checkpoint-every-sec SECONDS`.

## Adding a module

1. Put shared value types in `src/core/` with no solver dependencies.
2. Put CLI/input concerns in `src/input/`.
3. Keep search-pipeline and pruning interfaces narrow and testable.
4. Add new `.cpp` files to the appropriate source list in `Makefile` and
   `build.ps1`.
5. Add a regression test. Prefer a small C++ test for algorithms and an
   end-to-end Python test for CLI/output behavior.

## Formatting

Use clang-format 23.1.1 with the repository's `.clang-format` file. Run
the following command from the repository root in Bash or PowerShell.

```sh
clang-format --style=file --dry-run -Werror $(git ls-files -- '*.cpp' '*.hpp' '*.hlsli')
```

Replace `--dry-run -Werror` with `-i` to apply the formatting.
Keep include order intact because some engine headers depend on earlier
declarations.

## Style and compatibility

- Keep input/result/checkpoint formats stable unless a migration is implemented.
- Public headers should use explicit `std::` qualification where practical.
  Existing engine-internal headers may use `using namespace std`.
- Public headers should be self-contained and use `#pragma once`. Internal
  headers under `src/face/internal/` also use `#pragma once`, but follow the
  engine's include-inside-`face_tiling`-namespace convention; see
  `docs/ARCHITECTURE.md`. Do not add `.inc` source fragments.
- Do not add dependencies from `core/` to search-mode headers.
- Preserve deterministic search objectives and numeric tolerance conventions;
  exact witness coordinates may depend on thread scheduling.
- Unsupported input must fail with an `UNSUPPORTED:` message. Recognized
  canonical/input fields must be type-checked and fail malformed values with an
  `INVALID:` message. Unknown `search` keys remain accepted for forward
  compatibility and may be ignored by a given backend.
- Heuristic results must not be described as optimality or infeasibility
  proofs.
