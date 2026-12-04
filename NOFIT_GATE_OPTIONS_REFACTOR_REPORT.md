# NOFIT GateOptions 配置集中化重构报告

日期：2026-11-30

## 结论

本轮完成第三部分重构：将 layout gate 的 CLI/env 配置集中到一次性构造的 `GateOptions`，并通过显式参数传入 backend、`check_gpu_arrangement()`、verify/readback/small-batch/warm-probe 路径和 localization cache API。

最终结论：

- `src/` 下 `getenv` 已清零；
- 所有 `NOFIT_*` 环境变量只在 `tests/face-nofit-gate-options.hpp` 的 `GateOptions::from_environment()` 中读取，测试文件只负责设置/恢复测试环境；
- `face_localization.hpp` 不再读取环境变量，`CacheOptions::enabled` 由上层显式传入；
- gate 顶层 JSON 新增 `effective_options`，原有 JSON 字段全部保留；
- complete debug、4 samples、cache-off、warm probe、配置 smoke、500 ms smoke 的稳定算法字段与上一轮 baseline 一致；
- GPU kernel、readback、exact prune、backend 调用位置、cache key/两级 cache 语义、`Model::placements` 均未修改；
- 未启动 8 小时长跑。

## 新增 API

### GateOptions

新增文件：`tests/face-nofit-gate-options.hpp`

核心定义：

```cpp
struct GateOptions {
    bool debug=false;
    bool component_diag=false;
    bool verify_worker_pool=true;
    size_t readback_group=14;
    bool enable_small_batch_fast_path=false;
    localization::CacheOptions localization_cache{};
    bool cavity_cache_warm_probe=false;

    bool component_diag_env_present=false;
    bool verify_worker_pool_env_present=false;
    bool readback_group_env_present=false;
    bool small_batch_fast_path_env_present=false;
    bool localization_cache_env_present=false;
    bool cavity_cache_warm_probe_env_present=false;
    bool readback_group_invalid=false;
    std::vector<std::string> warnings;

    static GateOptions from_environment();
    Json to_json() const;
};
```

`layout_gate()` 入口调用一次：

```cpp
GateOptions options=GateOptions::from_environment();
options.debug=debug; // CLI 的 debug 模式
```

之后通过 `const GateOptions&` 显式传入：

```text
layout_gate
  -> GpuNofitBackend(options)
       -> check_gpu_arrangement(..., options)
            -> localize_support_lines_by_inscribed_cavity(..., &options.localization_cache)
            -> verify lambda: options.verify_worker_pool
            -> readback: options.readback_group
            -> small-batch: options.enable_small_batch_fast_path
            -> component diag: options.component_diag
  -> warm probe: options.cavity_cache_warm_probe
```

没有新增可变全局 `GateOptions`。现有 `gate_stats` / `gate_debug` 保持原样。

### CacheOptions

`src/face_localization.hpp`：

```cpp
struct CacheOptions {
    bool enabled=true;
    std::size_t geometry_max_entries=16;
    std::size_t geometry_max_bytes=24u*1024u*1024u;
    std::size_t full_line_max_entries=8;
    std::size_t full_line_max_bytes=32u*1024u*1024u;
};
```

定位 API 新增可选参数：

```cpp
LineLocalizationResult localize_support_lines_by_inscribed_cavity(
    const std::vector<cavity_nofit::Line>& all_lines,
    const cavity_nofit::Pieces& solids,
    const cavity_nofit::Pieces& moving,
    cavity_filter::Window room,
    cavity_nofit::Budget& budget,
    const LocalizationDiagnostics* diagnostics=nullptr,
    const CacheOptions* cache_options=nullptr);
```

语义：

- `cache_options == nullptr`：使用模块默认配置，`enabled=true`；
- `cache_options != nullptr && enabled==false`：完全绕过两级 cache，每次调用计入 `bypasses`；
- `cache_options != nullptr && enabled==true`：执行原有 geometry + full-line 两级 cache 逻辑。

删除的原函数：

```cpp
inline bool cavity_localization_cache_disabled();
```

该函数原来的 `getenv("NOFIT_DISABLE_CAVITY_LOCALIZATION_CACHE")` 已完全移除。

容量字段在本轮保持模块固定容量，不进行动态重配置；`effective_options.localization_cache` 记录的是实际使用的模块默认容量，并附带：

```json
"capacity_policy": "module_defaults_fixed"
```

以避免“可配置但未生效”的歧义。

## 环境变量语义与解析位置

唯一生产解析位置：`tests/face-nofit-gate-options.hpp::GateOptions::from_environment()`。

| 环境变量 | 原语义 | 新语义/解析 |
|---|---|---|
| `NOFIT_COMPONENT_DIAG` | `getenv` 非空即启用 | 保持一致：只要变量存在即 `component_diag=true` |
| `NOFIT_DISABLE_VERIFY_POOL` | 值为 `"1"` 时禁用 verify pool | 保持一致；其他值不改路径，但记录 warning |
| `NOFIT_READBACK_GROUP` | 解析 1..14，非法回退 14 | 改为严格完整十进制 1..14；非法/越界回退 14，记录 warning 和 `readback_group_invalid=true` |
| `NOFIT_ENABLE_SMALL_BATCH_FAST_PATH` | 值为 `"1"` 时启用 | 保持一致；其他值不改路径，但记录 warning |
| `NOFIT_DISABLE_CAVITY_LOCALIZATION_CACHE` | 值为 `"1"` 时关闭 cache | 保持一致；其他值不改路径，但记录 warning；结果写入 `localization_cache.enabled` |
| `NOFIT_CAVITY_CACHE_WARM_PROBE` | 值为 `"1"` 时启用 warm repeat probe | 保持一致；其他值不改路径，但记录 warning |

说明：

- 所有环境变量现在只在 gate 启动时读取一次，不再受运行过程中环境变化影响；
- 严格 readback group 解析按要求拒绝符号、空白、后缀和非数字输入；
- 空字符串/非 `"1"` 布尔值仍保持原有“不启用对应开关”的路径，同时通过 warning 明确暴露；
- JSON 的 `environment_overrides` 记录各 env 是否在启动时出现，便于复现实验配置。

## effective_options JSON

顶层新增字段示例（默认配置）：

```json
"effective_options": {
  "debug": true,
  "component_diag": false,
  "verify_worker_pool": true,
  "readback_group": 14,
  "readback_group_invalid": false,
  "small_batch_fast_path": false,
  "localization_cache_enabled": true,
  "localization_cache_warm_probe": false,
  "localization_cache": {
    "geometry_max_entries": 16,
    "geometry_max_bytes": 25165824,
    "full_line_max_entries": 8,
    "full_line_max_bytes": 33554432,
    "capacity_policy": "module_defaults_fixed"
  },
  "environment_overrides": {
    "component_diag": false,
    "verify_worker_pool": false,
    "readback_group": false,
    "small_batch_fast_path": false,
    "localization_cache": false,
    "cavity_cache_warm_probe": false
  },
  "warnings": []
}
```

原有 gate 顶层字段、case 内字段和所有统计字段未删除、未重命名。只新增了 `effective_options`。

## 删除的深层 getenv

`tests/face-nofit-layout-gate.hpp` 中删除/替换：

- `check_gpu_arrangement()` 内 `getenv("NOFIT_COMPONENT_DIAG")` -> `options.component_diag`；
- verify lambda 内 `getenv("NOFIT_DISABLE_VERIFY_POOL")` -> `options.verify_worker_pool`；
- readback 配置处 `getenv("NOFIT_READBACK_GROUP")` -> `options.readback_group`；
- small-batch 处 `getenv("NOFIT_ENABLE_SMALL_BATCH_FAST_PATH")` -> `options.enable_small_batch_fast_path`；
- warm probe 处静态 `getenv("NOFIT_CAVITY_CACHE_WARM_PROBE")` -> `options.cavity_cache_warm_probe`；
- `GateStats.cache_enabled` 不再调用 `cavity_localization_cache_disabled()`，改为 `options.localization_cache.enabled`。

`src/face_localization.hpp` 中删除：

```cpp
const char* value=std::getenv("NOFIT_DISABLE_CAVITY_LOCALIZATION_CACHE");
```

并删除对应 `<cstdlib>` 依赖。

证据：

```text
$ grep -RIn "getenv" src
（无输出，exit code 1）
```

`getenv` 仅存在于：

```text
tests/face-nofit-gate-options.hpp  # GateOptions 解析器
tests/face-nofit-gate-options.cpp  # 测试环境设置/恢复
```

## 新 GateOptions 单元测试

新增：`tests/face-nofit-gate-options.cpp`

编译/运行：

```bash
/mnt/d/msys64/ucrt64/bin/g++.exe -std=c++20 -O3 -DNDEBUG -pthread -static \
  -march=native -flto -o .build-tmp/face-nofit-gate-options-regression.exe \
  tests/face-nofit-gate-options.cpp

.build-tmp/face-nofit-gate-options-regression.exe
```

输出：

```text
PASS: defaults, verify pool, readback group/fallback, fast path, component diag, cache disable, warm probe, effective_options JSON
```

覆盖项：

1. 默认值：`component_diag=false`、`verify_worker_pool=true`、`readback_group=14`、fast path=false、cache enabled=true、warm probe=false；
2. `NOFIT_DISABLE_VERIFY_POOL=1` -> `verify_worker_pool=false`；
3. `NOFIT_READBACK_GROUP=7` -> `readback_group=7`；
4. `0`、`15`、非数字、`+7`、`7x`、带空格等非法 readback group -> 回退 14、`readback_group_invalid=true`、warnings 非空；
5. `NOFIT_ENABLE_SMALL_BATCH_FAST_PATH=1` -> true；
6. `NOFIT_COMPONENT_DIAG` 任意非空值 -> true，保持 presence-only 语义；
7. `NOFIT_DISABLE_CAVITY_LOCALIZATION_CACHE=1` -> `localization_cache.enabled=false`；
8. `NOFIT_CAVITY_CACHE_WARM_PROBE=1` -> true；
9. `to_json()` 的每一字段、嵌套 cache 容量、environment_overrides 和 warnings 数量与实际 options 一致。

测试使用 `_putenv_s`（Windows/MinGW），每个用例前清理变量，析构时恢复进程原环境。

### localization cache disabled 测试

扩展 `tests/face-localization-cache.cpp`：

- 传入 `CacheOptions{enabled=false}` 连续调用两次；
- 两次均计入 `bypasses`；
- hits/misses 不增加；
- cache entries/bytes 不变化；
- disabled 输出与 enabled cold 输出 bit-exact 一致。

输出：

```text
PASS: cold miss, warm two-level hit, exact-key line invalidation, disabled bypass, bit-exact localization
```

## 构建与回归

### 1. 主程序构建

命令：

```bash
powershell.exe -NoProfile -ExecutionPolicy Bypass -File ./build.ps1 -Fast
```

结果：成功。日志：`.build-tmp/gate-options-build-main.log`。

### 2. compact GPU 门禁编译

```bash
/mnt/d/msys64/ucrt64/bin/g++.exe -std=c++20 -O3 -DNDEBUG -pthread -static \
  -march=native -flto -o .build-tmp/face-nofit-layout-compact.exe \
  tests/face-cavity-gpu.cpp -ld3d11 -ld3dcompiler -ldxgi
```

结果：成功。日志：`.build-tmp/gate-build.log`。

### 3. GateOptions 单元测试

见上，PASS。日志：`.build-tmp/gate-options-build.log`、`.build-tmp/gate-options-run.log`。

### 4. backend 回归

```bash
/mnt/d/msys64/ucrt64/bin/g++.exe -std=c++20 -O3 -DNDEBUG -pthread -static \
  -march=native -flto -o .build-tmp/nofit-backend-regression.exe \
  tests/face-nofit-backend.cpp

.build-tmp/nofit-backend-regression.exe
```

输出：

```text
PASS: default CPU path, explicit Result, nullopt fallback, support lines, Budget copy, exception
```

日志：`.build-tmp/backend-build.log`、`.build-tmp/backend-run.log`。

### 5. localization cache 回归

编译运行通过，输出：

```text
PASS: cold miss, warm two-level hit, exact-key line invalidation, disabled bypass, bit-exact localization
```

日志：`.build-tmp/loc-cache-build.log`、`.build-tmp/loc-cache-run.log`。

### 6. 原自定义回归

```bash
/mnt/d/msys64/ucrt64/bin/g++.exe -std=c++20 -O3 -DNDEBUG -pthread -static \
  -march=native -flto -o .build-tmp/nofit-filter-regression.exe \
  .build-tmp/nofit-filter-regression.cpp

.build-tmp/nofit-filter-regression.exe
```

输出 4 个 PASS：

```text
PASS: fast pair-event generator covers exhaustive pair equations
PASS: concave, diagonal, tangent, split-cavity and hole fixtures
PASS: boundary-feature filtering agrees with unfiltered fixtures
PASS: cell-local at_angle agrees with full-solid path (352 angle/fixture comparisons)
```

日志：`.build-tmp/filter-build.log`、`.build-tmp/filter-run.log`。

### 7. selftest

```bash
./bin/cavity-packer.exe --selftest
```

结果：`tests=28, failures=0, passed=true`。日志：`.build-tmp/gate-options-selftest.json`。

## 同一难例完整 debug 门禁

命令：

```bash
.build-tmp/face-nofit-layout-compact.exe --nofit-layout-gate \
  tests/face-nofit-roots-compact-gpu.hlsl \
  runs/seti-scad-direct-20261128-221805/full/input.json \
  runs/seti-cavity-time-budget-ab-20261129-035946/ms-15000/checkpoint.bin \
  0 debug 1
```

结果目录：

- `runs/seti-nofit-gate-options-refactor-full-20261130-002145/result.json`
- `runs/seti-nofit-gate-options-refactor-full-20261130-002145/debug.log`

指标：

| 指标 | 本轮值 | 上一轮 baseline |
|---|---:|---:|
| outcome | excluded | excluded |
| arrangements | 3 | 3 |
| triples | 7,373,340 | 7,373,340 |
| GPU root records | 225,625 | 225,625 |
| angles checked | 124,830 | 124,830 |
| root_parse_ms | 85.1086 | 90.5862 |
| exact_verify_ms | 153.0069 | 156.5 |
| gpu_readback_ms | 291.2761 | 341.2928 |
| gpu_kernel_ms | 237.14096 | 288.67072 |
| wall_ms | 940.973 | 1010.4233 |
| cache hits / misses / bypasses | 0 / 3 / 0 | 0 / 3 / 0 |
| geometry hits / full-line hits | 0 / 0 | 0 / 0 |
| cache lookup / compute / store ms | 0.5579 / 8.5960 / 1.4134 | 0.4551 / 8.3682 / 1.4166 |
| cache entries / bytes | 6 / 3,401,216 | 6 / 3,401,216 |
| geometry entries / bytes | 3 / 88,256 | 3 / 88,256 |
| full-line entries / bytes | 3 / 3,312,960 | 3 / 3,312,960 |
| localization_ms | 10.5685 | 10.2412 |
| support_lines_after_filter | 19,824 | 19,824 |
| cavity_localized_support_lines | 1,080 | 1,080 |
| local_verification_solids | 102 | 102 |
| cavity_eroded_cells | 91 | 91 |
| moving_inscribed_radius | 34.799992861025 | 34.799992861025 |
| effective_options.verify_worker_pool | true | default true |
| effective_options.readback_group | 14 | default 14 |
| effective_options.localization_cache_enabled | true | default true |

耗时字段有机器抖动；所有稳定算法字段和 cache 统计一致。

## 4 samples 门禁

命令：

```bash
.build-tmp/face-nofit-layout-compact.exe --nofit-layout-gate \
  tests/face-nofit-roots-compact-gpu.hlsl \
  runs/seti-scad-direct-20261128-221805/full/input.json \
  runs/seti-cavity-time-budget-ab-20261129-035946/ms-15000/checkpoint.bin \
  0 debug 4
```

结果目录：

- `runs/seti-nofit-gate-options-refactor-4samples-20261130-002152/result.json`
- `runs/seti-nofit-gate-options-refactor-4samples-20261130-002152/debug.log`

| case | outcome | triples | root records | angles | support lines | localized lines | local solids | eroded cells | cache hit/miss | entries/bytes |
|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | excluded | 7,373,340 | 225,625 | 124,830 | 19,824 | 1,080 | 102 | 91 | 0 / 3 | 6 / 3,401,216 |
| 2 | excluded | 7,373,340 | 225,625 | 124,830 | 19,824 | 1,080 | 102 | 91 | 0 / 3 | 12 / 6,802,432 |
| 3 | excluded | 7,373,340 | 225,625 | 124,830 | 19,824 | 1,080 | 102 | 91 | 0 / 3 | 17 / 9,105,016 |
| 4 | excluded | 7,373,340 | 225,625 | 124,830 | 19,824 | 1,080 | 102 | 91 | 0 / 3 | 20 / 9,193,272 |

4 个 case 的稳定算法字段与上一轮 baseline 一致。

## cache-off 对照

命令：

```bat
cmd.exe /c "set NOFIT_DISABLE_CAVITY_LOCALIZATION_CACHE=1&& .build-tmp\face-nofit-layout-compact.exe --nofit-layout-gate tests\face-nofit-roots-compact-gpu.hlsl runs\seti-scad-direct-20261128-221805\full\input.json runs\seti-cavity-time-budget-ab-20261129-035946\ms-15000\checkpoint.bin 0 debug 4"
```

结果目录：

- `runs/seti-nofit-gate-options-refactor-cache-off-20261130-002204/result.json`
- `runs/seti-nofit-gate-options-refactor-cache-off-20261130-002204/debug.log`

结果：

- 4 case 全部 `excluded`；
- `effective_options.localization_cache_enabled=false`；
- 每 case `bypasses=3`、`hits/misses=0`、`entries/bytes=0`；
- triples/root records/angles/support lines/localized lines/local solids/eroded cells/inscribed radius 与 cache-on 完全一致。

## warm probe

命令：

```bat
cmd.exe /c "set NOFIT_CAVITY_CACHE_WARM_PROBE=1&& .build-tmp\face-nofit-layout-compact.exe --nofit-layout-gate tests\face-nofit-roots-compact-gpu.hlsl runs\seti-scad-direct-20261128-221805\full\input.json runs\seti-cavity-time-budget-ab-20261129-035946\ms-15000\checkpoint.bin 0 debug 1"
```

结果目录：

- `runs/seti-nofit-gate-options-refactor-warm-20261130-002215/result.json`
- `runs/seti-nofit-gate-options-refactor-warm-20261130-002215/debug.log`

| probe | outcome | wall_ms | localization_ms | hits | misses | geometry hits | full-line hits | entries/bytes |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| cold | excluded | 947.301 | 10.2396 | 0 | 3 | 0 | 0 | 6 / 3,401,216 |
| warm_repeat | excluded | 882.618 | **2.0195** | **3** | **0** | **3** | **3** | 6 / 3,401,216 |

`effective_options.localization_cache_warm_probe=true`。warm localization_ms 相比 cold 明显下降；wall_ms 未作为硬阈值。cold/warm 的 outcome、arrangements、triples、root records、angles、support/localized lines、local solids、eroded cells、inscribed radius 全部一致。

## 配置 smoke

命令：

```bat
cmd.exe /c "set NOFIT_DISABLE_VERIFY_POOL=1&& set NOFIT_READBACK_GROUP=7&& .build-tmp\face-nofit-layout-compact.exe --nofit-layout-gate tests\face-nofit-roots-compact-gpu.hlsl runs\seti-scad-direct-20261128-221805\full\input.json runs\seti-cavity-time-budget-ab-20261129-035946\ms-15000\checkpoint.bin 0 debug 1"
```

结果目录：

- `runs/seti-nofit-gate-options-refactor-config-smoke-20261130-002223/result.json`
- `runs/seti-nofit-gate-options-refactor-config-smoke-20261130-002223/debug.log`

结果：

- outcome=`excluded`；
- `effective_options.verify_worker_pool=false`；
- `effective_options.readback_group=7`；
- `compact_readback_group_size=7`；
- triples=`7,373,340`、root records=`225,625`、angles=`124,830`，与默认配置一致。

另做了非法 readback group 的 gate smoke：

- `runs/seti-nofit-gate-options-refactor-invalid-readback-20261130-002248/result.json`
- `NOFIT_READBACK_GROUP=99` -> `readback_group=14`、`readback_group_invalid=true`，warning 同时出现在 debug log 和 `effective_options.warnings`。

## 500 ms smoke

命令：

```bash
.build-tmp/face-nofit-layout-compact.exe --nofit-layout-gate \
  tests/face-nofit-roots-compact-gpu.hlsl \
  runs/seti-scad-direct-20261128-221805/full/input.json \
  runs/seti-cavity-time-budget-ab-20261129-035946/ms-15000/checkpoint.bin \
  500 debug 1
```

结果目录：

- `runs/seti-nofit-gate-options-refactor-budget-20261130-002229/result.json`
- `runs/seti-nofit-gate-options-refactor-budget-20261130-002229/debug.log`

关键值：

```text
outcome = unresolved
wall_ms = 518.9219
arrangements = 2
cache hits / misses / bypasses = 0 / 2 / 0
cache entries = 4       # 2 geometry + 2 full-line
cache bytes = 2,248,848
geometry entries / bytes = 2 / 57,992
full-line entries / bytes = 2 / 2,190,856
cavity_localized_support_lines = 840
local_verification_solids = 62
cavity_eroded_cells = 79
localization_ms = 6.9201
```

进程正常退出。cache 中只有两个已完成 localization 的两级条目，没有 partial/unresolved 条目。

## 全部结果路径

- 完整 debug：`runs/seti-nofit-gate-options-refactor-full-20261130-002145/`
- 4 samples：`runs/seti-nofit-gate-options-refactor-4samples-20261130-002152/`
- cache-off：`runs/seti-nofit-gate-options-refactor-cache-off-20261130-002204/`
- warm probe：`runs/seti-nofit-gate-options-refactor-warm-20261130-002215/`
- 配置 smoke：`runs/seti-nofit-gate-options-refactor-config-smoke-20261130-002223/`
- 非法 readback smoke：`runs/seti-nofit-gate-options-refactor-invalid-readback-20261130-002248/`
- 500 ms smoke：`runs/seti-nofit-gate-options-refactor-budget-20261130-002229/`

构建/测试日志：

- `.build-tmp/gate-options-build-main.log`
- `.build-tmp/gate-build.log`
- `.build-tmp/gate-options-build.log`
- `.build-tmp/gate-options-run.log`
- `.build-tmp/backend-build.log`
- `.build-tmp/backend-run.log`
- `.build-tmp/loc-cache-build.log`
- `.build-tmp/loc-cache-run.log`
- `.build-tmp/filter-build.log`
- `.build-tmp/filter-run.log`
- `.build-tmp/gate-options-selftest.json`

## 改动文件

新增：

- `tests/face-nofit-gate-options.hpp`
- `tests/face-nofit-gate-options.cpp`
- `NOFIT_GATE_OPTIONS_REFACTOR_REPORT.md`

修改：

- `tests/face-nofit-layout-gate.hpp`
  - 入口构造 `GateOptions`；
  - backend/check/verify/readback/small-batch/component-diag/warm-probe/cache 全部显式使用 options；
  - 顶层 JSON 增加 `effective_options`；
  - 删除全部深层 `getenv`。
- `src/face_localization.hpp`
  - `CacheOptions::enabled`；
  - localization API 新增 `const CacheOptions*`；
  - disabled 路径记录 bypass；
  - 删除 `getenv` 和 `cavity_localization_cache_disabled()`。
- `tests/face-localization-cache.cpp`
  - 增加 disabled 路径测试。

未修改：

- GPU kernel / shader / readback 算法；
- `check_gpu_arrangement` 的拆分边界；
- exact prune / Minkowski / no-fit 数学；
- exact verify 逻辑；
- backend 注入位置；
- `Model::placements`；
- 原有 JSON 字段。

## 最终验收

- [x] `src/` 下 `getenv` 清零；
- [x] `NOFIT_*` 环境变量只在 GateOptions 解析器和对应测试中使用；
- [x] `check_gpu_arrangement`、verify lambda、readback、small-batch、warm probe 不再直接 `getenv`；
- [x] localization cache 开关通过 `CacheOptions` 显式传入；
- [x] GateOptions 默认值、非法值回退、warning、JSON 序列化有测试；
- [x] `effective_options` 位于 gate 顶层 JSON，值与实际执行路径一致；
- [x] 原有 JSON 字段全部保留；
- [x] complete debug、4 samples、cache-off、warm、配置 smoke、500 ms smoke 符合预期；
- [x] 生产 CPU 默认路径、GPU gate、cache 语义、exact prune 不变；
- [x] 未启动 8 小时长跑；
- [x] 未拆分 `check_gpu_arrangement`，未修改 `Model::placements`，未碰 GPU kernel/readback/exact verify/no-fit 数学。

因此本轮达到“配置集中化、默认行为不变、cache 显式控制、effective_options 可复现”的目标。
