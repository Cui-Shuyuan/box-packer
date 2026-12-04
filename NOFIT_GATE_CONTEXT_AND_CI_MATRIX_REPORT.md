# NOFIT GateContext 显式化与本地 CI 测试矩阵报告

日期：2026-11-30

## 结论

本轮完成第五部分重构的两个阶段：

1. 新增 `tools/run_nofit_test_matrix.py`，把主程序构建、compact GPU gate 构建、5 个单元/回归测试、selftest、full debug、4 samples、cache-off、warm probe、config smoke 和 500 ms budget smoke 固化为一条本地矩阵；
2. 删除 `tests/face-nofit-layout-gate.hpp` 中原有的三个 gate 全局可变对象
   `gate_device`、`gate_stats`、`gate_debug`，替换为 `layout_gate()` 持有的局部
   `GateContext`，并显式传递到 backend、pipeline、verifier、diagnostics、统计发布和 JSON 序列化路径。

最终状态：

- 矩阵脚本在 GateContext 重构前运行 `17/17 PASS`；
- GateContext 重构后重跑同一矩阵，仍为 `17/17 PASS`；
- 6 个 gate 场景全部通过 `tools/compare_nofit_gate_results.py` 的稳定字段比较；
- full debug、4 samples、cache-off、warm、config smoke 的稳定算法字段与既有 baseline 完全一致；
- budget smoke 的 partial-progress 计数按时限截断允许变化，但 outcome、effective_options、cache 完整性和“不产生 false excluded”检查全部通过；
- 未修改 `src/` 下生产代码；
- 未改 GPU kernel、exact prune、Minkowski/no-fit、cache key/LRU、backend 注入位置或 GateOptions 语义；
- 未启动 8 小时长跑。

## 新文件与修改文件

新增：

- `tools/run_nofit_test_matrix.py`
  - 本地可重复 CI 矩阵入口；
  - 每个场景独立目录保存命令、环境、stdout/stderr、`result.json`、`debug.log` 和 `scenario.json`。
- `tests/nofit-filter-regression.cpp`
  - 将此前位于 `.build-tmp` 的 nofit filter 回归固化为测试源，矩阵可重复编译运行。
- `NOFIT_GATE_CONTEXT_AND_CI_MATRIX_REPORT.md`
  - 本报告。

修改：

- `tests/face-nofit-layout-gate.hpp`
  - 新增 `GateContext`；
  - 删除三个 gate 全局变量；
  - `gate_log`、TripleBatches、AngleVerifier、GpuBatchPipeline、GpuNofitBackend、arrangement 各阶段显式接收 context；
  - probe 内显式重置 stats、设置/清理 device。
- `tools/compare_nofit_gate_results.py`
  - 扩展 unresolved-budget 场景的 partial-progress 忽略集合，覆盖 pair index、pair feasibility 和 triple progress 计数；稳定字段仍严格比较。

未修改：

- `src/` 下所有文件；
- `GpuBatchPipeline` 未继续拆分；
- GPU shader/kernel、readback group、verify pool 算法；
- exact prune、Minkowski/no-fit、cache 语义、backend 语义；
- GateOptions 字段和 `effective_options` JSON 结构。

## 阶段 A：本地 CI 测试矩阵

### 接口

```bash
python3 tools/run_nofit_test_matrix.py --mode all
```

支持参数：

```text
--mode unit | gate | all
--build / --no-build
--baseline-full <path>
--baseline-4samples <path>
--baseline-cache-off <path>
--baseline-warm <path>
--baseline-config-smoke <path>
--baseline-budget <path>
--out-root runs/nofit-test-matrix-<timestamp>
--skip-budget
--continue-on-error
```

默认 baseline 为：

```text
runs/seti-nofit-check-gpu-arrangement-refactor-final-full-20261130-004000/result.json
runs/seti-nofit-check-gpu-arrangement-refactor-final-4samples-20261130-004100/result.json
runs/seti-nofit-check-gpu-arrangement-refactor-final-cache-off-20261130-004200/result.json
runs/seti-nofit-check-gpu-arrangement-refactor-final-warm-20261130-004300/result.json
runs/seti-nofit-check-gpu-arrangement-refactor-final-config-smoke-20261130-004400/result.json
runs/seti-nofit-check-gpu-arrangement-refactor-final-budget-20261130-004500/result.json
```

### 覆盖场景

单元级：

1. `powershell.exe -NoProfile -ExecutionPolicy Bypass -File ./build.ps1 -Fast`
2. compact GPU gate 编译：
   `/mnt/d/msys64/ucrt64/bin/g++.exe -std=c++20 -O3 -DNDEBUG -pthread -static -march=native -flto -o .build-tmp/face-nofit-layout-compact.exe tests/face-cavity-gpu.cpp -ld3d11 -ld3dcompiler -ldxgi`
3. GateOptions regression
4. backend regression
5. localization cache regression
6. nofit filter regression
7. `cavity-packer.exe --selftest`

门禁级：

1. full debug 1：`0 debug 1`
2. 4 samples：`0 debug 4`
3. cache-off 4 samples：`NOFIT_DISABLE_CAVITY_LOCALIZATION_CACHE=1`
4. warm probe 1：`NOFIT_CAVITY_CACHE_WARM_PROBE=1`
5. config smoke 1：`NOFIT_DISABLE_VERIFY_POOL=1`、`NOFIT_READBACK_GROUP=7`
6. budget smoke：`500 debug 1`

脚本通过私有的 `cmd.exe /c` 进程作用域设置/清空全部 `NOFIT_*` gate 变量；父 Python 进程环境不被修改，因此场景间不会污染。每个场景静默保存：

- `result.json`
- `debug.log`
- `gate.stdout.log`
- `gate.stderr.log`
- `compare.stdout.log` / `compare.stderr.log`
- `scenario.json`（命令、环境、exit code、耗时、检查项、错误）

### 矩阵执行结果

GateContext 重构前：

```text
out_root = runs/nofit-test-matrix-20261130-005457
passed = 17
failed = 0
```

GateContext 重构后：

```text
out_root = runs/nofit-test-matrix-20261130-010815
passed = 17
failed = 0
```

两次矩阵的摘要文件：

- `runs/nofit-test-matrix-20261130-005457/matrix-summary.json`
- `runs/nofit-test-matrix-20261130-010815/matrix-summary.json`

场景汇总（两次均为 PASS）：

| 场景 | 重构前 | 重构后 |
|---|---|---|
| build-main | PASS | PASS |
| build-compact-gpu | PASS | PASS |
| build-gate-options | PASS | PASS |
| build-backend | PASS | PASS |
| build-localization-cache | PASS | PASS |
| build-nofit-filter | PASS | PASS |
| gate-options-regression | PASS | PASS |
| backend-regression | PASS | PASS |
| localization-cache-regression | PASS | PASS |
| nofit-filter-regression | PASS | PASS |
| selftest | PASS | PASS |
| full-debug-1 | PASS | PASS |
| 4samples | PASS | PASS |
| cache-off-4samples | PASS | PASS |
| warm-probe-1 | PASS | PASS |
| config-smoke-1 | PASS | PASS |
| budget-smoke-500 | PASS | PASS |

### budget progress 比较策略

`tools/compare_nofit_gate_results.py` 只在 baseline 和 candidate 都是 limited-budget unresolved 时忽略明确的进度计数。除既有关键字段外，本轮补充：

```text
bbox_expanded_feature_pair_candidates
triples_total
triples_generated
pairs_total
pairs_skipped_by_active_domain
pairs_skipped_by_translation_box
pair_edges_after_graph
```

矩阵脚本额外断言 budget smoke：

- 进程 exit code = 0；
- `budget_per_layout_ms=500`、`unlimited_budget=false`；
- `outcome=unresolved`，不产生 false excluded；
- `effective_options` 正确；
- cache 仍启用；
- cache entries/bytes/inserts/evictions 均满足 geometry + line 分解一致性；
- hit + miss + bypass = arrangements entered；
- 不要求 full/partial progress 计数在不同 truncation point 完全相同。

## 阶段 B：GateContext 显式化

### 新结构

```cpp
struct GateContext {
    const Compute* device=nullptr;
    GateStats stats;
    bool debug=false;
    const GateOptions* options=nullptr;
};

static void gate_log(const GateContext& context,const char* format,...) {
    if (!context.debug) return;
    // ...
}
```

`GateContext` 由 `layout_gate()` 局部持有，`stats` 生命周期与 `layout_gate()` 一致；每次 probe 开始时清空 `context.stats`。`GateOptions` 仍由 `layout_gate()` 局部持有，`context.options` 只保存其非 owning 指针。

### 全局变量删除证据

原代码：

```cpp
static const Compute* gate_device=nullptr;
static GateStats gate_stats;
static bool gate_debug=false;
```

现均不存在。检查：

```bash
$ grep -RIn "gate_device\|gate_stats\|gate_debug" tests/face-nofit-layout-gate.hpp
（无输出，exit code 1）
```

`gate_log` 现为：

```cpp
static void gate_log(const GateContext& context,const char* format,...)
```

文件中除定义本身外，36 个 `gate_log(...)` 调用全部写成 `gate_log(context, ...)`。

### 各函数/类如何接收 context

| 阶段/对象 | context 传递方式 |
|---|---|
| `TripleBatches` | 构造函数接收 `GateContext&`，保存引用；worker log 和 `context.debug` 均显式读取该引用 |
| `prepare_arrangement` | 接收 `GateContext&`；stats 写入 `context.stats`，cache options 从 `context.options` 取 |
| `prepare_gpu_free_space_input` | 接收 `GateContext&`；`free_space_index_build_ms` 写入 `context.stats` |
| `compute_free_space_diagnostics` | 接收 `GateContext&`；`component_diag` 和统计均显式读取 context |
| `publish_arrangement_stats` | 接收 `Budget&` 和 `GateContext&`；所有字段写 `context.stats` |
| `AngleVerifier` | 构造接收 `GateContext&`；worker 仅写各自 outcome，主线程合并 stats/log |
| `GpuBatchPipeline` | 构造接收 `GateContext&`；producer 通过 `context.device` 提交 GPU batch，日志/stats/options 均走 context |
| `GpuNofitBackend` | 保存 `GateContext&`；`try_any_yaw` 检查 `context.device` 并调用 `check_gpu_arrangement(context, ...)` |
| `check_gpu_arrangement` | 接收 `GateContext&`，向所有阶段传引用 |
| `layout_gate` / `probe` | 创建局部 `GateContext`；设置 `debug/options/device`，清空 stats，结束后清空 device |
| JSON 序列化 | 所有 case 字段只读取 `context.stats`，字段名和含义不变 |

### probe 生命周期

每个 probe 开始：

```cpp
context.device=device;
context.stats={};
GpuNofitBackend backend(context);
```

CPU probe 传入 `device=nullptr`，并且不会向 `has_geometric_cavity_room` 传 backend，保持原 CPU 路径。

GPU probe 的 `model.has_geometric_cavity_room()` 返回后立即：

```cpp
context.device=nullptr;
```

另有局部 RAII `DeviceReset` 在异常展开时兜底清空 `context.device`。每个 probe 的 JSON 只读当前 `context.stats`，probe 间 stats 不串扰。

### cavity geometry digest 兼容处理

`LocalizationDiagnostics` 的 debug callback 是普通函数指针，没有 user-data 槽。为同时满足：

- 不修改 `src/face_localization.hpp`；
- 不引入静态/thread-local current context；
- 保持 debug 日志中的 geometry digest 内容；

gate 适配器在 debug 且 cache enabled 的同一路径上，调用公开的精确 key 构造 helper 计算并打印同一组 digest，然后仍以原 API 调用 localization。该路径仅 debug 时执行，不写 GateStats、不改变 cache key 或 localization 结果。

## 线程与生命周期

- `GateContext` 由 `layout_gate()` 局部持有，生命周期覆盖全部 probe、backend 和阶段对象；
- `TripleBatches` 的枚举线程仍由对象持有，析构执行 cancel + join；
- `PairEventJob` 的 cancel + join RAII 语义未改；
- `GpuBatchPipeline` 仍持有 producer jthread；`stop_producer()` 先 cancel、通知、join；析构函数是早退/异常路径的兜底；
- producer 捕获 `this`，只通过 pipeline 持有的 `GateContext&` 访问 device/options/stats；pipeline 析构 join 完成后 context 仍由 `layout_gate()` 持有；
- `AngleVerifier` worker 只写自己的 `outcomes[i]`；`angles_examined`、`exact_verify_ms`、`verify_worker_pool` 等由主线程合并，避免 worker 并发写 stats；
- 没有 detached thread，没有新增全局 mutex/registry/thread-local current context；
- probe 结束后矩阵进程正常退出，未观察到悬挂 producer/pair thread 或 destructor 异常。

## 稳定指标对比

### Full debug 1

Baseline：

`runs/seti-nofit-check-gpu-arrangement-refactor-final-full-20261130-004000/result.json`

重构后：

`runs/nofit-test-matrix-20261130-010815/gate/full-debug-1/result.json`

| 指标 | 重构后 | baseline |
|---|---:|---:|
| outcome | excluded | excluded |
| arrangements | 3 | 3 |
| triples | 7,373,340 | 7,373,340 |
| GPU root records | 225,625 | 225,625 |
| angles checked | 124,830 | 124,830 |
| support_lines_after_filter | 19,824 | 19,824 |
| cavity_localized_support_lines | 1,080 | 1,080 |
| local_verification_solids | 102 | 102 |
| cavity_eroded_cells | 91 | 91 |
| moving_inscribed_radius | 34.799992861025 | 34.799992861025 |
| cache hits/misses/bypasses | 0 / 3 / 0 | 0 / 3 / 0 |
| cache entries/bytes | 6 / 3,401,216 | 6 / 3,401,216 |
| verify_worker_pool | true | true |
| compact_readback_group_size | 14 | 14 |

`compare_nofit_gate_results.py`：PASS。

### 4 samples

重构后：

`runs/nofit-test-matrix-20261130-010815/gate/4samples/result.json`

四个 case 全部：

- outcome = excluded；
- triples = 7,373,340；
- root records = 225,625；
- angles checked = 124,830；
- support lines = 19,824；
- localized lines = 1,080；
- local solids = 102；
- eroded cells = 91；
- cache hits/misses = 0/3；
- cache entries/bytes 依次为 6/3,401,216、12/6,802,432、17/9,105,016、20/9,193,272。

`compare_nofit_gate_results.py`：PASS（4 cases）。

### cache-off 4 samples

重构后：

`runs/nofit-test-matrix-20261130-010815/gate/cache-off-4samples/result.json`

- 4 个 case 全部 excluded；
- `effective_options.localization_cache_enabled=false`；
- 每个 case `bypasses=3`、hits/misses=0；
- 每个 case entries/bytes=0；
- 稳定算法字段与 cache-on baseline 一致。

`compare_nofit_gate_results.py`：PASS（4 cases）。

### warm probe

重构后：

`runs/nofit-test-matrix-20261130-010815/gate/warm-probe-1/result.json`

| probe | outcome | hits | misses | geometry hits | full-line hits | entries/bytes |
|---|---|---:|---:|---:|---:|---:|
| cold | excluded | 0 | 3 | 0 | 0 | 6 / 3,401,216 |
| warm_repeat | excluded | 3 | 0 | 3 | 3 | 6 / 3,401,216 |

cold/warm 的 outcome、arrangements、triples、root records、angles、support/localized lines、local solids、eroded cells、inscribed radius 全部一致。

`compare_nofit_gate_results.py`：PASS。

### config smoke

重构后：

`runs/nofit-test-matrix-20261130-010815/gate/config-smoke-1/result.json`

- outcome = excluded；
- `effective_options.verify_worker_pool=false`；
- `effective_options.readback_group=7`；
- `compact_readback_group_size=7`；
- `verify_worker_pool=false`；
- triples=7,373,340、root records=225,625、angles=124,830；
- 稳定算法字段与 baseline 一致。

`compare_nofit_gate_results.py`：PASS。

### budget smoke 500 ms

重构后：

`runs/nofit-test-matrix-20261130-010815/gate/budget-smoke-500/result.json`

- 进程 exit code = 0；
- outcome = unresolved；
- arrangements = 2；
- cache hits/misses/bypasses = 0/2/0；
- cache entries/bytes = 4/2,248,848；
- geometry entries/bytes = 2/57,992；
- full-line entries/bytes = 2/2,190,856；
- cavity_localized_support_lines=840、local_verification_solids=62、cavity_eroded_cells=79；
- effective_options 正确；
- 无 false excluded；
- 无 partial/unresolved cache 语义；cache 分解与 hit+miss+bypass=arrangements 断言通过；
- GPU root records、angles checked、pair progress 等截断点进度计数允许不同。

`compare_nofit_gate_results.py`：PASS（unresolved-budget progress 模式）。

## 所有结果路径

GateContext 重构前矩阵：

- `runs/nofit-test-matrix-20261130-005457/matrix-summary.json`
- 单元日志：`runs/nofit-test-matrix-20261130-005457/unit/`
- full：`runs/nofit-test-matrix-20261130-005457/gate/full-debug-1/result.json`
- 4 samples：`runs/nofit-test-matrix-20261130-005457/gate/4samples/result.json`
- cache-off：`runs/nofit-test-matrix-20261130-005457/gate/cache-off-4samples/result.json`
- warm：`runs/nofit-test-matrix-20261130-005457/gate/warm-probe-1/result.json`
- config smoke：`runs/nofit-test-matrix-20261130-005457/gate/config-smoke-1/result.json`
- budget：`runs/nofit-test-matrix-20261130-005457/gate/budget-smoke-500/result.json`

GateContext 重构后矩阵：

- `runs/nofit-test-matrix-20261130-010815/matrix-summary.json`
- 单元日志：`runs/nofit-test-matrix-20261130-010815/unit/`
- full：`runs/nofit-test-matrix-20261130-010815/gate/full-debug-1/result.json`
- 4 samples：`runs/nofit-test-matrix-20261130-010815/gate/4samples/result.json`
- cache-off：`runs/nofit-test-matrix-20261130-010815/gate/cache-off-4samples/result.json`
- warm：`runs/nofit-test-matrix-20261130-010815/gate/warm-probe-1/result.json`
- config smoke：`runs/nofit-test-matrix-20261130-010815/gate/config-smoke-1/result.json`
- budget：`runs/nofit-test-matrix-20261130-010815/gate/budget-smoke-500/result.json`

每个场景目录同时包含 `debug.log`、`gate.stdout.log`、`gate.stderr.log`、`compare.*.log` 和 `scenario.json`。

## CI 工具已知限制

1. 该工具面向当前 WSL + Windows interop + MSYS2 UCRT64 + D3D11 GPU 环境；`powershell.exe`、`cmd.exe`、`/mnt/d/msys64/ucrt64/bin/g++.exe` 是硬依赖。
2. 它不启动外部 CI 服务，适合本地/工作区回归，不是跨平台 runner。
3. budget smoke 仍依赖 wall-clock 截断；工具只允许已知 partial-progress 计数变化，不会接受 outcome/options/cache 完整性变化。
4. 当前没有把 `GpuBatchPipeline` 继续拆分，仍保留上一轮的结构债。
5. `LocalizationDiagnostics` 目前是裸函数指针；本轮通过公开 exact-key helper 在 debug 路径复现 digest，后续若允许修改 `src/`，可考虑给 diagnostics 加 user-data 回调，以彻底移除重复 key 计算。
6. 矩阵不是 8 小时长跑；它覆盖的是本轮要求的短回归门禁。

## 行为是否完全不变

是。除 limited-budget 运行中必然随 wall-clock truncation point 变化的 partial-progress 计数外：

- gate JSON 字段、字段含义和 `effective_options` 未改变；
- full/4samples/cache-off/warm/config smoke 的 outcome、triples、roots、angles、support/localized lines、local solids、eroded cells、inscribed radius、cache 统计均与 baseline 一致；
- budget smoke 保持退出 0、outcome=unresolved，不产生 false excluded；
- Triple/root/angle 数量和 pair-event/GPU pipeline 重叠顺序未变；
- exact verify、GPU kernel、readback group、verify pool、cache、backend 语义未变；
- 线程均由 RAII 对象 cancel/join，probe 结束后 `context.device` 已清空；
- `tests/face-nofit-layout-gate.hpp` 中不再存在 `gate_device` / `gate_stats` / `gate_debug` 全局变量。

因此本轮达到：

- **CI 可重复**；
- **GateContext 显式化**；
- **算法/JSON/线程生命周期行为完全不变**。
