# NOFIT check_gpu_arrangement 阶段化重构报告

日期：2026-11-30

## 结论

本轮完成第四部分重构：把 `tests/face-nofit-layout-gate.hpp` 中约 700 行的
`check_gpu_arrangement()` 拆成预处理、free-space 诊断、pair-event RAII、
角度验证、GPU batch pipeline、统计发布和最终结果合成等明确阶段。

- `check_gpu_arrangement()` 从 700 行降至 **61 行**；
- pair-event 后台线程由 `PairEventJob` 独占管理，析构函数 cancel + join；
- GPU producer/consumer 线程、ready queue、cancel/producer_error/producer_done
  和 join 由 `GpuBatchPipeline` 管理，析构函数为早退/异常路径的最终清理 backstop；
- 未修改 exact prune、Minkowski/no-fit、真实轮廓验证、临界角数学、GPU
  kernel/shader、readback group、verify pool 算法、localization/cache 语义、
  backend 注入位置或 GateOptions 解析；
- 未新增全局可变状态；
- full debug、4 samples、cache-off、warm probe、配置 smoke、500 ms budget
  smoke 的稳定算法字段和 baseline 一致；budget smoke 只有预算截断点导致的
  partial-progress 计数会随机器速度变化。

## check_gpu_arrangement 行数

| 项目 | 重构前 | 重构后 |
|---|---:|---:|
| `check_gpu_arrangement()` 函数体 | 700 行 | **61 行** |
| 整个 gate 头文件 | 2,083 行 | 2,249 行 |

函数体不再直接持有 producer/pair/queue 生命周期。新增代码主要是具名阶段对象、
输入/输出结构和共用 diagnostic helper。

## 抽出的阶段/对象与职责

### 1. `PreparedArrangement` + `prepare_arrangement()`

职责：

- line canonicalization；
- `arrangements`、`support_lines` 统计更新；
- cavity localization 调用及 cache 选项传递；
- localized support-line 替换、pair source lines 快照；
- compact16 line limit 检查；超限返回 `std::nullopt`，调用方返回 unresolved；
- `triple_combinations` 初始计数；
- local verification solids 选择；
- `center_domain` 和 `center_local` 保存；
- prepared solid bounds、`SolidBoxIndex`、`PreparedExactGeometry` 构造；
- local verification solids、exact geometry 日志。

所有权/指针整理：

- 不再使用局部 `const Pieces* exact_solids` 和 `const Bounds*`
  在阶段间穿透；
- `PreparedArrangement::exact_solids()` 根据 `using_all_solids` 返回
  `original_solids` 或自身拥有的 `local_verification_solids`；
- `center_domain_bbox()` 返回 `optional<Bounds>` 内部地址，每处使用都通过
  方法重新取址，避免结构体移动后保留悬空指针；
- 未使用 `const_cast`；
- 构造顺序保持：local solids -> stats -> solid bounds -> `SolidBoxIndex`
  -> exact geometry。

### 2. `GpuFreeSpaceInput` / `prepare_gpu_free_space_input()`
### 3. `compute_free_space_diagnostics()`

职责：

- 在原来相同的位置调用 `build_free_space_gpu_grid()`；
- 在相同位置累加 `gate_stats.free_space_index_build_ms`；
- 保持 `free_space_local_triples_upper`、`free_space_max_local_lines`、
  `free_space_local_lines_mean` 的计算公式和顺序；
- `options.component_diag` 仍只控制较重的两个 diagnostic 块；
- 将两份重复的 union-find + line-box intersection 逻辑提取为
  `analyze_component_grouping()` 和 `axis_box_of_cell()` helper。

### 4. `PairEventJob`

职责：

- 在 GPU pipeline 开始前立即启动 pair thread，保留原有 overlap；
- 复制主 `Budget`，并将 `pair_budget.stop` 指向内部 `cancel_`；
- 后台执行 `critical_events(..., include_triples=false)`；
- 捕获异常到 `exception_ptr`；
- 普通路径显式 `join()`，随后把 pair Budget 统计按原字段合并回主 Budget；
- 析构函数执行 `cancel + join` 且不抛出；
- `ok()`、`exception()`、`events()` 语义对应原来的
  `pair_events_ok`、`pair_error`、`pair_events`；
- 未改成串行执行，source lines/options/backend 语义未改。

### 5. `AngleVerifier`

职责：

- 同时服务 GPU root angles 和 pair events；
- 用 `bit_cast<uint64_t>(angle)` 去重；`seen_` 生命周期覆盖整个 arrangement；
- pending 为空时返回 `excluded`；
- 保持 `max_thread_count`、`thread_count` 计算；
- 保持 worker pool 与 jthread fallback 两条路径；
- worker 只写自己的 `outcomes[i]`，`possible_found` 早退和 local Budget
  早退语义不变；
- 保持 `angles_examined`、`exact_verify_ms`、`unresolved_` 统计；
- `at_angle` 仍使用 prepared solid bounds/index/exact geometry、原始 moving
  和 `center_domain_bbox/center_local`。

### 6. `GpuBatchPipeline`

职责：

- 保留 `make_combined_batch()` 的 job/k-index 映射；
- 保留 `jobs_per_dispatch=16384` 和 `dispatches_per_readback=options.readback_group`；
- 保留 small-batch 同步路径及 `enable_small_batch_fast_path` 条件；
- 保留默认 producer/consumer pipeline；
- 保留 ready queue 上限 512；
- 保留 `cancel_producer`、`producer_error`、`producer_done` 和条件变量通知顺序；
- 保留 `enumeration_wait_ms`、`pipeline_wait_ms` 统计；
- 保留每 4 个 batch 的日志频率；
- 保留 `run_compact_roots` 的全部调用参数和 readback 行为；
- 预算结束安全 join producer 并返回 unresolved，不当作 excluded；
- `stop_producer()` 幂等；析构函数再次兜底 cancel + join。

### 7. `publish_arrangement_stats()` / `finalize_arrangement_result()`

- 所有 `GateStats` 映射字段和复制顺序保持原样；
- final outcome 规则保持：
  `verify_result == excluded && unresolved ? unresolved : verify_result`；
- budget 结束路径仍返回 unresolved；
- pair event 未完成仍返回 unresolved；
- 异常仍通过 `exception_ptr` 原样 rethrow。

## 重构后的 check_gpu_arrangement 编排

当前薄编排函数顺序：

1. `prepare_arrangement()`；
2. 启动 `PairEventJob`；
3. `prepare_gpu_free_space_input()`；
4. `compute_free_space_diagnostics()`；
5. `publish_arrangement_stats()`；
6. geometry upload + `TripleBatches`；
7. 构造 `AngleVerifier`；
8. `GpuBatchPipeline::run()`；
9. pipeline 早退直接返回其结果；正常完成后检查预算；
10. pair event join、异常传播、Budget 统计合并、publish；
11. pair events 使用同一 verifier 验证；
12. `finalize_arrangement_result()` 合成最终结果。

## 生命周期与早退安全

### Pair event

- 构造即启动后台线程；
- 正常路径显式 join 后读取 events/exception 并合并 Budget；
- 函数任意早退或异常展开时，`PairEventJob::~PairEventJob()` 执行
  `cancel_.store(true)` 和 `thread_.join()`；
- 不会泄漏 `std::jthread`。

### GPU producer/consumer

- producer 线程、queue、mutex/cv、cancel 和 error 均由
  `GpuBatchPipeline` 对象持有；
- 普通路径 `stop_producer()` 先设置 cancel、取消 triple enumeration、
  notify、join producer，再检查 `producer_error_`；
- pipeline 早退时同样调用 `stop_producer()`；
- 析构函数兜底调用幂等的 `stop_producer()`；
- 预算到期不会留下运行中的 producer，也不会把不完整结果返回为 excluded。

## baseline 对比工具

新增：

- `tools/compare_nofit_gate_results.py`

用法：

```bash
python3 tools/compare_nofit_gate_results.py \
  --baseline runs/.../result.json \
  --candidate runs/.../result.json
```

行为：

- 递归比较完整 JSON；
- JSON object 键顺序不敏感，array 顺序敏感；
- 忽略纯 timing 字段：所有 `*_ms`，包括 `wall_ms`、`root_parse_ms`、
  `exact_verify_ms`、`gpu_*_ms`、`pipeline_wait_ms`、`localization_ms`、
  cache lookup/compute/store ms；
- cache entries/bytes、hits/misses、triples、roots、angles、outcome、
  effective_options 等稳定字段默认严格比较；
- 打印第一处差异并返回非零退出码；
- 支持单 case 与 4 samples；
- 对 limited-budget 且所有 GPU case 均为 unresolved 的双 baseline/candidate，
  自动忽略仅表示“跑到哪一步”的 partial-progress 计数（例如
  `gpu_root_records_returned`、`angles_checked_against_polygon`、
  `numerically_uncertain_triples_recomputed`），但仍严格比较 outcome、
  arrangement 入口、localization/cache、local solids、eroded cells、
  effective_options 等不变量；可用 `--strict-budget-progress` 关闭该模式。

验证：

- 6 个 baseline 对自身比较全部 PASS；
- 人为把 `triples_generated` 加 1，工具正确打印第一处差异并返回非零；
- full、4 samples、cache-off、warm、config smoke、budget smoke 与 baseline
  比较均 PASS。

## 构建与回归

### 主程序构建

```bash
powershell.exe -NoProfile -ExecutionPolicy Bypass -File ./build.ps1 -Fast
```

结果：成功。日志：`.build-tmp/round4-build-main.log`。

### compact GPU 门禁编译

```bash
/mnt/d/msys64/ucrt64/bin/g++.exe -std=c++20 -O3 -DNDEBUG -pthread -static \
  -march=native -flto -o .build-tmp/face-nofit-layout-compact.exe \
  tests/face-cavity-gpu.cpp -ld3d11 -ld3dcompiler -ldxgi
```

结果：成功。日志：`.build-tmp/round4-build-gate-final.log`。

### 单元/回归测试

| 测试 | 结果 |
|---|---|
| `face-nofit-gate-options-regression.exe` | PASS |
| `nofit-backend-regression.exe` | PASS |
| `face-localization-cache-regression.exe` | PASS |
| `nofit-filter-regression.exe` | 4 个 PASS |
| `cavity-packer.exe --selftest` | tests=28, failures=0, passed=true |

自定义回归输出：

```text
PASS: fast pair-event generator covers exhaustive pair equations
PASS: concave, diagonal, tangent, split-cavity and hole fixtures
PASS: boundary-feature filtering agrees with unfiltered fixtures
PASS: cell-local at_angle agrees with full-solid path (352 angle/fixture comparisons)
```

## Full debug 对比

命令：

```bash
.build-tmp/face-nofit-layout-compact.exe --nofit-layout-gate \
  tests/face-nofit-roots-compact-gpu.hlsl \
  runs/seti-scad-direct-20261128-221805/full/input.json \
  runs/seti-cavity-time-budget-ab-20261129-035946/ms-15000/checkpoint.bin \
  0 debug 1
```

结果：

- `runs/seti-nofit-check-gpu-arrangement-refactor-final-full-20261130-004000/result.json`
- `runs/seti-nofit-check-gpu-arrangement-refactor-final-full-20261130-004000/debug.log`

| 指标 | 本轮值 | baseline |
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
| cache hits / misses / bypasses | 0 / 3 / 0 | 0 / 3 / 0 |
| cache entries / bytes | 6 / 3,401,216 | 6 / 3,401,216 |
| geometry cache entries / bytes | 3 / 88,256 | 3 / 88,256 |
| line cache entries / bytes | 3 / 3,312,960 | 3 / 3,312,960 |
| free_space_local_line_triples_upper | 20,432,109,388 | 20,432,109,388 |
| numerically_uncertain_triples_recomputed | 165,599 | 165,599 |
| verify_worker_pool | true | true |
| compact_readback_group_size | 14 | 14 |

`tools/compare_nofit_gate_results.py`：PASS。

## 4 samples 对比

命令：

```bash
.build-tmp/face-nofit-layout-compact.exe --nofit-layout-gate \
  tests/face-nofit-roots-compact-gpu.hlsl \
  runs/seti-scad-direct-20261128-221805/full/input.json \
  runs/seti-cavity-time-budget-ab-20261129-035946/ms-15000/checkpoint.bin \
  0 debug 4
```

结果：

- `runs/seti-nofit-check-gpu-arrangement-refactor-final-4samples-20261130-004100/result.json`
- `runs/seti-nofit-check-gpu-arrangement-refactor-final-4samples-20261130-004100/debug.log`

4 个 case 全部 `excluded`。每个 case 的稳定字段：

- triples = 7,373,340；
- root records = 225,625；
- angles checked = 124,830；
- support lines = 19,824；
- localized lines = 1,080；
- local solids = 102；
- eroded cells = 91；
- moving inscribed radius = 34.799992861025；
- cache hits/misses = 0/3；
- cache entries/bytes = 6/3,401,216、12/6,802,432、
  17/9,105,016、20/9,193,272。

`tools/compare_nofit_gate_results.py`：PASS（4 cases）。

## cache-off 4 samples

命令：

```bat
cmd.exe /c "set NOFIT_DISABLE_CAVITY_LOCALIZATION_CACHE=1&& .build-tmp\face-nofit-layout-compact.exe --nofit-layout-gate tests\face-nofit-roots-compact-gpu.hlsl runs\seti-scad-direct-20261128-221805\full\input.json runs\seti-cavity-time-budget-ab-20261129-035946\ms-15000\checkpoint.bin 0 debug 4"
```

结果：

- `runs/seti-nofit-check-gpu-arrangement-refactor-final-cache-off-20261130-004200/result.json`
- `runs/seti-nofit-check-gpu-arrangement-refactor-final-cache-off-20261130-004200/debug.log`

符合预期：

- 4 cases 全部 excluded；
- `effective_options.localization_cache_enabled=false`；
- 每 case `bypasses=3`、`hits=0`、`misses=0`；
- 每 case `entries=0`、`bytes=0`；
- 算法稳定字段与 cache-on 一致。

`tools/compare_nofit_gate_results.py`：PASS（4 cases）。

## warm probe

命令：

```bat
cmd.exe /c "set NOFIT_CAVITY_CACHE_WARM_PROBE=1&& .build-tmp\face-nofit-layout-compact.exe --nofit-layout-gate tests\face-nofit-roots-compact-gpu.hlsl runs\seti-scad-direct-20261128-221805\full\input.json runs\seti-cavity-time-budget-ab-20261129-035946\ms-15000\checkpoint.bin 0 debug 1"
```

结果：

- `runs/seti-nofit-check-gpu-arrangement-refactor-final-warm-20261130-004300/result.json`
- `runs/seti-nofit-check-gpu-arrangement-refactor-final-warm-20261130-004300/debug.log`

| probe | outcome | hits | misses | geometry hits | full-line hits | entries/bytes |
|---|---|---:|---:|---:|---:|---:|
| cold | excluded | 0 | 3 | 0 | 0 | 6 / 3,401,216 |
| warm_repeat | excluded | 3 | 0 | 3 | 3 | 6 / 3,401,216 |

cold/warm 的 outcome、arrangements、triples、root records、angles、support/localized
lines、local solids、eroded cells、inscribed radius 全部一致。warm
`localization_ms` 明显低于 cold（wall 不作硬阈值）。

`tools/compare_nofit_gate_results.py`：PASS。

## 配置 smoke

命令：

```bat
cmd.exe /c "set NOFIT_DISABLE_VERIFY_POOL=1&& set NOFIT_READBACK_GROUP=7&& .build-tmp\face-nofit-layout-compact.exe --nofit-layout-gate tests\face-nofit-roots-compact-gpu.hlsl runs\seti-scad-direct-20261128-221805\full\input.json runs\seti-cavity-time-budget-ab-20261129-035946\ms-15000\checkpoint.bin 0 debug 1"
```

结果：

- `runs/seti-nofit-check-gpu-arrangement-refactor-final-config-smoke-20261130-004400/result.json`
- `runs/seti-nofit-check-gpu-arrangement-refactor-final-config-smoke-20261130-004400/debug.log`

符合预期：

- outcome=excluded；
- `effective_options.verify_worker_pool=false`；
- `effective_options.readback_group=7`；
- `compact_readback_group_size=7`；
- triples=7,373,340、root records=225,625、angles=124,830；
- 稳定算法字段与 baseline 一致。

`tools/compare_nofit_gate_results.py`：PASS。

## component diagnostic smoke

额外用 `NOFIT_COMPONENT_DIAG=1` 跑了 full debug 1：

- 结果：`.build-tmp/round4-component-diag-smoke/result.json`
- 日志：`.build-tmp/round4-component-diag-smoke/debug.log`
- union-find/free-space component grouping 和 eroded free-space grouping 均正常执行；
- outcome=excluded、arrangements=3、triples=7,373,340、root records=225,625、
  angles=124,830，与 component_diag=false 的 full baseline 算法字段一致。

## 500 ms budget smoke

命令：

```bash
.build-tmp/face-nofit-layout-compact.exe --nofit-layout-gate \
  tests/face-nofit-roots-compact-gpu.hlsl \
  runs/seti-scad-direct-20261128-221805/full/input.json \
  runs/seti-cavity-time-budget-ab-20261129-035946/ms-15000/checkpoint.bin \
  500 debug 1
```

结果：

- `runs/seti-nofit-check-gpu-arrangement-refactor-final-budget-20261130-004500/result.json`
- `runs/seti-nofit-check-gpu-arrangement-refactor-final-budget-20261130-004500/debug.log`

关键值：

```text
outcome = unresolved
arrangements = 2
cache hits / misses / bypasses = 0 / 2 / 0
cache entries = 4
cache bytes = 2,248,848
geometry entries / bytes = 2 / 57,992
full-line entries / bytes = 2 / 2,190,856
cavity_localized_support_lines = 840
local_verification_solids = 62
cavity_eroded_cells = 79
```

进程正常退出；没有 partial/unresolved cache entry。预算截断点导致的
partial-progress 计数（GPU root records、CPU fallback 等）与另一次 baseline
运行可能不同，这是 wall-clock 截断的预期结果；`outcome`、cache 状态、
localization 输入、本地 solids/eroded cells、effective_options 等不变量严格一致。

`tools/compare_nofit_gate_results.py`：PASS（unresolved-budget progress 模式）。

## 全部结果路径

- full debug：
  `runs/seti-nofit-check-gpu-arrangement-refactor-final-full-20261130-004000/`
- 4 samples：
  `runs/seti-nofit-check-gpu-arrangement-refactor-final-4samples-20261130-004100/`
- cache-off：
  `runs/seti-nofit-check-gpu-arrangement-refactor-final-cache-off-20261130-004200/`
- warm probe：
  `runs/seti-nofit-check-gpu-arrangement-refactor-final-warm-20261130-004300/`
- 配置 smoke：
  `runs/seti-nofit-check-gpu-arrangement-refactor-final-config-smoke-20261130-004400/`
- 500 ms budget smoke：
  `runs/seti-nofit-check-gpu-arrangement-refactor-final-budget-20261130-004500/`

构建/测试日志：

- `.build-tmp/round4-build-main.log`
- `.build-tmp/round4-build-gate-final.log`
- `.build-tmp/round4-build-gate-options.log`
- `.build-tmp/round4-build-backend.log`
- `.build-tmp/round4-build-loc-cache.log`
- `.build-tmp/round4-build-filter.log`
- `.build-tmp/round4-run-gate-options.log`
- `.build-tmp/round4-run-backend.log`
- `.build-tmp/round4-run-loc-cache.log`
- `.build-tmp/round4-run-filter.log`
- `.build-tmp/round4-run-selftest.json`

## 修改文件

新增：

- `tools/compare_nofit_gate_results.py`
- `NOFIT_CHECK_GPU_ARRANGEMENT_REFACTOR_REPORT.md`

修改：

- `tests/face-nofit-layout-gate.hpp`
  - 新增 `PreparedArrangement` / `prepare_arrangement()`；
  - 新增 `PairEventJob`；
  - 新增 `GpuFreeSpaceInput` / `prepare_gpu_free_space_input()` /
    `compute_free_space_diagnostics()`；
  - 新增 `analyze_component_grouping()` / `axis_box_of_cell()`；
  - 新增 `publish_arrangement_stats()` / `finalize_arrangement_result()`；
  - 新增 `AngleVerifier` 和 `GpuBatchPipeline`；
  - `check_gpu_arrangement()` 改为 61 行编排函数。

未修改：

- `src/` 下任何生产代码；
- exact prune、Minkowski/no-fit、真实轮廓验证、临界角数学；
- GPU kernel/shader/readback group；
- verify pool 算法；
- localization/cache 语义；
- backend 注入位置；
- GateOptions 解析语义和 JSON 字段。

## 仍保留的结构债

1. `GpuBatchPipeline` 仍约 269 行，内部同时包含 small-batch、producer/consumer、
   root parse 和 exact verify 交接；后续可再拆成 `RootBatchParser` 与
   `GpuProducerQueue` 两个更小对象。
2. `compute_free_space_diagnostics()` 中的 eroded free-space 诊断仍较长；它只在
   `component_diag=true` 时执行，本轮只合并了重复 union-find/line-box helper。
3. `gate_stats`、`gate_debug`、`gate_device` 仍是既有 gate 测试全局；本轮没有
   新增全局可变状态，但这些既有全局未来仍可收敛为显式 context。

## 行为是否完全不变

是。除 limited-budget 运行中必然随 wall-clock 截断点变化的 partial-progress
计数外，所有稳定算法字段、cache 统计、JSON 字段、effective_options 和结果
语义均与第四部分 baseline 一致。预算结束仍返回 unresolved，未误报 excluded；
早退/异常路径的 pair 与 producer 线程均由 RAII 安全回收。
