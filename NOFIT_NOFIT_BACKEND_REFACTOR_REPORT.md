# NOFIT explicit backend 注入重构报告

日期：2026-11-30

## 结论

本轮完成了 no-fit backend 的显式注入重构，移除了测试 GPU gate 对生产核心求解器的宏反向依赖：

- 删除 `PACKER_BENCH_GPU_NOFIT`；
- 删除 `benchmark_gpu_nofit()` forward declaration、调用宏、`#undef` 和 gate 底部桥接函数；
- 生产 `any_yaw` 只通过 `Budget::backend` 指针显式启用 backend；
- 生产程序默认 `backend == nullptr`，原 CPU 临界角路径不变；
- GPU gate 显式创建 `GpuNofitBackend` 并传入 `Model::has_geometric_cavity_room()`；
- backend 返回 `std::nullopt` 时继续原 CPU 路径；
- backend 返回 `Result` 时完整替代后续 CPU 结果，返回位置与旧宏完全一致；
- backend 异常原样传播，不被捕获或吞掉。

验收结果：

- `grep -RIn "PACKER_BENCH_GPU_NOFIT" src tests` 无输出；
- 新 backend 单元回归 PASS；
- 主程序构建成功；
- compact GPU gate 编译成功；
- localization cache 回归 PASS；
- 原自定义回归 4 个 PASS；
- selftest `tests=28, failures=0, passed=true`；
- 同一难例 complete debug：outcome=`excluded`、arrangements=3、triples=7,373,340、root records=225,625、angles checked=124,830，与上一轮 baseline 一致；
- 4 samples 全部 `excluded`，稳定算法字段与上一轮逐 case 一致；
- cache-off 4 samples 算法字段与 cache-on 一致；
- warm probe geometry hits=3、full-line hits=3、misses=0，稳定字段与 cold 一致；
- 500 ms smoke 正常退出，outcome=`unresolved`，没有 partial/unresolved localization 写入 cache。

## 改动文件

修改：

- `src/face_cavity_nofit.hpp`
  - 新增 `cavity_nofit::Backend` 接口；
  - `Budget` 尾部新增非拥有 `Backend* backend=nullptr`；
  - `any_yaw()` 在 `screen_support_lines(lines,budget)` 后显式调用 backend；
  - 删除旧 `PACKER_BENCH_GPU_NOFIT` 分支。
- `src/face_tiling.hpp`
  - `Model::has_geometric_cavity_room()` 尾部新增默认参数 `cavity_nofit::Backend* backend=nullptr`；
  - 构造 proof `Budget` 时设置 `budget.backend=backend`。
- `tests/face-cavity-gpu.cpp`
  - 删除 `benchmark_gpu_nofit()` forward declaration；
  - 删除 `PACKER_BENCH_GPU_NOFIT(...)` define 和 `#undef`；
  - 其他 `PACKER_BENCH_CAPTURE_*` 宏未改。
- `tests/face-nofit-layout-gate.hpp`
  - 新增 `GpuNofitBackend final : public cavity_nofit::Backend`；
  - gate GPU probe 显式传 backend；
  - gate CPU probe 不传 backend；
  - 删除旧的 `benchmark_gpu_nofit()` 桥接函数。

新增：

- `tests/face-nofit-backend.cpp`
  - 不依赖 D3D 的 backend 注入单元回归。
- `NOFIT_NOFIT_BACKEND_REFACTOR_REPORT.md`（本报告）。

未修改：

- GPU shader / kernel；
- readback group、verify worker pool、pair event 逻辑；
- exact prune、Minkowski/no-fit、真实轮廓验证、临界角数学；
- `Model::placements`；
- `face_localization.hpp` 的 cache 语义和 key；
- 现有 JSON / metrics 字段。

## 新 backend API

```cpp
namespace face_tiling::cavity_nofit {

struct Budget;
struct Line;

struct Backend {
    virtual ~Backend() = default;
    virtual std::optional<Result> try_any_yaw(
        const Polygon& outer,
        const Pieces& moving,
        const Pieces& solids,
        cavity_filter::Window room,
        const std::vector<Line>& lines,
        Budget& budget) = 0;
};

struct Budget {
    // ... existing fields unchanged ...
    // Added last, default-nullptr, non-owning, copied together with Budget.
    Backend* backend = nullptr;
};

}
```

接口契约：

- 返回 `std::nullopt`：backend 不处理，`any_yaw` 继续后续 CPU 临界角流程；
- 返回 `Result::possible/excluded/unresolved`：作为 `any_yaw` 的完整结果直接返回；
- backend 必须自行遵守 `Budget` 的 deadline / stop / checkpoint 约束；
- backend 不得改变传入 `outer/moving/solids/room/lines` 的语义；
- `Budget` 不拥有 backend；backend lifetime 必须长于所有携带其指针的 `Budget` 副本。

## 调用链

生产调用链现在为：

```text
Model::has_geometric_cavity_room(..., backend=nullptr)
  -> cavity_nofit::Budget budget{proof_deadline}
  -> budget.backend = backend
  -> cavity_nofit::check(...)
  -> cavity_nofit::any_yaw(...)
       -> at_angle(0) pre-screen
       -> free_space / support-line generation
       -> screen_support_lines(lines,budget)
       -> if (budget.backend) backend->try_any_yaw(...,lines,budget)
            -> nullopt: continue CPU critical_events/at_angle loop
            -> Result : return immediately
```

显式注入点位于：

```cpp
screen_support_lines(lines,budget);
if (budget.backend) {
    if (auto observed=budget.backend->try_any_yaw(
            outer,moving,solids,room,lines,budget)) return *observed;
}
vector<double> angles;
++budget.arrangements_started;
```

该位置、参数和返回时机与旧宏调用完全一致。backend 调用之前的 `at_angle(0)`、free-space、support-line 生成和 screening 均未改变；返回 `nullopt` 后的 `critical_events`、`at_angle`、预算检查也未改变。

## Budget 与 Model 注入方式

`Budget` 新成员放在聚合体末尾并有默认值，因此旧的 `Budget{deadline}` 初始化保持兼容。`Budget` 的普通复制会自然复制 backend 指针，不涉及所有权转移。

`Model::has_geometric_cavity_room()` 签名尾部新增：

```cpp
cavity_nofit::Backend* backend=nullptr
```

proof Budget 构造后显式设置：

```cpp
budget.backend=backend;
```

生产调用点不传该参数；collect、fixtures、CPU regression 也不传。没有 Model 长期成员或全局 backend 指针。

## GPU gate 适配

`tests/face-nofit-layout-gate.hpp` 新增：

```cpp
class GpuNofitBackend final : public cavity_nofit::Backend {
public:
    std::optional<cavity_nofit::Result> try_any_yaw(
            const cavity_nofit::Polygon& outer,
            const cavity_nofit::Pieces& moving,
            const cavity_nofit::Pieces& solids,
            cavity_filter::Window room,
            const std::vector<cavity_nofit::Line>& lines,
            cavity_nofit::Budget& budget) override {
        if (!gate_device) return std::nullopt;
        return check_gpu_arrangement(outer,moving,solids,room,lines,budget);
    }
};
```

gate probe：

- GPU 路径创建 `GpuNofitBackend backend`，显式传入 `model.has_geometric_cavity_room(...,&backend)`；
- CPU debug 路径传 `nullptr`，不启用 backend；
- `collect()`、fixtures、`verify_gpu_arrangement_fixtures()` 均不传 backend；
- `gate_device == nullptr` 时适配器返回 `nullopt`，等价于旧桥接函数行为；
- `check_gpu_arrangement()` 本身未拆分、未改 GPU kernel/readback/verify 逻辑。

## 删除的宏和旧调用

删除内容：

```cpp
// tests/face-cavity-gpu.cpp
static std::optional<...> benchmark_gpu_nofit(...);
#define PACKER_BENCH_GPU_NOFIT(...) benchmark_gpu_nofit(...)
#undef PACKER_BENCH_GPU_NOFIT

// src/face_cavity_nofit.hpp
#ifdef PACKER_BENCH_GPU_NOFIT
    if (auto observed=PACKER_BENCH_GPU_NOFIT(...)) return *observed;
#endif

// tests/face-nofit-layout-gate.hpp
static std::optional<...> benchmark_gpu_nofit(...) { ... }
```

验证证据：

```text
$ grep -RIn "PACKER_BENCH_GPU_NOFIT" src tests
（无输出，exit code 1）
```

同时 `grep -RIn "benchmark_gpu_nofit" src tests` 也无输出。其他 `PACKER_BENCH_CAPTURE_*` 宏未改动。

## Result 路径语义

| backend 状态 | 行为 |
|---|---|
| `backend == nullptr` | 不调用 backend，原 CPU `any_yaw` 流程 |
| `try_any_yaw()` 返回 `std::nullopt` | 继续原 CPU `critical_events` / `at_angle` 流程 |
| 返回 `Result::possible` | `any_yaw` 立即返回 `possible`，不再运行后续 CPU 流程 |
| 返回 `Result::excluded` | `any_yaw` 立即返回 `excluded` |
| 返回 `Result::unresolved` | `any_yaw` 立即返回 `unresolved` |
| backend 抛异常 | 异常从 `any_yaw` 原样向调用者传播 |

以上 `possible`、`excluded`、`unresolved` 和异常传播路径均由新回归覆盖。

## 新 backend 回归测试

文件：`tests/face-nofit-backend.cpp`

编译：

```bash
/mnt/d/msys64/ucrt64/bin/g++.exe -std=c++20 -O3 -DNDEBUG -pthread -static \
  -march=native -flto -o .build-tmp/nofit-backend-regression.exe \
  tests/face-nofit-backend.cpp
```

运行：

```bash
.build-tmp/nofit-backend-regression.exe
```

结果：

```text
PASS: default CPU path, explicit Result, nullopt fallback, support lines, Budget copy, exception
```

覆盖项：

1. `budget.backend == nullptr` 时，13x1 / 10x10 简单 fixture 走原 CPU 路径，得到 baseline `possible`，`arrangements_started=1`、`arrangements_completed=1` 且 `critical_angles>0`；
2. 显式 backend 返回 `Result::possible` 时，`any_yaw` 返回 `possible`，backend 只调用一次，后续 CPU arrangement 未启动；
3. backend 返回 `std::nullopt` 时，结果与无 backend 完全一致，且 critical angle、support-line、pair/triple、free-space 等确定性计数逐项一致；
4. backend 收到的 `lines` 非空，等于 `budget.support_lines_kept`，所有 line 字段有限且包含 `has_feature && has_moving_feature` 的 support-line 数据；
5. `Budget` 复制体保留 backend 指针，并通过复制体成功注入 `Result::excluded`；
6. 修改 support-line 副本字段可被 `same_line_exact` 观察到，而 backend 捕获的原始 line 保持不变；重复调用的注入语义不变；
7. `Result::unresolved` 作为完整结果直接返回；
8. backend 抛出 sentinel exception 时异常原样传播。

另有 `tests/face-localization-cache.cpp` 继续通过：

```text
PASS: cold miss, warm two-level hit, exact-key line invalidation, bit-exact localization
```

## 构建与回归结果

### 主程序构建

```bash
powershell.exe -NoProfile -ExecutionPolicy Bypass -File ./build.ps1 -Fast
```

结果：成功（exit 0）。日志：`.build-tmp/nofit-backend-build-main.log`。

### compact GPU gate 编译

```bash
/mnt/d/msys64/ucrt64/bin/g++.exe -std=c++20 -O3 -DNDEBUG -pthread -static \
  -march=native -flto -o .build-tmp/face-nofit-layout-compact.exe \
  tests/face-cavity-gpu.cpp -ld3d11 -ld3dcompiler -ldxgi
```

结果：成功（exit 0）。日志：`.build-tmp/nofit-backend-build-gate.log`。

### localization cache 回归

编译成功，运行输出：

```text
PASS: cold miss, warm two-level hit, exact-key line invalidation, bit-exact localization
```

日志：`.build-tmp/loc-cache-build.err`、`.build-tmp/loc-cache-run.out`。

### 原自定义回归

```bash
/mnt/d/msys64/ucrt64/bin/g++.exe -std=c++20 -O3 -DNDEBUG -pthread -static \
  -march=native -flto -o .build-tmp/nofit-filter-regression.exe \
  .build-tmp/nofit-filter-regression.cpp

.build-tmp/nofit-filter-regression.exe
```

结果：4 个 PASS：

```text
PASS: fast pair-event generator covers exhaustive pair equations
PASS: concave, diagonal, tangent, split-cavity and hole fixtures
PASS: boundary-feature filtering agrees with unfiltered fixtures
PASS: cell-local at_angle agrees with full-solid path (352 angle/fixture comparisons)
```

### selftest

```bash
./bin/cavity-packer.exe --selftest
```

结果：`tests=28, failures=0, passed=true`。输出：`.build-tmp/nofit-backend-selftest.json`。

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

- `runs/seti-nofit-backend-refactor-full-20261130-010000/result.json`
- `runs/seti-nofit-backend-refactor-full-20261130-010000/debug.log`

指标：

| 指标 | 本轮值 | 上一轮 baseline |
|---|---:|---:|
| outcome | excluded | excluded |
| arrangements | 3 | 3 |
| triples | 7,373,340 | 7,373,340 |
| GPU root records | 225,625 | 225,625 |
| angles checked | 124,830 | 124,830 |
| root_parse_ms | 83.9461 | 90.5862 |
| exact_verify_ms | 154.8429 | 156.5 |
| gpu_readback_ms | 280.9604 | 341.2928 |
| gpu_kernel_ms | 227.680256 | 288.67072 |
| wall_ms | 940.209 | 1010.4233 |
| cache hits / misses / bypasses | 0 / 3 / 0 | 0 / 3 / 0 |
| geometry hits / full-line hits | 0 / 0 | 0 / 0 |
| cache lookup / compute / store ms | 0.3767 / 8.4404 / 1.3790 | 0.4551 / 8.3682 / 1.4166 |
| cache entries / bytes | 6 / 3,401,216 | 6 / 3,401,216 |
| geometry entries / bytes | 3 / 88,256 | 3 / 88,256 |
| full-line entries / bytes | 3 / 3,312,960 | 3 / 3,312,960 |
| localization_ms | 10.1974 | 10.2412 |
| support_lines_after_filter | 19,824 | 19,824 |
| cavity_localized_support_lines | 1,080 | 1,080 |
| local_verification_solids | 102 | 102 |
| cavity_eroded_cells | 91 | 91 |
| moving_inscribed_radius | 34.799992861025 | 34.799992861025 |

耗时字段有正常机器抖动；所有稳定算法字段和 cache 统计与上一轮一致。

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

- `runs/seti-nofit-backend-refactor-4samples-20261130-010000/result.json`
- `runs/seti-nofit-backend-refactor-4samples-20261130-010000/debug.log`

| case | outcome | triples | root records | angles | support lines | localized lines | local solids | eroded cells | cache hit/miss | entries/bytes |
|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | excluded | 7,373,340 | 225,625 | 124,830 | 19,824 | 1,080 | 102 | 91 | 0 / 3 | 6 / 3,401,216 |
| 2 | excluded | 7,373,340 | 225,625 | 124,830 | 19,824 | 1,080 | 102 | 91 | 0 / 3 | 12 / 6,802,432 |
| 3 | excluded | 7,373,340 | 225,625 | 124,830 | 19,824 | 1,080 | 102 | 91 | 0 / 3 | 17 / 9,105,016 |
| 4 | excluded | 7,373,340 | 225,625 | 124,830 | 19,824 | 1,080 | 102 | 91 | 0 / 3 | 20 / 9,193,272 |

逐 case 与上一轮 baseline 一致：

- outcome = excluded；
- triples / root records / angles checked 一致；
- `support_lines_after_filter=19,824`；
- `cavity_localized_support_lines=1,080`；
- `local_verification_solids=102`；
- `cavity_eroded_cells=91`；
- `moving_inscribed_radius=34.799992861025`；
- roots rejected by room/free-space/center-domain 均为 0；
- cache hit/miss/entries/bytes 统计口径和数值一致。

## cache-off 对照

命令：

```bat
cmd.exe /c "set NOFIT_DISABLE_CAVITY_LOCALIZATION_CACHE=1&& .build-tmp\face-nofit-layout-compact.exe --nofit-layout-gate tests\face-nofit-roots-compact-gpu.hlsl runs\seti-scad-direct-20261128-221805\full\input.json runs\seti-cavity-time-budget-ab-20261129-035946\ms-15000\checkpoint.bin 0 debug 4"
```

结果目录：

- `runs/seti-nofit-backend-refactor-cache-off-20261130-010000/result.json`
- `runs/seti-nofit-backend-refactor-cache-off-20261130-010000/debug.log`

4 个 case 全部 `excluded`。每个 case 的稳定算法字段与 cache-on 完全一致：

- triples = 7,373,340；
- root records = 225,625；
- angles checked = 124,830；
- support_lines_after_filter = 19,824；
- cavity_localized_support_lines = 1,080；
- local_verification_solids = 102；
- cavity_eroded_cells = 91；
- moving_inscribed_radius = 34.799992861025；
- roots rejected 各计数 = 0。

cache-off 统计符合预期：每个 case `bypasses=3`、`entries=0`、`bytes=0`。

## warm probe 对照

命令：

```bat
cmd.exe /c "set NOFIT_CAVITY_CACHE_WARM_PROBE=1&& .build-tmp\face-nofit-layout-compact.exe --nofit-layout-gate tests\face-nofit-roots-compact-gpu.hlsl runs\seti-scad-direct-20261128-221805\full\input.json runs\seti-cavity-time-budget-ab-20261129-035946\ms-15000\checkpoint.bin 0 debug 1"
```

结果目录：

- `runs/seti-nofit-backend-refactor-warm-20261130-010000/result.json`
- `runs/seti-nofit-backend-refactor-warm-20261130-010000/debug.log`

| probe | outcome | wall_ms | localization_ms | hits | misses | geometry hits | full-line hits | entries/bytes |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| cold | excluded | 963.6941 | 10.6807 | 0 | 3 | 0 | 0 | 6 / 3,401,216 |
| warm_repeat | excluded | 872.7067 | **1.8846** | **3** | **0** | **3** | **3** | 6 / 3,401,216 |

warm localization 相比 cold 下降约 82.4%。warm 与 cold 的 outcome、arrangements、triples、root records、angles、support/localized lines、local solids、eroded cells、inscribed radius 和 roots rejected 计数全部一致。wall_ms 未作为硬阈值。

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

- `runs/seti-nofit-backend-refactor-budget-20261130-010000/result.json`
- `runs/seti-nofit-backend-refactor-budget-20261130-010000/debug.log`

关键值：

```text
outcome = unresolved
wall_ms = 502.8936
arrangements = 2
cache hits / misses / bypasses = 0 / 2 / 0
cache entries = 4        # 2 geometry + 2 full-line
cache bytes = 2,248,848
geometry entries / bytes = 2 / 57,992
full-line entries / bytes = 2 / 2,190,856
cavity_localized_support_lines = 840
local_verification_solids = 62
cavity_eroded_cells = 79
localization_ms = 6.9706
```

进程正常退出。cache 插入路径仍要求 localization fully completed 且 `budget.expired()==false`；本次只出现两个已完成 localization 的两级条目，没有 partial/unresolved 条目。

## 生产 / CPU / GPU 三路径一致性

- 生产路径：不传 backend，`Budget::backend==nullptr`，走原 CPU `any_yaw`；
- gate CPU 调试路径：不传 backend，仍走原 CPU `any_yaw`；
- gate GPU 路径：显式传入 `GpuNofitBackend`，在同一个 core 调用链、同一个注入点进入 `check_gpu_arrangement()`；
- backend `nullopt` 回退路径：与无 backend 的 CPU 结果和确定性计数逐项一致；
- backend 返回 `Result` 路径：完整替代后续 CPU 流程，位置与旧宏一致；
- 4 samples、cache-off、warm probe 和完整 debug 稳定算法字段均与上一轮 baseline 一致。

因此本轮达到：

- 生产 CPU 默认路径不变；
- GPU gate 行为不变；
- 生产求解器不再知道测试 benchmark / GPU gate 的存在；
- 同一函数不再因编译宏分叉。

## 后续建议（本轮未实现）

1. 下一轮如需拆分 `check_gpu_arrangement`，可将 GPU 的 root 枚举、readback parse、exact verify 阶段拆成独立接口，但本轮边界保持不动；
2. 可给 backend 增加显式 capability / diagnostics 描述，避免 gate 侧仅靠全局 `gate_device` 判定；
3. 若未来存在多个 backend，可在 `Model` 外层引入 RAII scoped injection，但当前显式参数已足够且不存在长期可变全局指针；
4. 可把 backend 回归加入固定 CI 的轻量测试集，与 D3D 门禁分离；
5. 不建议在本轮基础上继续扩大 `Budget` 的职责；backend 是唯一显式扩展点。

## 最终验收清单

- [x] `PACKER_BENCH_GPU_NOFIT` 在 `src/` 和 `tests/` 中完全删除；
- [x] 生产默认 `backend=nullptr`，CPU 行为不变；
- [x] GPU gate 通过显式 backend 走同一核心调用链；
- [x] `std::nullopt` 正确回退 CPU；
- [x] `Result` 完整替代后续 CPU 流程；
- [x] Budget 初始化/复制兼容，默认 backend=nullptr；
- [x] 新接口不依赖 gate、D3D、测试头文件或全局变量；
- [x] 主程序、compact GPU、自定义回归、cache 回归、selftest 全部通过；
- [x] 同一难例、4 samples、cache-off、warm probe、500 ms smoke 均符合预期；
- [x] 未启动 8 小时长跑，未做范围外重构。
