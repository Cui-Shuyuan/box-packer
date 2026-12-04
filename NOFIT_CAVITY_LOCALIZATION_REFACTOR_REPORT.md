# NOFIT cavity localization 第一部分重构报告

日期：2026-11-30

## 结论

本轮完成了 cavity localization + 两级 cache 从测试 gate 到正式模块的抽取，并用同一个通用有界 LRU 替换了原先两份近似的 cache 实现。

行为保持结果：

- 同一难例 outcome = `excluded`；
- arrangements = 3；
- triples = 7,373,340；
- GPU root records = 225,625；
- angles checked = 124,830；
- 4 samples 的 outcome、候选/root/angle、局部线、local solids、eroded cells、inscribed radius 与重构前 baseline 逐 case 完全一致；
- cache-on 的 hit/miss/entries/bytes 统计与 baseline 完全一致；
- cache-off 算法稳定字段与 cache-on 完全一致；
- warm probe 3/3 geometry hit、3/3 full-line hit、0 miss，所有 localization 输出 bit-exact；
- 500 ms smoke 仍为 `unresolved`，没有把 partial/unresolved 结果写入 cache。

## 改动文件与目标结构

新增：

- `src/bounded_lru_cache.hpp`（150 行）
  - 通用 `packing_tools::BoundedLruCache<Key, Value, Hash, Equal, PayloadBytes>`；
  - 两个 cache 共用此实现。
- `src/face_localization.hpp`（640 行）
  - 正式 localization 模块；
  - 所有 key、exact equality、preparation、line filtering、两级 cache facade、统计 snapshot；
  - 不依赖 `gate_stats`、`gate_debug` 或 gate 全局变量。
- `tests/face-localization-cache.cpp`（132 行）
  - 不经过 layout gate 的轻量 cold/warm 回归 fixture。

修改：

- `src/face_tiling.hpp`
  - 在 `namespace face_tiling` 定义完成后 include 新模块：`#include "face_localization.hpp"`。
- `tests/face-nofit-layout-gate.hpp`
  - 删除 gate 内本地的 localization/cache 实现，只保留薄适配层、GateStats 映射、debug log callback 和原 gate fixture。

目标结构：

```text
src/bounded_lru_cache.hpp       通用有界 LRU
src/face_localization.hpp      cavity localization + 两级 cache 正式模块
src/face_tiling.hpp            production include 入口
tests/face-nofit-layout-gate.hpp
                                门禁薄适配、统计映射、JSON 输出
tests/face-localization-cache.cpp
                                gate 之外的模块回归
```

## 新模块 API

命名空间：`face_tiling::localization`

公开类型/函数：

```cpp
struct AxisBox;

struct CavityLocalizationPreparation {
    bool complete;
    cavity_nofit::InscribedDisk inscribed;
    double inscribed_radius;
    size_t eroded_cells;
    Vec2 center_local;
    double center_radius;
    AxisBox center_bbox;
    bool has_center_bbox;
    vector<AxisBox> cell_boxes;
    cavity_nofit::Pieces eroded_free_cells;
};

struct LineLocalizationResult {
    vector<cavity_nofit::Line> lines;
    bool used;
    size_t eroded_cells;
    double inscribed_radius;
    Vec2 center_local;
    double center_radius;
    AxisBox center_bbox;
    bool has_center_bbox;
};

struct CacheOptions;
struct LocalizationCacheStats;
struct LocalizationCacheSnapshot;
struct LocalizationDiagnostics;

GeometryCacheKey make_cavity_geometry_cache_key(...);
GeometryCacheKey make_sorted_cavity_geometry_key(...);
bool same_f64_bits(double,double);
bool same_line_exact(const Line&,const Line&);
bool same_lines_exact(const vector<Line>&,const vector<Line>&);

CavityLocalizationPreparation prepare_cavity_localization(...);
LineLocalizationResult filter_support_lines_by_cavity(...);
LineLocalizationResult localize_support_lines_by_inscribed_cavity(
    const vector<Line>& all_lines,
    const Pieces& solids,
    const Pieces& moving,
    cavity_filter::Window room,
    Budget& budget,
    const LocalizationDiagnostics* diagnostics = nullptr);

bool cavity_localization_cache_disabled();
LocalizationCacheSnapshot cavity_localization_cache_snapshot();
void cavity_localization_cache_clear();
```

诊断日志不写回 gate：`LocalizationDiagnostics::on_geometry_key` 是可选函数指针回调；gate 适配层在 debug 模式下传入自己的 logger。

## 通用有界 LRU 设计

`src/bounded_lru_cache.hpp`：

```cpp
template<class Key,class Value,class Hash=std::hash<Key>,
         class Equal=std::equal_to<Key>,
         class PayloadBytes=DefaultLruPayloadBytes<Key,Value>>
class BoundedLruCache;
```

实现要点：

1. `std::vector<Entry>` 保存 entry，`std::unordered_map<uint64_t, vector<size_t>>` 保存 hash bucket。
2. hash 只用于选择 bucket，不参与命中判定。
3. `get()` 先按 hash 找 bucket，再对 bucket 中每个候选调用 `Equal` 完整比较 Key。
4. `put()` 在已有完整相等 key 时原位替换；否则插入新 entry。
5. LRU tick 单调递增；超过 entry 或 byte 上限时淘汰最小 tick。
6. `Snapshot` 返回 `entries / bytes / inserts / evictions`。
7. `clear()` 清空 entry、bucket、字节数、tick 和插入/淘汰计数。
8. 每个 entry 的 payload 由 `PayloadBytes` policy 自定义；generic cache 再加 `sizeof(Entry)`。
9. 构造和查询异常由调用模块捕获并回退到完整计算路径。

geometry cache 和 full-line cache 都使用同一个 `BoundedLruCache` 模板：

```cpp
using GeometryLru = BoundedLruCache<
    GeometryCacheKey, CavityLocalizationPreparation,
    std::hash<GeometryCacheKey>, std::equal_to<GeometryCacheKey>,
    GeometryCachePayloadBytes>;

using FullLineLru = BoundedLruCache<
    FullLineCacheKey, LineLocalizationResult,
    FullLineCacheHash, FullLineCacheEqual,
    FullLineCachePayloadBytes>;
```

没有保留两份复制粘贴的 cache 类。

## key / value 与 collision-safety

### Geometry cache key

`make_cavity_geometry_cache_key()` 构造一个完整 byte string，按输入顺序包含：

- cache algorithm version = 2；
- `cavity_filter::margin` 的 double bit pattern；
- room 的 `lo.x / lo.y / hi.x / hi.y` double bit pattern；
- moving 的 piece 数量、每 piece 顶点数量、每顶点 `x/y` double bit pattern；
- solids 的 piece 数量、每 piece 顶点数量、每顶点 `x/y` double bit pattern。

key 的存储是 `std::string`，命中比较是 byte-for-byte string equality。hash 仅在 `unordered_map` 中选 bucket。

### Full-line cache key

`FullLineCacheKey` 拥有：

- 完整 geometry key；
- support-line 数量与顺序；
- 每条 line 的 `normal`、`point`、`base`、`rotating`；
- `kind`、`domain_state`、`domain_begin`、`domain_length`；
- `has_feature`、`feature_is_segment`、`feature_a/b`；
- `has_moving_feature`、`moving_feature_is_segment`、`moving_feature_a/b`。

double 字段按 `bit_cast<uint64_t>` 比较，bool/enum 做值比较；line 序列逐条、逐字段比较。`same_lines_exact()` 不做近似比较。

### collision-safety 证明

命中路径为：

```text
hash -> bucket -> candidate entries -> Equal(entry.key, probe)
```

- 只有 hash 相同、但完整 key 不相同时，`Equal` 返回 false，继续查找或 miss；
- 不存在“64-bit hash 相同即命中”的分支；
- geometry key 最后用完整 `std::string` 比较；
- full-line key 最后用完整 geometry key + 完整 ordered line sequence 比较。

因此 hash collision 只会增加 bucket 内扫描量，不会产生错误命中或错误值。

### value 所有权

两类 value 都拥有自己的 `vector`/`Pieces`/`string` 数据，不保存临时指针或引用。full-line lookup 时使用的 `FullLineCacheLookupKey` 只持有调用期间临时引用；真正插入的 `FullLineCacheKey` 会复制并拥有 geometry key 和 source-line 序列。

## thread-local 与内存上限

模块内 cache/stats 均为 thread-local：

```cpp
inline thread_local GeometryLru g_cavity_geometry_cache(16, 24 MiB);
inline thread_local FullLineLru g_full_line_localization_cache(8, 32 MiB);
inline thread_local LocalizationCacheStats g_cavity_localization_cache_stats;
```

- 无共享可写状态、无锁；
- geometry cache：最多 16 entries / 24 MiB；
- full-line cache：最多 8 entries / 32 MiB；
- 每个 entry 同时受 entry count 和 estimated byte count 约束；
- byte 估算包含 key、value、支持线、eroded cells 和 cell boxes 的容量；
- 本轮最终 baseline 对应的 cache bytes 仍为 `3,401,216`，与重构前完全一致。

## gate 删除/迁移内容

从 `tests/face-nofit-layout-gate.hpp` 删除并迁移：

- `CavityLocalizationPreparation`；
- `LineLocalizationResult`；
- cache key 构造（ordered 与 sorted digest key）；
- line 字段 exact equality；
- line hash；
- `CavityGeometryCache`；
- `FullLineLocalizationCache`；
- cache stats / snapshot / clear；
- `prepare_cavity_localization()`；
- `filter_support_lines_by_cavity()`；
- `localize_support_lines_by_inscribed_cavity()` 的 cache 与回退逻辑。

量化：

- gate 从 2,728 行降至 2,076 行；
- 删除原有 localization/cache 机械实现约 702 行（diff 删除 690 行，新增薄适配 38 行）；
- gate 净减少 652 行；
- 新增模块 `face_localization.hpp` 640 行 + `bounded_lru_cache.hpp` 150 行，二者是正式模块，不是 gate 内重复实现。

gate 现在只保留：

- `LocalizationDiagnostics` callback 到 `gate_log()` 的适配；
- 模块 snapshot → `GateStats` 字段映射；
- 原 cold/warm 门禁 fixture；
- JSON 与 debug log 原字段输出。

所有 JSON key 均未删除、未重命名。

## cold / warm fixture

新增 `tests/face-localization-cache.cpp`，不经过 layout gate，直接 include production 单 translation unit 后调用 `face_tiling::localization` API。

验证内容：

1. 清空 cache 后 cold 调用必须 miss；
2. cold 成功结果必须 cause geometry cache + full-line cache 各插入 1 条；
3. warm 调用必须 geometry hit 和 full-line hit，且 miss 不增加；
4. warm 的 `used`、`eroded_cells`、`inscribed_radius`、`center_local`、`center_radius`、`center_bbox`、`has_center_bbox` 和每条 line 的全部字段与 cold bit-exact；
5. 修改 support-line 的一个字段后，geometry cache 仍 hit，但 full-line cache 必须 miss，证明 line key 逐字段参与 exact equality；
6. geometry key 对完整 moving geometry 字段变化敏感。

实际输出：

```text
PASS: cold miss, warm two-level hit, exact-key line invalidation, bit-exact localization
```

编译/运行日志：

- `.build-tmp/refactor-build-loc-regression.log`
- `.build-tmp/refactor-run-loc-regression.log`

gate 内原 fixture 也已增强为显式检查 cold miss、cold 两级插入、warm geometry hit 和 warm full-line hit。

## 完整 debug 门禁指标

命令：

```bash
.build-tmp/face-nofit-layout-compact.exe --nofit-layout-gate \
  tests/face-nofit-roots-compact-gpu.hlsl \
  runs/seti-scad-direct-20261128-221805/full/input.json \
  runs/seti-cavity-time-budget-ab-20261129-035946/ms-15000/checkpoint.bin \
  0 debug 1
```

结果：

- `runs/seti-nofit-cavity-localization-refactor-full-20261130-001500/result.json`
- `runs/seti-nofit-cavity-localization-refactor-full-20261130-001500/debug.log`

| 指标 | 值 |
|---|---:|
| outcome | excluded |
| arrangements | 3 |
| triples | 7,373,340 |
| root records | 225,625 |
| angles checked | 124,830 |
| root_parse_ms | 90.5862 |
| exact_verify_ms | 156.5 |
| gpu_readback_ms | 341.2928 |
| gpu_kernel_ms | 288.67072 |
| wall_ms | 1010.4233 |
| cache hits / misses / bypasses | 0 / 3 / 0 |
| geometry hits / full-line hits | 0 / 0 |
| cache lookup / compute / store ms | 0.4551 / 8.3682 / 1.4166 |
| cache entries / bytes | 6 / 3,401,216 |
| geometry entries / bytes | 3 / 88,256 |
| full-line entries / bytes | 3 / 3,312,960 |
| localization_ms | 10.2412 |
| support_lines_after_filter | 19,824 |
| cavity_localized_support_lines | 1,080 |
| local_verification_solids | 102 |
| cavity_eroded_cells | 91 |
| moving_inscribed_radius | 34.799992861025 |

算法字段和 cache 统计与重构前 full baseline 完全一致；耗时字段受机器抖动影响，未作为固定值。

## 4 samples 门禁

命令：

```bash
.build-tmp/face-nofit-layout-compact.exe --nofit-layout-gate \
  tests/face-nofit-roots-compact-gpu.hlsl \
  runs/seti-scad-direct-20261128-221805/full/input.json \
  runs/seti-cavity-time-budget-ab-20261129-035946/ms-15000/checkpoint.bin \
  0 debug 4
```

结果：

- `runs/seti-nofit-cavity-localization-refactor-4samples-20261130-001600/result.json`
- `runs/seti-nofit-cavity-localization-refactor-4samples-20261130-001600/debug.log`

| case | outcome | triples | root records | angles | localized lines | local solids | eroded cells | cache hits/misses | cache entries/bytes |
|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | excluded | 7,373,340 | 225,625 | 124,830 | 1,080 | 102 | 91 | 0 / 3 | 6 / 3,401,216 |
| 2 | excluded | 7,373,340 | 225,625 | 124,830 | 1,080 | 102 | 91 | 0 / 3 | 12 / 6,802,432 |
| 3 | excluded | 7,373,340 | 225,625 | 124,830 | 1,080 | 102 | 91 | 0 / 3 | 17 / 9,105,016 |
| 4 | excluded | 7,373,340 | 225,625 | 124,830 | 1,080 | 102 | 91 | 0 / 3 | 20 / 9,193,272 |

逐 case 自动比较结果：

- 所有算法稳定字段与重构前 baseline 完全一致；
- support_lines_after_filter、cavity_localized_support_lines、local_verification_solids、cavity_eroded_cells、moving_inscribed_radius 完全一致；
- roots rejected by room/free-space/center-domain 均为 0 且一致；
- cache hits/misses/entries/bytes 统计口径与 baseline 完全一致。

## cache-off 对照

Windows 环境变量通过 `cmd.exe` 设置：

```bat
cmd.exe /c "set NOFIT_DISABLE_CAVITY_LOCALIZATION_CACHE=1&& .build-tmp\face-nofit-layout-compact.exe --nofit-layout-gate tests\face-nofit-roots-compact-gpu.hlsl runs\seti-scad-direct-20261128-221805\full\input.json runs\seti-cavity-time-budget-ab-20261129-035946\ms-15000\checkpoint.bin 0 debug 4"
```

结果：

- `runs/seti-nofit-cavity-localization-refactor-cache-off-4samples-20261130-001700/result.json`
- `runs/seti-nofit-cavity-localization-refactor-cache-off-4samples-20261130-001700/debug.log`

4 个 case 全部 `excluded`。outcome、arrangements、triples、root records、angles、support lines、localized lines、local solids、eroded cells、inscribed radius、roots rejected 各字段均与 cache-on 完全一致。

cache-off 统计为 `bypasses=3`/case、`entries=0`、`bytes=0`，符合关闭路径。

## warm probe 对照

命令：

```bat
cmd.exe /c "set NOFIT_CAVITY_CACHE_WARM_PROBE=1&& .build-tmp\face-nofit-layout-compact.exe --nofit-layout-gate tests\face-nofit-roots-compact-gpu.hlsl runs\seti-scad-direct-20261128-221805\full\input.json runs\seti-cavity-time-budget-ab-20261129-035946\ms-15000\checkpoint.bin 0 debug 1"
```

结果：

- `runs/seti-nofit-cavity-localization-refactor-warm-20261130-001800/result.json`
- `runs/seti-nofit-cavity-localization-refactor-warm-20261130-001800/debug.log`

| probe | outcome | wall_ms | localization_ms | hits | misses | geometry hits | full-line hits | cache entries/bytes |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| cold | excluded | 1020.1216 | 10.3326 | 0 | 3 | 0 | 0 | 6 / 3,401,216 |
| warm_repeat | excluded | 954.1353 | **1.9488** | **3** | **0** | **3** | **3** | 6 / 3,401,216 |

warm localization 下降约 **81.1%**。

warm 与 cold 的以下字段全部一致：

- outcome = excluded；
- arrangements = 3；
- triples = 7,373,340；
- root records = 225,625；
- angles = 124,830；
- support_lines_after_filter = 19,824；
- localized support lines = 1,080；
- local verification solids = 102；
- eroded cells = 91；
- moving inscribed radius = 34.799992861025；
- roots rejected 各计数均为 0；
- cache entries / bytes 一致。

## 500 ms 预算 smoke

命令：

```bash
.build-tmp/face-nofit-layout-compact.exe --nofit-layout-gate \
  tests/face-nofit-roots-compact-gpu.hlsl \
  runs/seti-scad-direct-20261128-221805/full/input.json \
  runs/seti-cavity-time-budget-ab-20261129-035946/ms-15000/checkpoint.bin \
  500 debug 1
```

结果：

- `runs/seti-nofit-cavity-localization-refactor-budget-20261130-001900/result.json`
- `runs/seti-nofit-cavity-localization-refactor-budget-20261130-001900/debug.log`

关键值：

```text
outcome = unresolved
wall_ms = 503.1851
arrangements = 2
cache hits = 0
cache misses = 2
cache bypasses = 0
cache entries = 4       # 2 geometry + 2 full-line
cache bytes = 2,248,848
geometry entries/bytes = 2 / 57,992
full-line entries/bytes = 2 / 2,190,856
cavity_localized_support_lines = 840
local_verification_solids = 62
cavity_eroded_cells = 79
```

进程正常退出。cache 中只有已完成且 budget 未过期的两次 localization；没有 partial/unresolved 条目。

## 全部测试命令与结果路径

### 1. 主程序构建

```bash
powershell.exe -NoProfile -ExecutionPolicy Bypass -File ./build.ps1 -Fast
```

结果：成功。日志：`.build-tmp/refactor-build-main.log`。

### 2. compact GPU 门禁编译

```bash
/mnt/d/msys64/ucrt64/bin/g++.exe -std=c++20 -O3 -DNDEBUG -pthread -static \
  -march=native -flto -o .build-tmp/face-nofit-layout-compact.exe \
  tests/face-cavity-gpu.cpp -ld3d11 -ld3dcompiler -ldxgi
```

结果：成功。日志：`.build-tmp/refactor-build-gate.log`。

### 3. 自定义回归

```bash
/mnt/d/msys64/ucrt64/bin/g++.exe -std=c++20 -O3 -DNDEBUG -pthread -static \
  -march=native -flto -o .build-tmp/nofit-filter-regression.exe \
  .build-tmp/nofit-filter-regression.cpp

.build-tmp/nofit-filter-regression.exe
```

结果：4 个 PASS。日志：

- `.build-tmp/refactor-build-filter-regression.log`
- `.build-tmp/refactor-run-filter-regression.log`

### 4. selftest

```bash
./bin/cavity-packer.exe --selftest
```

结果：`tests=28, failures=0, passed=true`。输出：`.build-tmp/refactor-selftest.json`。

### 5. 新模块 cold/warm fixture

```bash
/mnt/d/msys64/ucrt64/bin/g++.exe -std=c++20 -O3 -DNDEBUG -pthread -static \
  -march=native -flto -o .build-tmp/face-localization-cache-regression.exe \
  tests/face-localization-cache.cpp

.build-tmp/face-localization-cache-regression.exe
```

结果：PASS。日志：

- `.build-tmp/refactor-build-loc-regression.log`
- `.build-tmp/refactor-run-loc-regression.log`

### 6. 同一难例完整 debug 门禁

见上文。结果目录：

- `runs/seti-nofit-cavity-localization-refactor-full-20261130-001500/`

### 7. 4 samples 门禁

见上文。结果目录：

- `runs/seti-nofit-cavity-localization-refactor-4samples-20261130-001600/`

### 8. cache off 对照

见上文。结果目录：

- `runs/seti-nofit-cavity-localization-refactor-cache-off-4samples-20261130-001700/`

### 9. warm 路径验证

见上文。结果目录：

- `runs/seti-nofit-cavity-localization-refactor-warm-20261130-001800/`

### 10. 预算 smoke

见上文。结果目录：

- `runs/seti-nofit-cavity-localization-refactor-budget-20261130-001900/`

## 正确性约束逐项确认

1. 纯重构，不改变 localization 结果：4 samples 算法字段与 baseline 完全一致。
2. collision-safe：hash 只分桶，命中必须完整 key exact equality。
3. geometry key 仍包含 version、margin、room、moving/solids 完整有序几何；line filtering 仍使用 `1e-9` AxisBox tolerance，没有改用 `cavity_nofit::boxes_intersect` 的 `1e-6`。
4. full-line key 精确覆盖全部 line 字段和顺序，double 按 bit pattern 比较。
5. 只有完整成功、`result.used==true` 且 budget 未过期才插入。
6. 预算中止、cache 异常、fallback、unresolved 不写入。
7. cache/stats 使用 `thread_local`。
8. entry 数与总字节数双重上限。
9. cache value 拥有自己的数据。
10. cache key/get/put 异常被捕获并回退到完整计算路径。
11. `NOFIT_DISABLE_CAVITY_LOCALIZATION_CACHE=1` 与 `NOFIT_CAVITY_CACHE_WARM_PROBE=1` 行为保留。
12. 未修改 exact prune、Minkowski/no-fit、真实轮廓验证、临界角枚举、GPU kernel、verify worker pool、readback pipeline。
13. 未做 backend 接口、`PACKER_BENCH_GPU_NOFIT` 宏、`check_gpu_arrangement` 大拆分或 `Model::placements` 拆分。

## 未完成项与后续建议

本轮范围内没有未完成项。后续可考虑：

1. 将该模块接入真实搜索路径的更多重复 cavity 状态，观察跨 layout cache 命中率；
2. 根据实际命中情况把当前固定的 16/24 MiB、8/32 MiB 上限暴露为可配置参数；
3. 为 full-line cache 增加更细的命中/淘汰诊断；
4. 若后续确实出现跨 worker 复用需求，再评估共享 cache 的一致性与锁成本，本轮保持 thread-local 无锁设计。
