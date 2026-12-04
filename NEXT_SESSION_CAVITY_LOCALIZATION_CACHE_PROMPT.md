# 新会话任务 Prompt：跨 layout / 搜索状态的 cavity localization cache

你接手 Windows 工作区 `D:\3dprint\packing-tools\box-packer`，当前 WSL 路径：

```text
/mnt/d/3dprint/packing-tools/box-packer
```

这是一个 SETI 2D exact no-fit / cavity exact prune 求解器。用户已经明确：

- exact prune 不删除、不回退旧版本；
- 必须保持几何证明正确性；
- 不接受固定角度采样、XY 步进或递归细分角度替代完整临界角证明；
- 所有剪枝必须是保守必要条件，无法证明的事件继续保留；
- 预算结束/未完成必须返回 `unresolved`，保留分支；
- 真实轮廓验证、Minkowski/no-fit、相切、近平行、重根处理必须保留；
- 不要启动 8 小时长跑。

## 本轮任务

实现 **跨 layout / 搜索状态的 cavity localization cache**，目标复用重复或高度相似的 cavity 局部化计算，降低 per-arrangement 固定开销。

当前单 layout wall 约 2.1–2.5 s，其中：

- cavity localization + 局部几何准备约 110–149 ms / arrangement；
- 三个 arrangement 合计这部分约 330–390 ms；
- exact_verify 约 270–360 ms；
- root_parse 约 90–102 ms；
- pair graph / adjacency 约 100–140 ms / arrangement；
- triangle enumeration 约 80–160 ms / arrangement；
- GPU kernel + readback 约 280 ms，但大量已被流水线 overlap。

所以本轮不要继续做低收益优化，专注 cavity localization cache。

## 当前正确性 architecture

当前路径已经实现：

1. `moving_inscribed_disk()`：
   - 从 moving 的一个凸块质心取内接圆；
   - 返回 `InscribedDisk{center,radius}`。

2. `localize_support_lines_by_inscribed_cavity()`：
   - 用内接圆半径构造内接八边形；
   - 对每个 solid 做 Minkowski 膨胀并 convex hull；
   - 用 `free_space(room, inflated_solids, 2*margin)` 得到保守 eroded center domain；
   - 返回：
     - `LineLocalizationResult.lines` 局部支持线；
     - `used`；
     - `eroded_cells`；
     - `inscribed_radius`；
     - `center_local`；
     - `center_radius`；
     - `center_bbox`；
     - `has_center_bbox`。

3. 局部 line 筛选：
   - wall / unknown / 无 feature 线永远保留；
   - obstacle_fixed / wall 使用 feature_a/feature_b；
   - obstacle_rotating 使用 `line.point` 作为 solid source vertex；
   - 只保留 source feature bbox 与某个 eroded free cell bbox 相交的线；
   - erosion 失败/为空/无有效缩减时回退全局线。

4. exact_verify 局部化：
   - local supports → 重建 `SolidBoxIndex`、`PreparedExactGeometry`；
   - 只保留 `center_bbox` 扩展 `center_radius` 后可能碰撞的 local solids；
   - `at_angle` 新增 center-domain q 限制：
     `q in center_bbox - R(theta)*center_local`；
   - 仍然使用完整 room 和全部 moving pieces 做真实轮廓验证。

5. 支持线局部集同时用于 triangle enumeration 和 pair-event generation；pair event 仍走同样的 exact verify。

6. 当前 baseline（最新 verify pool 默认配置）：

```text
outcome = excluded
wall_ms ≈ 2,160–2,250
triples = 7,373,340
root records = 225,625
angles checked = 124,830
local support lines = 840–1,080
local verification solids = 63 / 62 / 102
exact_verify_ms ≈ 270–360
```

4 个 captured samples 均 `excluded`，wall 约 2.10–2.54 s。

关键结果/报告：

- `runs/seti-nofit-verifypool-full-20261129-230055/result.json`
- `runs/seti-nofit-verifypool-4samples-20261129-230155/result.json`
- `NOFIT_INSCRIBED_CAVITY_LOCALIZATION_REPORT.md`
- `NOFIT_LOCAL_EXACT_SOLIDS_REPORT.md`
- `NOFIT_VERIFY_POOL_REPORT.md`

## Cache 要缓存什么

优先缓存最贵、最稳定、跨 arrangement/layout 最可能重复的数据：

1. moving inscribed disk / octagon；
2. each solid 的 octagon-inflated convex hull；
3. eroded free-space cells；
4. `LineLocalizationResult` 的全部 field；
5. 可选：local verification solids indices；
6. 可选：local `SolidBoxIndex` / `PreparedExactGeometry`，但体积较大，先不要盲目缓存。

建议两层设计：

### A. Cavity geometry cache

Key 至少包含：

- algorithm version / margin / guard；
- room（exact lo/hi）；
- moving 完整 local geometry（pieces、vertices、顺序归一）；
- active solids 完整几何（顺序无关的 canonical representation）。

Value：

- `InscribedDisk`；
- octagon；
- inflated solid convex hulls；
- eroded free cells；
- center bbox / center_local / center_radius；
- 可选 local verification solid indices。

### B. Full line localization cache

Key 在 geometry cache key 基础上额外包含：

- 完整 support-line 集合的 canonical key：
  - normal；
  - point；
  - base；
  - rotating；
  - kind；
  - domain state/begin/length；
  - feature_is_segment/feature_a/b；
  - moving feature fields；
- 因为 support lines 由 boundary feature 生成，不同 layout 的 domain/feature 可能不同，不能只按几何 solids hash 复用线集。

Value：

- `LineLocalizationResult`；
- 若命中，直接跳过 erosion 和 line filtering；
- 原始全局支持线仍需按相同顺序提供或可映射回当前 line list。

## 正确性要求

Cache 只能加速重复工作，不能改变结果：

1. **Key 必须 collision-safe**
   - 不能只用 64-bit hash 后不比较就命中；
   - 推荐哈希用于分桶，命中时对完整 key 做 exact equality；
   - 或者使用两个独立强 hash + 结构校验仍不够严格；优先完整 equality。

2. **任何字段不同必须 miss**
   - 包括 floating geometry、room、solid set、line fields、margin/guard、算法版本。

3. **不缓存 partial / unresolved / budget-expired 结果**
   - 只有完整成功计算的 localization 才插入缓存；
   - 预算中止、异常、fallback 到全局线时不要污染 cache。

4. **不得缓存指针/临时引用**
   - cache value 必须拥有自己的数据或稳定索引。

5. **线程安全**
   - 真实搜索是多线程的；
   - 第一版建议 thread_local LRU cache，最简单且无共享数据竞争；
   - 如果要 shared cache，使用 mutex + immutable entries，计算不要在锁内做；
   - 设计成 miss 后可重复计算，不能死锁。

6. **有界内存**
   - 限制 entry count 和总字节数；
   - 支持 LRU/清空；
   - 大字段（eroded cells、inflated hulls）计入大小估算。

7. **回退路径**
   - cache disabled / miss / key mismatch / memory limit / exception 都走现有 localize 代码；
   - cache 失败不能导致 unresolved 以外的新语义。

## 推荐实现步骤

1. 先加 profiling/cache stats 字段：
   - `cache_hits`、`cache_misses`；
   - `cache_lookup_ms`、`cache_compute_ms`；
   - `cache_entries`、`cache_bytes`；
   - 如果方便，输出到 gate JSON 和普通搜索结果 JSON。

2. 实现 `LocalizationCacheKey` / equality / hash；
   - 先只缓存 full `LineLocalizationResult`；
   - key 包含 geometry + support-line canonical key + algorithm version。

3. 实现 thread_local 有界 LRU；
   - 先在 gate 路径验证；
   - 真实搜索中每线程一个 cache，后续可考虑共享。

4. 在 `localize_support_lines_by_inscribed_cavity()` 外层接入 cache：
   - hit：复制/共享 value；
   - miss：运行现有逻辑，完整成功后插入；
   - 保持函数行为不变。

5. 在 gate 中加 cache stats log。

## 必须避免的优化

- 不要做 small-batch fast path（已 A/B，更慢，默认关闭）；
- 不要再改 verify worker pool 结构（已实现，单 layout 收益噪声内）；
- 不要降低几何/GPU 精度；
- 不要继续加大 readback group；
- 不要把 cache 命中当作几何证明本身；
- 不要用固定角度采样或 XY 步进替代 exact critical events。

## 必跑测试

### 1. 主程序构建

```bash
powershell.exe -NoProfile -ExecutionPolicy Bypass -File ./build.ps1 -Fast
```

### 2. compact GPU 门禁编译

```bash
/mnt/d/msys64/ucrt64/bin/g++.exe -std=c++20 -O3 -DNDEBUG -pthread -static \
  -march=native -flto -o .build-tmp/face-nofit-layout-compact.exe \
  tests/face-cavity-gpu.cpp -ld3d11 -ld3dcompiler -ldxgi
```

### 3. 自定义回归

源码：`.build-tmp/nofit-filter-regression.cpp`

编译：

```bash
/mnt/d/msys64/ucrt64/bin/g++.exe -std=c++20 -O3 -DNDEBUG -pthread -static \
  -march=native -flto -o .build-tmp/nofit-filter-regression.exe \
  .build-tmp/nofit-filter-regression.cpp
```

运行：

```bash
.build-tmp/nofit-filter-regression.exe
```

必须仍输出：

```text
PASS: fast pair-event generator covers exhaustive pair equations
PASS: concave, diagonal, tangent, split-cavity and hole fixtures
PASS: boundary-feature filtering agrees with unfiltered fixtures
PASS: cell-local at_angle agrees with full-solid path
```

### 4. selftest

```bash
./bin/cavity-packer.exe --selftest
```

必须 28/28 通过，failures=0。

### 5. 同一难例完整 debug 门禁

```bash
.build-tmp/face-nofit-layout-compact.exe --nofit-layout-gate \
  tests/face-nofit-roots-compact-gpu.hlsl \
  runs/seti-scad-direct-20261128-221805/full/input.json \
  runs/seti-cavity-time-budget-ab-20261129-035946/ms-15000/checkpoint.bin \
  0 debug 1
```

必须记录：

- arrangements；
- candidate triples；
- root records；
- angles checked；
- root_parse_ms；
- exact_verify_ms；
- gpu_readback_ms；
- gpu_kernel_ms；
- wall_ms；
- outcome；
- cache hits/misses；
- cache lookup/compute ms。

### 6. 4 samples 门禁

```bash
... 0 debug 4
```

4 cases 应仍全部 `excluded`，并记录 cache hit rate。

### 7. 预算 smoke

例如 500 ms 预算，必须返回 `unresolved` 且正常退出，不写入 partial cache。

## 验收标准

1. 编译成功；
2. 自定义回归、selftest 全通过；
3. 同一完整 debug 门禁、4 samples 全部 outcome 与缓存关闭路径一致；
4. cache hit 时输出 lines/eroded cells/center bbox/local solids 与 cold path 完全一致；
5. 没有 false excluded；
6. cache 有界内存、线程安全；
7. 报告写清：
   - 缓存 key/value；
   - 命中/未命中统计；
   - cold vs warm wall_ms；
   - 单 arrangement localization 节省；
   - 4 samples 结果；
   - 剩余瓶颈。

## 预期收益

当前 localization + prep 约 110–149 ms/arrangement，三个 arrangement 合计约 330–390 ms。

如果同一搜索中重复检查相同 moving part / room / active solids，命中路径应接近：

```text
< 10 ms / arrangement
```

高命中率时完整 wall 有机会从约 2.2 s 降到约 1.7–1.9 s。  
如果 hit rate 很低，不得宣称收益，报告真实数据即可。

## 工作方式

- 先读：
  - `src/face_cavity_nofit.hpp`
  - `tests/face-nofit-layout-gate.hpp`
  - `tests/face-cavity-gpu.cpp`
  - `NOFIT_INSCRIBED_CAVITY_LOCALIZATION_REPORT.md`
  - `NOFIT_LOCAL_EXACT_SOLIDS_REPORT.md`
  - `NOFIT_VERIFY_POOL_REPORT.md`
- 不得凭猜测改代码。
- 改动后先编译、再回归、再门禁。
- 不做未经验证的低收益结构改动。
