# SETI cavity localization 跨 layout / 搜索状态缓存报告

日期：2026-11-29

## 结论

实现了 thread-local、有界、collision-safe 的 cavity localization 两级缓存：

1. **Cavity geometry cache**：缓存 moving inscribed disk 结果、octagon-inflated/conservatively eroded free-space cells、center bbox/local/radius 等几何准备结果；
2. **Full line localization cache**：缓存某个 cavity geometry + 精确 support-line 表对应的完整 `LineLocalizationResult`。

本次实验门禁中 4 个 captured samples 的 3 个 arrangement 几何均互不相同，因此 4 samples 的 12 次 localization 全部 exact-key miss，hit rate 为 0。没有据此宣称端到端收益。另用同一 checkpoint 的同一 layout 在**同一进程内重复 probe** 验证 warm 路径：3/3 arrangement 命中 geometry cache 和 full-line cache，localization 阶段从 **10.22 ms 降到 1.95 ms**，输出 lines/eroded cells/local solids/triples/root records/angles 与 cold 完全一致。

exact prune 路径未删除、未回退；本轮修改只在 layout gate 的 cavity localization/缓存接入层，几何筛选公式保持原样。

## 实现

修改文件：

- `tests/face-nofit-layout-gate.hpp`

没有修改 `src/face_cavity_nofit.hpp` 的 exact prune、Minkowski/no-fit、轮廓验证、临界角枚举逻辑。

### A. Cavity geometry cache

Key 为完整二进制精确键，包含：

- cache algorithm version；
- `cavity_filter::margin`；
- room 的 `lo.x/lo.y/hi.x/hi.y`；
- moving 全部 pieces 的顶点坐标，按输入顺序编码；
- active solids 全部 pieces 的顶点坐标，按输入顺序编码。

Value 为自有数据 `CavityLocalizationPreparation`：

- inscribed disk center/radius；
- eroded free-space cells；
- eroded cell AABB 列表；
- `center_local`；
- `center_radius`；
- `center_bbox`；
- `eroded_cells`；
- `has_center_bbox`。

只缓存完整成功的 localization；预算中止、异常、fallback 到全局线均不写入。

### B. Full line localization cache

Key 在 geometry key 基础上额外精确比较：

- support-line 数量与顺序；
- `normal`、`point`、`base`、`rotating`；
- `kind`、`domain_state`、`domain_begin`、`domain_length`；
- `has_feature`、`feature_is_segment`、`feature_a/b`；
- `has_moving_feature`、`moving_feature_is_segment`、`moving_feature_a/b`。

Hash 只用于分桶；命中必须对完整 geometry key 和完整 line 序列做 field-by-field exact equality。没有“64-bit hash 相同即命中”。

### 线程与内存

- `CavityGeometryCache` 和 `FullLineLocalizationCache` 均为 `thread_local`，无共享可写状态、无锁；
- geometry cache：最多 16 entries / 24 MiB，LRU；
- full-line cache：最多 8 entries / 32 MiB，LRU；
- value 中 eroded cells、inflated/结果线和 cell boxes 都计入字节估算；
- cache key、value 均拥有自己的存储，无指针或临时引用。

### 统计字段

Gate JSON 和 debug log 增加：

- `localization_cache_hits` / `misses` / `bypasses`；
- `localization_cache_geometry_hits`；
- `localization_cache_full_line_hits`；
- `localization_cache_lookup_ms`；
- `localization_cache_compute_ms`；
- `localization_cache_store_ms`；
- `cavity_localization_ms`；
- geometry/line cache 的 entries、bytes、inserts、evictions；
- hit rate。

命中路径与 cold path 的完整 line 输出由 gate fixture 逐 field 比较：`used`、`eroded_cells`、`inscribed_radius`、`center_local`、`center_radius`、`center_bbox`、`has_center_bbox`、每条 line 的 field 均要求 bit-exact 相等。

## 构建与回归

### 主程序构建

```bash
powershell.exe -NoProfile -ExecutionPolicy Bypass -File ./build.ps1 -Fast
```

结果：成功。日志：`.build-tmp/final-build-main.log`。

### compact GPU 门禁编译

```bash
/mnt/d/msys64/ucrt64/bin/g++.exe -std=c++20 -O3 -DNDEBUG -pthread -static \
  -march=native -flto -o .build-tmp/face-nofit-layout-compact.exe \
  tests/face-cavity-gpu.cpp -ld3d11 -ld3dcompiler -ldxgi
```

结果：成功。日志：`.build-tmp/final-build-gate.log`。

### 自定义回归

```text
PASS: fast pair-event generator covers exhaustive pair equations
PASS: concave, diagonal, tangent, split-cavity and hole fixtures
PASS: boundary-feature filtering agrees with unfiltered fixtures
PASS: cell-local at_angle agrees with full-solid path (352 angle/fixture comparisons)
```

### selftest

```text
passed = true
failures = 0
tests = 28
```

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

- `runs/seti-nofit-cavity-localization-cache-full-final-20261129-233410/result.json`
- `runs/seti-nofit-cavity-localization-cache-full-final-20261129-233410/debug.log`

指标：

```text
outcome = excluded
arrangements = 3
triples = 7,373,340
root records = 225,625
angles checked = 124,830
root_parse_ms = 86.36
exact_verify_ms = 149.11
gpu_readback_ms = 312.42
gpu_kernel_ms = 260.28
wall_ms = 991.43
cache hits = 0
cache misses = 3
cache bypasses = 0
cache lookup_ms = 0.45
cache compute_ms = 8.35
cache store_ms = 1.39
geometry cache entries = 3
line cache entries = 3
cache bytes = 3,401,216
```

该 case 的 3 个 arrangement 几何互不相同，因此 cold 路径 3 次 miss 是预期行为。

## 4 captured samples 门禁

命令：

```bash
.build-tmp/face-nofit-layout-compact.exe --nofit-layout-gate \
  tests/face-nofit-roots-compact-gpu.hlsl \
  runs/seti-scad-direct-20261128-221805/full/input.json \
  runs/seti-cavity-time-budget-ab-20261129-035946/ms-15000/checkpoint.bin \
  0 debug 4
```

结果目录：

- `runs/seti-nofit-cavity-localization-cache-4samples-final-20261129-233432/result.json`
- `runs/seti-nofit-cavity-localization-cache-4samples-final-20261129-233432/debug.log`

| case | outcome | wall_ms | exact_verify_ms | root_parse_ms | localization_ms | cache hits | cache misses | triples | root records | angles |
|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | excluded | 972.4 | 148.9 | 90.0 | 10.20 | 0 | 3 | 7,373,340 | 225,625 | 124,830 |
| 2 | excluded | 941.6 | 149.0 | 83.1 | 10.67 | 0 | 3 | 7,373,340 | 225,625 | 124,830 |
| 3 | excluded | 2030.1 | 466.9 | 268.9 | 16.60 | 0 | 3 | 7,373,340 | 225,625 | 124,830 |
| 4 | excluded | 2205.7 | 475.5 | 206.1 | 18.11 | 0 | 3 | 7,373,340 | 225,625 | 124,830 |

4 samples 合计：**0 hits / 12 localizations**，hit rate 0%。debug digest 显示 12 个 arrangement 的 ordered geometry hash 和 sorted geometry hash 都不同；因此这是 exact-key 设计的真实 miss，不是查找失败。未宣称 4 samples 的端到端收益。

## cache off 对照

用 Windows 环境变量关闭缓存：

```text
NOFIT_DISABLE_CAVITY_LOCALIZATION_CACHE=1
```

结果目录：

- `runs/seti-nofit-cavity-localization-cache-off-4samples-20261129-233443/result.json`
- `runs/seti-nofit-cavity-localization-cache-off-4samples-20261129-233443/debug.log`

4 个 case 全部仍为 `excluded`，且以下稳定字段与 cache-on 路径逐 case 完全一致：

- arrangements；
- support lines after filter；
- cavity localized support lines；
- local verification solids；
- cavity eroded cells；
- moving inscribed radius；
- triples；
- GPU root records；
- angles checked；
- roots rejected by room/free-space/center-domain。

cache-off 的 localization 阶段合计 44.19 ms；cache-on 的无命中路径合计 55.58 ms（其中 lookup 2.37 ms、store 7.83 ms，其余为运行抖动）。因此本组 4 samples 上 cache 只有低单次开销，没有可报告的搜索收益。

## 同 layout cold vs warm（命中路径验证）

为验证命中路径而不改变标准门禁输出，新增仅由环境变量触发的同状态重复 probe：

```text
NOFIT_CAVITY_CACHE_WARM_PROBE=1
```

命令与单 case 相同。结果目录：

- `runs/seti-nofit-cavity-localization-cache-warm-20261129-233425/result.json`
- `runs/seti-nofit-cavity-localization-cache-warm-20261129-233425/debug.log`

| probe | outcome | wall_ms | localization_ms | cache hits | geometry hits | full-line hits | cache compute_ms | cache lookup_ms |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| cold | excluded | 992.6 | 10.22 | 0 | 0 | 0 | 8.39 | 0.43 |
| warm | excluded | 918.2 | **1.95** | **3** | **3** | **3** | 0.00 | 1.95 |

warm 的 3 个 arrangement 全部命中 geometry 和 full-line cache，localization 阶段下降约 **80.9%**（10.22 → 1.95 ms，合计约节省 8.27 ms；约 2.76 ms/arrangement）。同一 warm probe 的以下字段与 cold 完全一致：

```text
outcome = excluded
arrangements = 3
triples = 7,373,340
root records = 225,625
angles = 124,830
localized support lines = 1,080
local verification solids = 102
eroded cells = 91
moving inscribed radius = 34.799992861025
```

后续本地验证仍使用完整真实轮廓；cache 命中只跳过重复 localization 准备/筛选，不作为几何证明本身。

## 预算 smoke

命令使用 500 ms 预算。结果目录：

- `runs/seti-nofit-cavity-localization-cache-budget-20261129-233456/result.json`
- `runs/seti-nofit-cavity-localization-cache-budget-20261129-233456/debug.log`

```text
outcome = unresolved
wall_ms = 502.99
arrangements entered = 2
cache hits = 0
cache misses = 2
cache entries = 4        # 2 geometry + 2 full-line，均来自已完成且未过期的 localization
cache bytes = 2,248,848
```

进程正常退出。只有完整返回且 `budget.expired()==false` 的 localization 才插入；未完成/过期/fallback 结果不会进入 cache。

## 剩余瓶颈

本次运行中 4 sample 的 wall 主要仍由以下项主导，且机器状态波动明显：

1. `exact_verify_ms`：149–476 ms/case；
2. `root_parse_ms`：83–269 ms/case；
3. GPU readback/kernel 与 pipeline 同步；
4. 不同 pending layout 的 active solids/geometry 本身不同，exact geometry cache 无命中；只有同一 layout 重复搜索或同一 cavity 状态重复出现时才会有收益。

本轮未做 small-batch fast path、verify pool 结构、GPU 精度、readback group、固定角度采样或 XY 步进等改动，也没有启动 8 小时长跑。
