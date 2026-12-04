# SETI pair contact distance range 预计算报告

日期：2026-11-29

## 结论

完成 pair contact distance range 预计算和 triangle enumeration 常量优化。

完整真实难例仍正确返回：

```text
outcome = excluded
arrangements = 3
triples_submitted_to_gpu = 659,715,085
gpu_root_records_returned = 10,527,853
angles_checked_against_polygon = 4,829,393
wall_ms = 53,801.4 ms
```

结果目录：

- `runs/seti-nofit-pairrange-full-20261129-213654/result.json`
- `runs/seti-nofit-pairrange-full-20261129-213654/debug.log`

## 对比上一轮

| 指标 | 上一轮 stream + async pair | 本轮 |
|---|---:|---:|
| wall_ms | 58,971.0 | **53,801.4** |
| candidate triples | 659,715,085 | 659,715,085 |
| GPU root records | 10,527,853 | 10,527,853 |
| angles checked | 4,829,393 | **4,829,393（完全一致）** |
| outcome | excluded | excluded |
| enumeration_wait_ms | 31,464.4 | **26,343.8** |
| exact_verify_ms | 16,276.0 | 15,901.2 |
| root_parse_ms | 5,350.6 | 4,927.9 |

完整 wall 降低约：

```text
(58,971.0 - 53,801.4) / 58,971.0 ≈ 8.8%
```

候选枚举等待从约 31.5 s 降到 26.3 s，降低约 16.3%。

三个 arrangement：

| arrangement | 上一轮 | 本轮 |
|---:|---:|---:|
| 1 | 17.11 s | **15.81 s** |
| 2 | 19.12 s | **18.69 s** |
| 3 | 22.23 s | **18.73 s** |

## 实现

### 1. 每条 pair 的 distance range 只算一次

旧实现中，每个 triple 都会对三对 support line 调用：

```text
pair_contact_distance_intersection(a,b)
pair_contact_distance_intersection(b,c)
pair_contact_distance_intersection(c,a)
```

每个调用内部又会做：

- source feature distance range；
- moving feature distance range；
- range intersection。

一条 pair 会出现在大量 triangles 中，因此存在大量重复计算。

本轮在 pair feasibility 阶段为每条可行 pair 预计算一次：

```cpp
const auto distance = pair_contact_distance_intersection(a,b);
```

并存入 adjacency：

```cpp
struct Neighbor {
    uint32_t to;
    DistanceRange distance;
};
```

因此 triangle enumeration 的 contact-distance 检查不再做距离范围计算，只做区间比较。

### 2. 不再需要 pair 位图查询

三角形枚举改为对排序 adjacency 做公共邻居交集：

```text
(u,v) edge range  <- first adjacency
(u,k) edge range  <- first adjacency
(v,k) edge range  <- second adjacency
```

三条边都已在遍历时拿到，不再需要：

- `feasible_pair` 稠密位图；
- `pair_allowed(v,k)` 查询；
- 每 triangle 三次 distance_range 重算。

### 3. 提前移除无 distance range 的 pair

若 `pair_contact_distance_intersection(a,b)` 返回空，则任何包含该 pair 的 triple 都会被旧 `triple_contact_distances_maybe_consistent()` 拒绝。

因此该 pair 不再加入 adjacency。候选集合没有变化：

```text
candidates arrangement 1 = 216,057,342（完全一致）
candidates arrangement 2 = 222,075,742（完全一致）
candidates arrangement 3 = 221,582,001（完全一致）
```

### 4. pair 边统计修正

此前日志里的 `pair_feasible_edges` 实际除以了 2：

- adjacency entries = 4,617,752；
- 唯一无向 pair = 2,308,876；
- 旧日志显示 1,154,438。

本轮统计改为实际无向 pair 数。三个 arrangement 累计：

```text
pair_edges_after_graph = 6,998,339
```

这是统计口径修正，不是候选图扩展；candidate 数和 GPU 提交数均未变化。

### 5. feature box 预计算复用

triple feature bbox 检查改为直接使用已预计算的 `line_boxes`，不再每个 triple 调用 `expanded_source_box()` 重新构造三个包围盒。

## 正确性

- 三个 arrangement 候选数完全一致；
- 三个 arrangement 累计角数逐项完全一致：1,410,149 / 3,026,585 / 4,829,393；
- GPU root records 完全一致：10,527,853；
- 最终 `outcome = excluded`；
- `build.ps1 -Fast` 成功；
- `cavity-packer.exe --selftest`：28/28 通过，failures=0；
- 自定义回归 4 项全部通过；
- 未改 Minkowski、临界角验证、真实轮廓、相切/近退化处理或 exact prune。

## 当前耗时结构

本轮 wall 约 53.8 s：

| 项目 | 约耗时 |
|---|---:|
| 候选枚举 | 26.3 s |
| exact_verify | 15.9 s |
| root_parse | 4.9 s |
| GPU submit/readback/kernel | 大部分已隐藏在枚举阶段 |
| pair-event generation wait | ≈ 0.02 s |

## 剩余瓶颈

1. 候选枚举仍约 26.3 s，是最大单项；
2. exact_verify 约 15.9 s；
3. root_parse 约 4.9 s；
4. 候选三角仍为 659,715,085，没有下降。

下一步建议：

- 在预计算 pair range 的基础上增加 triple-level 保守联合过滤；
- 或者继续优化 triangle enumeration 的角域三交、occupancy 查询和 chunk 写入；
- 不再考虑粗粒度 free-space 线分组。

本轮没有启动 8 小时长跑。
