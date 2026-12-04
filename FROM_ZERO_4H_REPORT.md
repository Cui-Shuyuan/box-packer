# 从空盒出发 4 小时搜索结果报告

- 运行目录：`runs/from-zero-4h-20261201-031148`
- 模式：`--face-tiling`，从空盒开始
- 时间预算：14400 s
- 线程：8
- 关闭：`--largest-remaining-cavity-exact-prune`
- 启用：`--debug-profile --checkpoint-every-sec 1800`

## 结果

- 最终状态：`time_limit_reached`
- 找到完整方案：`0`
- 最大放置数：`44` / `56`
- 首次达到最大深度：搜索开始后 `15.0s`（第 1 条 progress）
- 之后 `957` 条进度日志中最大放置数未再增加
- 新增 expanded：`474087`
- unique states：`477351`
- duplicates：`960209`
- face equation checks：`969549800`
- 总 worker 时间：`31.963 CPU-hours`
- 实际墙钟：`14400.013s`

### 最深局部状态

- deepest_partial：`44` 件
- 仍缺少的配件：
  - `player-board-B0` × 1
  - `solar-B5` × 1
  - `planet-B6` × 1
  - `jupiter-B8` × 1
  - `mars-B14` × 1
  - `starting-player-B25` × 1
  - `gold-B27` × 1
  - `gold-B28` × 1
  - `gold-B29` × 1
  - `gold-B30` × 1
  - `mesh-45-main-2` × 1
  - `mesh-47-main-1` × 1

## 性能瓶颈

4 小时运行仍然主要由候选生成占据；exact cavity proof 已经完全不参与。

| 阶段 | worker-seconds | 占比 |
|---|---:|---:|
| `orientation_geometry` | 28808.3 | 25.04% |
| `cavity_constraint_build` | 19172.5 | 16.66% |
| `layout_and_contact_preparation` | 13557.4 | 11.78% |
| `contact_index` | 13531.1 | 11.76% |
| `cavity_cell_membership` | 9512.6 | 8.27% |
| `cavity_horizontal_windows` | 8105.5 | 7.04% |
| `empty_result_cache` | 7509.6 | 6.53% |
| `cavity_fixed_cover` | 3416.8 | 2.97% |
| `exact_horizontal_overlap` | 2621.4 | 2.28% |
| `contact_pair_filtering` | 2214.2 | 1.92% |
| `exact_polygon_collision` | 2045.5 | 1.78% |
| `cavity_moving_cover` | 1416.6 | 1.23% |

## 搜索行为

- progress 日志条数：`958`
- 达到 `max_placed=44` 后，`d_max_placed>0` 的区间数：`1`
- 最后一条 progress 的 `expanded=473619`, `queued_jobs=9847`, `expanded_per_sec=34.1992`

### 各类型 batch 次数（前 15）

| 类型 | batches |
|---|---:|
| `mars-B14` | 473836 |
| `gold-B28` | 473834 |
| `solar-B5` | 473834 |
| `gold-B27` | 473832 |
| `planet-B6` | 473831 |
| `gold-B29` | 473829 |
| `jupiter-B8` | 473829 |
| `starting-player-B25` | 473829 |
| `gold-B30` | 473828 |
| `mesh-47-main-1` | 473828 |
| `player-board-B0` | 473828 |
| `mesh-45-main-2` | 473825 |
| `alien-B15` | 100819 |
| `inner-B26` | 100512 |
| `mesh-54-player-4` | 14856 |

这些类型的 batch 次数非常接近，说明搜索在深度约 43/44 的同一批状态上反复轮换不同类型，而不是持续向某个更深分支推进。

## 结论

1. 去掉 exact proof 后，搜索不再被单个证明卡死，4 小时内完成了约 47 万次 expanded 和 9.7 亿次 face equation checks。
2. 但 max_placed 在开始约 15 秒后达到 44，之后接近 4 小时完全不再增加。
3. 这说明当前主要瓶颈已经变成候选生成/搜索顺序/状态调度，而不是 exact proof。
4. 最深 44 件布局仍然缺少两个大盒子 `mesh-45-main-2`、`mesh-47-main-1` 和多个大板件；搜索很可能在错误的放置顺序下进入了巨大的 44 件平台。
5. 下一步需要改变搜索顺序或从可用 seed 做局部补全，而不是单纯增加运行时间。
