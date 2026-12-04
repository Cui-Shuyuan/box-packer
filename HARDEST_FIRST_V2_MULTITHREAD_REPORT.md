# Hardest-first v2：多线程 type-branch prefetch 实验

## 结论

已加入第一版多线程：

- 同一 DFS 状态下的 type branch 候选生成并行 prefetch；
- 主线程仍按缓存静态顺序 commit，搜索语义保持；
- 每个 worker 使用独立 `Model` 实例，避免当前 `Model` 的共享可变 generation 状态竞态；
- prefetched producer/candidates 会写入 checkpoint，resume 可继续消费。

600 秒预算实验在 **112.1 秒**时启发式搜索树耗尽，未超时：

```text
best_partial = 46 / 56
found = false
timed_out = false
```

没有超过 46，但同样的搜索树比单线程快约 **2.9x**。

## 实现方式

每个状态在开始处理类型分支前：

1. 从静态缓存顺序中找出接下来最多 `worker_models.size()` 个剩余类型；
2. 对每个类型启动一个 async probe 任务；
3. 每个任务使用独立 worker Model、独立 `ProbeCandidateProducer`；
4. 任务只负责生成首批候选，或在本类型 generation budget 内确认零候选；
5. 主线程 join 所有任务；
6. 仍按 P1、P2、P3... 静态顺序消费结果；
7. P1 分支失败后再用已经完成的 P2/P3 prefetch，不重新生成。

这让“同一个状态要试 10 类”从串行探测变成并行预取，但不改变：

- 哪一类先尝试；
- 失败后换第二难件；
- 库存何时递减；
- 哪些候选子树先搜索。

## 为什么使用独立 Model

当前 `Model::placements()` / `append_probe_candidate_batch()` 还会修改：

- `probe_target_type`
- `probe_ignore_horizontal_support`
- `batch_by_part`
- `lazy_reuse_workspace`
- `lazy_batch`

这些都是 Model 实例级可变状态，直接共享会有竞态。因此第一版为每个 worker 建立独立 `Model`。这比把共享状态彻底参数化更保守，也更容易先验证并行收益。

worker 数量上限当前设为 8：

```text
min(--threads, 8)
```

## 单线程 vs 多线程

同输入、同 seed、同参数、同搜索树语义：

| 指标 | 单线程 | 8-worker |
|---|---:|---:|
| wall_sec | 328.11 | 112.10 |
| state_expansions | 33 | 33 |
| type_branch_attempts | 331 | 331 |
| candidate_trials | 32 | 32 |
| backtracks | 33 | 33 |
| max_depth | 46 | 46 |
| max_backtrack_depth | 46 | 46 |
| best_partial | 46 | 46 |
| found | false | false |
| timed_out | false | false |

速度：

```text
328.11 / 112.10 ≈ 2.93x
```

搜索树的关键计数完全一致，说明并行 prefetch 没有改变“类型分支顺序”的语义。

## 小差异

候选批次/零候选分类有轻微差别：

```text
单线程 candidate_batches = 794
多线程 candidate_batches = 777

单线程 branches_no_candidate_finished = 298
多线程 branches_no_candidate_finished = 299

单线程 branches_no_candidate_incomplete = 32
多线程 branches_no_candidate_incomplete = 31
```

原因是并行任务的 wall-clock generation budget 受到调度和 CPU 竞争影响，个别 branch 在“完成零枚举”与“预算耗尽”之间边界不同。最终仍都是零候选，搜索树规模和结果未变。

## Checkpoint / Resume

prefetched type branch 已纳入 frame checkpoint：

```text
frame
  prefetch_done
  prefetched[]
    type_id
    producer cursor
    candidates[]
    batches
    generation_sec
    any_candidates
    timed_out
```

短测中 checkpoint 包含：

```text
depth 45 active mesh-44-two-point candidates=6
prefetched: inner-B26, mesh-58-conditional, gold-B27, gold-B28
```

resume 后从这些 prefetched/active 状态继续，无崩溃。

## 46 件结果复核

多线程运行输出：

```text
hardest_first_best_poses.json
```

独立 probe 重新载入：

```text
probe_seed_parts=46
```

46 件前缀通过现有精确边界、多边形碰撞、高度和支撑复核。

## 产物

运行目录：

```text
runs/hf-v2-mt-10m-20261202-020621/
  hardest_first_result.json
  hardest_first_best_poses.json
  hardest_first_best_preview.scad
  prefix_verify/probe_result.json
```

## 结论与下一步

- 多线程 type-branch prefetch 有效：同语义下约 2.9x 墙钟加速；
- 没有发现 47 件，当前搜索树在 46 件处仍然耗尽；
- 因此瓶颈仍是候选生成覆盖面和剩余 10 类的局部凹腔候选，而不是线程不够；
- 下一步可选：
  1. 持久线程池，减少 std::async 创建开销；
  2. lookahead 参数化，控制 P1 成功后浪费的后台工作；
  3. 类型分支只并行首批探针，深层候选仍顺序生成；
  4. 若还要继续提速，再评估同类型多个 pose 子树并行；
  5. 不要在多线程未改变候选覆盖前直接跑数小时。
