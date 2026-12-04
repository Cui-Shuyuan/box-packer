# 1 小时无内部时限搜索的瓶颈分析

## 1. 运行对象与配置

- 运行目录：`runs/perf-depth-1h-20261130-193010/`
- 输入：`runs/seti-scad-direct-20261128-221805/full/input.json`
- 续跑检查点：`runs/seti-cavity-source-prescreen-v2-ab-20261130-075511/control/checkpoint.bin`
- 搜索模式：`--face-tiling`
- 线程：8
- 外部预算：3600 s
- 内部精确空腔证明时限：`--cavity-proof-ms 0`（只受全局 1 小时 deadline 约束）
- 定时 checkpoint：关闭，避免中断 in-flight exact proof
- 启动前状态：`max_placed=43`，`expanded=24776`，`visited=111429`
- 实际搜索墙钟：`3602.553 s`；外部总墙钟约 `3605.6 s`

## 2. 日志设计

本次新增或使用了四层日志：

1. **15 秒进度日志（程序 stdout）**
   - 原有累计量：`max_placed / expanded / registered / duplicates / queued_jobs / worker_depths`
   - 新增区间量：`d_max_placed / d_expanded / d_registered / d_duplicates`
   - 新增速率：`expanded_per_sec / registered_per_sec / duplicates_per_sec`
   - 新增门禁与 exact proof 指标：
     - `cavity_checks / d_cavity_checks / cavity_checks_per_sec`
     - `cavity_prunes / d_cavity_prunes`
     - `exact_checks / d_exact_checks / exact_checks_per_sec`
     - `exact_prunes / exact_unresolved / exact_timeouts`
     - `exact_in_flight_est`
     - `exact_worker_sec / d_exact_worker_sec / exact_worker_share_pct`
2. **新增 profile phase**
   - `cavity_layout_gate`：布局进入候选生成前的空腔门禁总耗时。
   - `cavity_exact_proof`：门禁内 no-fit/exact cavity 证明耗时。
   - 这两个 phase 消除了此前无法归因的 `worker_other`，能直接定位“候选生成未开始但 CPU 已跑满”的情况。
3. **约 5 秒 Windows 进程资源日志**：`resource_samples.csv`
   - CPU 总量、8 核归一化 CPU 占用、Working Set、Private Bytes、Threads、Handles。
   - 受 Windows 日志文件读取锁影响，个别采样间隔较大；峰值和均值仍可反映整体负载。
4. **最终结构化日志**
   - `result.json` 中的 `debug_profile_final`
   - `result.json` 中的 `cavity_metrics`、`largest_remaining_cavity_prune`、`worker_stats`
   - 分析产物：`analysis_summary.json`、`analyze_perf_run.py`、本报告。

## 3. 关键结果

- 状态：`time_limit_reached`
- `max_placed`：`43`，与启动前完全一致
- 本次新增 `expanded`：`0`
- 有效搜索进度区间：`0 / 239`
- 8 个 worker 全部长时间停在同一个逻辑阶段：`cavity_exact_proof`
- `cavity_exact_proof` 占 worker 时间：`28811.339 worker-seconds = 8.003 CPU-hours`
- 占有效 worker 时间比例：`99.999782%`
- `cavity_layout_gate` 其他耗时仅约 `0.062 s`
- exact check 次数：`62`
  - 快速排除：`54`
  - 超时 unresolved：`8`
  - 截止时仍在运行/超时：`8`
- exact proof 内阶段分布：
  - `critical_events_ms = 28806209.1 ms`，约 `8.002 CPU-hours`，占 exact proof 的 `99.98%`
  - `support_line_generation_ms = 498.9 ms`
  - `core_exclusion_ms = 2154.1 ms`
  - `exact_free_space_ms = 1810.5 ms`
  - `at_angle_verification_ms = 0.0 ms`
- 8 个困难 exact proof 的 support line 数：
  - 每次 `42456` 条
  - 合计 `339648` 条
- `critical_events` 已完成 arrangement 数：`0 / 8`
- 已生成事件方程数：`238953813`
- 进程资源：
  - 8 核平均 CPU：`99.26%`，最大 `99.94%`
  - 峰值 Working Set：`3484.41 MiB`
  - 峰值 Private Bytes：`4361.14 MiB`
  - 线程数稳定约 9~11，说明不是线程饥饿或 I/O 等待

## 4. 瓶颈结论

### 结论 A：直接瓶颈是无限时限的 exact cavity proof 造成的队头阻塞

所有 8 个 worker 在开始约 15 秒内进入 8 个困难 exact proof，然后直到 1 小时 deadline 都没有返回。期间：

- `expanded=0`
- `d_expanded=0`
- `max_placed` 没有变化
- 12739 个 pending jobs 没有被处理

这说明问题不是“搜索分支太多”，而是**少量极端困难的 exact prune 查询把所有并行 worker 全部锁死**。在没有内层时限时，单个 layout 的证明可以消耗整个搜索预算。

### 结论 B：最贵的算法阶段是 `critical_events`，不是 support line 生成或基础几何

虽然单个困难 yaw 的 support line 数已经达到 `42456` 条（8 个 yaw 合计 `339648` 条），但真正消耗时间的是后续 `critical_events` 的组合枚举：

- `critical_events` 占 8 个 worker 全部 exact proof 时间的 `99.98%`
- `critical_events` 完成的 arrangement 数为 `0`
- `critical_angle` 数为 `0`，说明甚至还没进入最后的 at-angle 验证

当 `n=42456` 时，完整三线组合数量为：

`C(n,3) = 12,753,673,217,320`

约 `1.275e+13` 个候选三元组。即使有 pair-domain、feature、spatial 过滤，当前实现仍然必须做大量嵌套枚举。

### 结论 C：当前 exact query 重复率很高，存在并发重复计算

`cavity_metrics.duplicate_queries`：

- total：`62`
- unique approx：`6`
- duplicates approx：`56`
- duplicate rate：`90.32%`

这不是正确性指标，但说明当前 checkpoint/frontier 中存在大量等价或高度重复的 exact query。8 个长证明中也可能有重复计算。跨 worker 的 singleflight 和结果缓存有明确收益空间。

## 5. 短 A/B 验证（各 120 秒，`--cavity-proof-ms 0`）

| 过滤选项 | support lines（8 个 yaw） | event equations | critical_events ms | support gen ms | exact worker-sec | max_placed | expanded |
|---|---:|---:|---:|---:|---:|---:|---:|
| control | 339648 | 124649708 | 954770 | 510.3 | 960.1 | 43 | 24776 |
| source prescreen | 26336 | 16004185 | 955827 | 44.1 | 961.1 | 43 | 24776 |
| source prescreen + line localization | 20800 | 14678101 | 962407 | 38.8 | 967.4 | 43 | 24776 |

解释：

- source prescreen 将 support lines 从 `42456` 降到 `3292`（约 -92.2%）
- 再加 line localization 后降到 `2600`（相对 control 约 -93.9%）
- support line generation 时间也下降约 91%~92%
- 但 120 秒内三者都没有推进 `max_placed` 或 `expanded`
- 原因是即使 `n=2600`，`C(n,3)` 仍约 `2,925,954,200`，critical-events 级别仍过高

因此不能只靠“少生成一些 support line”解决；必须改变 exact proof 的调度方式或在进入 `critical_events` 前做保守复杂度截断。

## 6. 建议的优化优先级

### P0：给 exact proof 加可让出的软时间片，而不是取消所有内部时限

目标不是 150 ms 硬超时，而是：

- 每个 worker 每次 exact proof 运行一个较短 quantum（例如 20~100 ms）；
- 到达 quantum 后返回 `unresolved`，绝不剪枝，继续进入候选生成/处理下一个分支；
- 可选：把 exact proof 作为可恢复的增量任务，在后台继续，主搜索不被阻塞；
- 增加 `gate_yields / gate_unresolved / gate_pruned` 计数。

这是对搜索深度最直接、风险最低的改动：保留正确性，同时消除队头阻塞。

### P1：critical_events 的复杂度前置截断

在进入三线枚举前用保守公式估算工作量：

- `n = lines.size()`
- estimated triples = `n*(n-1)*(n-2)/6`
- 若超过阈值，直接返回 `unresolved`（保守，不剪枝）
- 或按 pair-domain/feature 先构建兼容图，只枚举兼容图中的三角形，而不是原始 `n^3`

这是避免单次证明消耗整小时的关键。

### P2：exact query 结果缓存 + in-flight singleflight

- 以 canonical layout / query key 缓存最近结果；
- 同一 query 在多个 worker 同时需要时，只让一个 worker 计算，其他等待或先走 unresolved；
- 当前 62 次 query 只有约 6 个 unique，理论上有很大复用空间。

### P3：默认在 hard case 启用 source prescreen + line localization

A/B 已证明两者能把 `42456` 条 support line 降到 `2600` 条，但对 exact proof 仍需配合 P1/P2 才有吞吐收益。建议：

- 对 support line 数超过阈值的 hard proof 自动启用；
- 或作为自适应策略：先普通路径，小预算内未完成则启用 conservative prescreen。

### P4：减少 line/event 的内存与排序成本

当前峰值 Private Bytes 约 `4361.14 MiB`，虽然本轮主要瓶颈是 CPU，但单个 yaw 42456 lines（8 个 yaw 合计 339648 条）和暴量 event 数据会放大缓存失效与内存带宽开销。可考虑：

- 更紧凑的 `Line` 结构；
- 边生成边 pair/triple 筛选，减少全量 materialize；
- 分块排序和流式处理，避免超大 vector 的随机访问。

## 7. 下次验证建议

完成 P0 + P1 后，建议用相同输入和相同 checkpoint 跑：

1. 60 s 对照：原 150 ms proof budget；
2. 60 s：新 soft quantum；
3. 60 s：新 soft quantum + line-count/complexity guard；
4. 若可行，再跑 10~30 min 对比 `max_placed`、`expanded/sec`、`cavity gate checks/sec`、`unresolved rate` 和 `p95 exact proof`。

核心验收指标不是“prune 是否更快”，而是：

- `expanded_states` 是否增长；
- `max_placed` 是否提高；
- 每个 worker-second 的 `expanded`、`registered`、`cavity checks` 是否提高；
- 正确性上 unresolved 必须保留，不能把 unresolved 当 excluded。
