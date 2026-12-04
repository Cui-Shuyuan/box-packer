# 候选生成上下文切换搜索：实现说明

日期：2026-12-02

## 1. 目标

用户要求取消“某个类型候选生成超过时间预算就被判失败”的机制，并实现真正的上下文切换：

- 候选生成线程可以暂停/继续；
- 已生成候选立即交给搜索；
- 搜索可以挂起当前深度，转到旧状态继续装箱；
- 不能因为候选算得久就把潜在候选丢掉。

新增实验模式：

```text
--hardest-first-context-switch
```

## 2. 关键语义

### 2.1 没有 per-type 时间失败

新模式的配置输出：

```json
{
  "per_type_candidate_time_budget": "none",
  "candidate_timeout_prunes": 0
}
```

候选生成如果在一个时间片内没有算完，只做 cooperative yield：

- producer cursor 原样保存；
- 下一次任务从同一 cursor 继续；
- 已生成候选不删除；
- 没有枚举完的候选域不会标记为 zero；
- 真正 zero 的条件只有：
  ```text
  producer.finished == true && 没有已生成候选
  ```

### 2.2 上下文切换

搜索端维护一组可挂起 context：

```text
Context
  layout
  remaining inventory
  depth
  active type
  persistent ProbeCandidateProducer
  append-only candidate queue
  in_flight / producer_finished
```

任何 context 都可以被重新选中继续：

- context 不要求保持当前 DFS 栈；
- 候选生成结果回到对应 context；
- ready 队列优先选择更深 context；
- 更深 context 无候选时，可以恢复旧 context 的候选队列。

### 2.3 生成线程没有固定类型预算

worker 线程从统一 job 队列里取任务：

```text
候选生成 job = (context_id, type, frozen layout, producer cursor)
```

job 完成后把：

```text
更新后的 producer + 新候选批次 + interrupted 标志
```

送回搜索端。

worker 会继续拿其他 context/type 的 job，不会因为某个候选流未结束而永久阻塞。

## 3. 重要区分：cooperative yield 不是丢弃

worker 中调用候选生成时传入一个很小的 wall-clock quantum（当前 50 ms）。这个时间只用于 **让出 worker 执行其他 job**。

超时后的处理是：

```text
interrupted -> 保存 producer -> 下次继续
```

不是：

```text
interrupted -> 当前类型失败
```

因此它满足“不因时间限制跳过潜在方案”的要求。

## 4. 代码改动

### 4.1 `append_probe_candidate_batch`

增加可选取消信号：

```cpp
size_t max_add=0, const atomic<bool>* canceled=nullptr
```

并透传给 `Model::placements`，用于退出整个程序时中止在途任务。

### 4.2 新搜索函数

```cpp
hardest_first_context_switch_search(Model&, const Problem&, const CliOptions&)
```

新增：

- worker thread pool；
- 可挂起 context map；
- 双优先队列：
  - generation jobs 按 context depth / 面积优先；
  - ready contexts 按 depth 优先；
- 每个候选会创建子 context，挂起而不是阻塞；
- complete 布局用真实 `model.fits(..., true)` 全量复核。

### 4.3 CLI

```text
--hardest-first-context-switch
```

允许：

```text
--hardest-first-seconds 0
```

表示不设全局 wall limit。正数只表示整个进程运行多久后停止，不会把候选域标成失败。

## 5. 验证

### 5.1 3 件冒烟测试

输入：

```text
runs/switch-smoke-input.json
```

结果：

```text
context_switch_found=yes
placed=3/3
candidate_timeout_prunes=0
validation.passed=true
```

### 5.2 真实 39 件输入 30 秒

命令：

```bash
./.build-tmp/linux/cavity-packer-switch4 \
  --input runs/takeover-ab-20261202/anchors_all/input.json \
  --output runs/switch-real4-test \
  --face-tiling \
  --hardest-first \
  --hardest-first-context-switch \
  --hardest-first-seconds 30 \
  --hardest-first-batch 1 \
  --threads 8
```

结果：

```text
context_switch_found=no
placed=8/39
contexts_created=9
candidate_timeout_prunes=0
cooperative_generation_yields=586
elapsed_sec=30.0
```

说明：

- 没有候选因为超时被丢弃；
- 大量时间花在完整枚举长时间零候选域上；
- 当前 context-switch 原型在速度上还明显低于原来的 depth-first 分支搜索；
- 但语义上已经满足“无 per-type 时间判死”。

## 6. 当前限制

1. context frontier 会保留所有挂起状态，内存可能增长很快；
2. 还没有把 context frontier 写入 checkpoint；
3. ready queue 当前采用“最深优先 + 面积 tie-break”，仍属启发式；
4. 无时间预算意味着零候选域可能扫描很久，这是“不丢弃候选”的直接代价；
5. 目前还没有证明 39 件可行或不可行。

## 7. 下一步

- 给 context frontier 加磁盘 checkpoint 和恢复；
- 用生成器内部诊断区分“已扫过大量 candidate matches 但零 accepted”和“还没开始扫描”，用于调度而非判死；
- 在多 context 上做 batch-level fairness，避免纯深度优先饿死旧 context；
- 将 worker job 队列做成真正 work-stealing 的全局队列；
- 保留“producer 未完成绝不判失败”的语义。

## 8. 一句话

新模式已经实现“候选生成可暂停/恢复 + 搜索上下文可切换 + per-type 时间判死取消”。它不再因为候选算得久而丢掉潜在方案，但目前为满足完整性付出了明显的运行时间代价，还需要继续优化调度。

## 9. 1 小时长跑结果（2026-12-02）

运行目录：

```text
runs/context-switch-window-1h-20261202-222009/
```

配置：

```text
input: runs/takeover-ab-20261202/anchors_all/input.json
mode: --hardest-first-context-switch
seconds: 3600
candidate_batch: 1
threads: 16
depth_window: 4
per_type_candidate_time_budget: none
candidate_timeout_prunes: 0
```

最终统计：

```text
found = false
best_partial_parts = 31 / 39
elapsed_sec = 3600.03
contexts_created = 3659
context_switches = 6572
candidates_generated = 3667
candidate_batches_generated = 1151023
cooperative_generation_yields = 1136912
candidate_timeout_prunes = 0
max_depth = 31
```

剩余件：

```text
container-main-2
container-main-4
container-public-markers
container-technology
planet-board
player-supply-boxes x2
starting-player-marker
```

### 深度推进过程

```text
30 s    -> 6/39
60 s    -> 9/39
120 s   -> 12/39
180 s   -> 14/39
330 s   -> 15/39
480 s   -> 16/39
630 s   -> 19/39
1020 s  -> 21/39
1110 s  -> 24/39
1231 s  -> 26/39
1411 s  -> 27/39
1471 s  -> 28/39
1561 s  -> 29/39
1741 s  -> 30/39
1861 s  -> 31/39
3600 s  -> 仍为 31/39
```

### 观察

- 没有 per-type 超时剪枝，`candidate_timeout_prunes = 0`；
- 大量时间花在完整扫描长时间零候选域上：约 114 万次 candidate batch，只产生 3667 个候选，约 113 万次 cooperative yield；
- context frontier 增长到 3659 个 context，最终 RSS 约 2 GiB；
- 31/39 之后长时间没有增加到 32/39；
- 当前 context-switch 实现比原 type-branch DFS 慢很多，原 DFS 在 32/39 附近可以更快到达，但会依赖 per-type timeout。

## 10. 长跑中发现并修复的调度 bug

第一次 1 小时主运行使用旧的 ready-queue mirror 调度，在深度 29 处出现：

```text
ready = 21
outstanding = 0
max_live_depth = 28
```

上下文有候选，但 ready 队列条目的深度低于 max depth，导致调度器一直等待一个不存在的更深任务。

已改为：

```text
每轮直接扫描所有可恢复 context
按 depth / active type area 选当前可展开候选
不再相信单独的 ready 标记
```

这修掉了“有候选却停住”的死锁。修复后的 scan 版本通过了 3 件 smoke test；30 秒真实输入推进到 20/39，和旧版的早期速度相当。

## 11. 结论

这次 1 小时运行证明了：

1. 无 per-type 时间判死的 context-switch 搜索可以持续运行并保持全部候选域可恢复；
2. 没有候选被超时丢弃；
3. 但当前调度策略仍不足以在 1 小时内突破 31/39；
4. 主要成本是对零候选域做完整扫描，以及 context frontier 越来越宽；
5. 下一步需要在不判死的前提下加入更强的候选域诊断和更细粒度的类型流并行，而不是简单延长运行时间。

## 12. 8 小时多候选流长跑结果（2026-12-02 夜 ~ 2026-12-03）

运行目录：

```text
runs/multistream-8h-20261203-073651/
```

配置：

```text
mode: async_resumable_multi_stream_context_switch
runtime: 28800 s
threads: 16
candidate_batch: 1
max_streams_per_context: 8
prefetch_per_stream: 4
depth_window: 4
per_type_candidate_time_budget: none
```

最终结果：

```text
found = false
best_partial_parts = 30 / 39
elapsed_sec = 28800.03
max_depth = 30
contexts_created = 7108
candidate_streams_created = 51927
candidate_streams_finished = 50610
candidate_batches_generated = 8332340
candidates_generated = 7107
cooperative_generation_yields = 8274623
context_switches = 11001
candidate_timeout_prunes = 0
```

剩余件：

```text
container-main-1
container-main-2
container-main-4
container-technology
planet-board
player-supply-boxes x3
sun
```

### 关键观察

1. worker 这次基本是忙的：进程长期约 1500% CPU，`outstanding ≈ 63`，`in_flight_streams ≈ 65`，不再是单个 worker 在深挖。
2. 8 小时的最后几十万条周期日志里 best 一直是 30/39；best=30 在约 180 秒时就已达到。
3. 8 小时主要消耗在大量“候选流枚举完但零候选”的扫描上：
   - 830 万次 batch；
   - 只有 7107 个 accepted candidate；
   - 50610 条候选流 finished。
4. `candidate_timeout_prunes = 0`，所以没有任何 per-type 时间判死；但时间利用率仍然很低。
5. 同一套 multi-stream 二进制在另一次 60 秒短跑中达到过 **32/39**。说明结果受异步 worker 到达顺序/context 调度顺序影响，长跑并不单调优于短跑。
6. 当前 context frontier 没有 checkpoint，进程结束后挂起 context 丢失。

### 结论

多候选流确实解决了“worker 空闲”问题，但新的瓶颈变成了：

- 大量独立候选流只是在做无候选的完整扫描；
- 单次长跑会陷入一个巨大的、低收益的 frontier；
- 线程调度顺序会显著改变搜索路径，8 小时反而走到了 30/39 的局部区域；
- 必须加入**已完成的 zero-domain 缓存/去重、frontier checkpoint、以及多起点/portfolio**，才能让 8 小时时间真正有效。
