# “候选清单就是搜索树”重构报告

日期：2026-12-03

## 1. 重构目标

把原来的：

```text
候选生成 worker
  -> 返回候选
搜索/装箱主线程
  -> 选择候选
  -> 追加 tile
  -> 创建 child context
```

改成统一模型：

```text
worker task = expand(search context, candidate stream)
  -> 计算候选位姿
  -> 每个候选立即成为 child search node
  -> child = parent layout + candidate tile + updated inventory
```

候选生成和搜索展开不再分成两个阶段。没有“装箱 worker”。

## 2. 新数据模型

### Context

```text
Context
  id
  layout
  remaining inventory
  depth
  candidate streams
  next unstarted type cursor
```

### CandidateStream

```text
CandidateStream
  type
  resumable ProbeCandidateProducer
  in_flight
  finished
```

每个 context 最多并行 8 个候选流，每个流独立计算某个类型的候选。

### ChildState

worker 不再返回裸候选列表。它直接返回：

```text
ChildState
  layout
  remaining inventory
  depth
```

每个合法候选位姿都会在 worker 内部直接构造一个 ChildState。

## 3. worker 语义

```text
pop GenerationJob(context, stream, type, layout, remaining, producer)
  -> 求候选批
  -> for each candidate:
        child.layout = parent.layout + candidate
        child.remaining = parent.remaining - 1
        result.children.push(child)
  -> 更新 producer cursor
  -> 返回 children + producer 状态
```

主循环只负责：

- 收 child states；
- 放回 frontier；
- 选择下一个要展开的 context/stream；
- 完整布局验证；
- 输出日志/结果。

主循环不再做几何放置或“选一个候选去装箱”。

## 4. 无候选超时丢弃

新语义仍是：

```text
per_type_candidate_time_budget = none
candidate_timeout_prunes = 0
```

50ms 仅用于 cooperative yield，producer cursor 原样保留，之后从同一 cursor 继续。

## 5. 验证

### 3 件 smoke

```text
candidate_forest_found=yes
placed=3/3
validation.passed=true
candidate_timeout_prunes=0
packing_stage=none; worker-generated candidates directly become child search nodes
```

### 真实 39 件输入，60 秒，16 threads

```text
candidate_forest_found=no
best_partial_parts=30/39
max_depth=30
contexts_created=119
candidate_streams_created=1027
child_states_created=118
candidates_generated=118
outstanding=64
candidate_timeout_prunes=0
```

运行目录：

```text
runs/candidate-forest-real60-200500/
```

日志显示长期：

```text
in_flight_streams = 64
outstanding = 64
worker_threads = 16
```

worker 没有被空置，候选流本身成为搜索任务。

## 6. 当前含义

现在“装箱”就是“候选生成后的 child state 入 frontier”。

```text
m 个候选位姿
= m 条 child edges
= m 棵搜索子树
```

不再存在单独的 packing worker。

## 7. 当前瓶颈

- 大量候选流完整扫描后为 zero；
- 没有 finished-zero / canonical state 缓存；
- frontier 没有 checkpoint；
- child state 数量可能爆炸；
- 60 秒可到 30/39，但当前还没有完成 39/39。

下一步应在保持“候选生成即搜索”语义不变的前提下，加入：

1. state+type 的 finished-zero 缓存；
2. frontier checkpoint；
3. depth/priority 调度与多起点；
4. child state 轻量化存储，避免深层布局反复拷贝。
