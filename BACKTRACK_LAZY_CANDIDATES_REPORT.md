# 候选位姿完整枚举 + 持久化游标回溯报告

## 结论

候选位姿列表改为 append-only，并通过 PlaceableCursor 分批次续生成。

- 默认 `--backtrack-max-candidates 0`：不设总数上限；
- 已经生成过的候选永不清空、永远保留在 frame 中；
- 当前批次用完但枚举未完成时，用持久化 cursor 继续生成下一批；
- 只有 `placements()` 报告 `cursor.finished=true` 时，才认为该 frame 的候选枚举完成；
- 中途时间片结束只表示“暂停”，不表示“候选已穷尽”。

因此不会因为固定候选数量上限而丢解。

## Frame 结构

每个 frame 保存：

- `candidates`：append-only 候选位姿列表；
- `next`：已经尝试到第几个候选；
- `producer.cursor`：候选生成恢复游标；
- `producer.finished`：候选枚举是否真正完成。

回溯到该 frame 时：

1. 如果 `next < candidates.size()`，直接尝试下一个候选；
2. 如果候选已用完且枚举未完成，继续生成下一批；
3. 如果枚举完成且候选全部失败，才弹出 frame 继续向父状态回溯。

## 回归结果

### 43 -> 44 件

路径：`runs/backtrack-lazy-reg1-20261201-024928/`

- found = yes
- layout = 44
- nodes = 2
- candidate_batches = 2
- candidate_trials = 2
- backtracks = 0
- total_candidate_cap = 0
- elapsed ≈ 0.67 s

### 44 -> 45 件

路径：`runs/backtrack-lazy-reg2-20261201-024931/`

- found = yes
- layout = 45
- nodes = 2
- candidate_batches = 2
- candidate_trials = 2
- backtracks = 0
- total_candidate_cap = 0
- elapsed ≈ 0.68 s

### 候选枚举完成后回溯

路径：`runs/backtrack-lazy-fail-20261201-024935/`

- found = no
- nodes = 1
- candidate_batches = 3
- candidate_trials = 0
- backtracks = 1
- elapsed ≈ 1.14 s

该用例中目标候选被完整枚举完成后，frame 才被弹出并回溯。

## 语义

现在候选生成的过程是：

```text
generate batch 1 -> candidates[0..a]
try candidates
if exhausted and not finished:
    generate batch 2 -> candidates[a+1..b]
    try new candidates
...
if finished and exhausted:
    backtrack
```

这是一个延迟完整枚举，不是数量截断。
