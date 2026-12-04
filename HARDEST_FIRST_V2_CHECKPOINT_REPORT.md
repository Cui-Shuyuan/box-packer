# Hardest-first v2：DFS 栈 + 候选游标 checkpoint / resume

## 结论

已实现可继续跑的 v2 checkpoint：

- 不再从 seed/root 重放搜索；
- 保存显式 DFS frame 栈；
- 保存每个状态帧的类型游标；
- 保存当前活动类型分支；
- 保存 lazy candidate producer 的 append-only cursor；
- 保存候选列表中尚未尝试的候选后缀与 next/trials；
- 保存 current/best layout、remaining inventory、全局搜索统计和累计时间；
- 定时原子写盘，并在时间预算耗尽时再写一次；
- `--resume FILE` 从 checkpoint 直接恢复主循环。

## CLI

```text
--hardest-first
--resume FILE
--checkpoint FILE
--checkpoint-every-sec N
```

说明：

- `--resume` 和 `--hardest-first-seed` 不能同时使用；
- 默认 checkpoint 路径为：

```text
OUTPUT/hardest_first_checkpoint.json
```

- 默认定时写盘间隔 30 秒；
- `--checkpoint-every-sec 0` 禁用定时写盘，但超时结束仍会写盘。

## checkpoint 保存内容

```text
schema
full_input_hash
root_depth
seed_parts
elapsed_sec_total
remaining[]
current_layout[]
best_layout[]
statistics{}
frames[]
```

每个 frame 保存：

```text
depth
type_cursor
state_counted
has_active
active_type
next
trials
batches
generation_sec
any_candidates
candidates[]        # 只保存尚未尝试的候选后缀
producer.initialized
producer.finished
producer.batches
producer.matches
producer.cursor.after[6]
producer.cursor.started
producer.cursor.positioned
producer.cursor.finished
producer.cursor.at_type_start
producer.cursor.single_type
```

特别处理：

- 已尝试 candidate 会被 move 进 placement 或子树，原 slot 是 moved-from；
- checkpoint 只序列化 `frame.next..end` 的未试候选；
- 恢复后 `next=0`，继续尝试未试候选；
- `PlacementWorkspace` 内存缓存不序列化，恢复时由 cursor 和当前 layout 重建；
- 静态难度分数/顺序由相同输入确定性重算，不需要持久化。

## 验证

连续三次运行：

```text
A: seed 45，运行 2 秒，超时写 checkpoint
B: resume A，运行 2 秒，继续生成 mesh-44 候选并保存活动分支
C: resume B，运行 2 秒，从候选 suffix + cursor 继续
```

结果：

```text
A: found=false timed_out=true elapsed_total≈2s
B: found=false timed_out=true elapsed_total≈6s resumed=true
C: found=false timed_out=true elapsed_total≈10s resumed=true
```

A/B/C 均正常退出，`selftest 28/28` 通过。

B 的 checkpoint 中实际存在活动 frame：

```text
frame depth=45 active_type=mesh-44-two-point
candidates=7
next=0
```

说明已经保存了未试候选 suffix；C 又基于该 checkpoint 继续运行。

## 注意

- checkpoint 恢复的是搜索控制状态，不恢复 `PlacementWorkspace` 的临时几何缓存；这些缓存会重建；
- 当前全局统计会恢复，但逐 type/逐 depth 的诊断聚合在 resume 后从当前 invocation 重新累计；
- 完整搜索仍受 candidate generation budget 限制；
- 如果搜索树真正耗尽，checkpoint 会被删除；
- 如果超时且 frame 栈非空，checkpoint 会保留供下一次 `--resume`。
