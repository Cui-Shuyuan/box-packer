# 类型分支式最难件 DFS：实现与 10 分钟实验

## 结论

已把 `--hardest-first` 从旧的“动态 MRV 选一个类型 -> 候选穷尽 -> 回退上一层”改成要求的状态级类型分支语义：

1. 静态难度分数只算一次，按分数排序并缓存；
2. 每个状态按缓存顺序逐个尝试剩余类型；
3. 类型 P 无候选，或 P 的候选子树全部失败，只剪掉“P 作为当前状态下一位”这一支；
4. P 不扣库存，继续尝试第二难、第三难类型；
5. 只有真正放入某个候选时才递减库存；
6. 放入 Q 后进入子状态，重新从缓存顺序开头检查，P 如果仍剩余会再次成为候选最难件；
7. 当前状态下所有类型分支都失败，才整状态回溯。

## 实验结果

直接拿上次 46 件最优布局作为 seed 时，当前候选生成器下它是一个局部死端：

- 根状态 46 件；
- 10 个剩余类型分支全部试完；
- 时间约 8.2 秒；
- `candidate_trials=0`；
- 然后正确回退整个状态。

为了让 10 分钟实验包含可回溯的一层历史，使用 46 件最优布局的父状态：

```text
hardest_first_best_poses_45parent.json
```

也就是去掉上次最后放入的 `mesh-44-two-point`，从 45/56 继续。

结果：

```text
found = false
timed_out = false
seed_parts = 45
best_partial_parts = 46
elapsed_sec = 328.11
state_expansions = 33
type_branch_attempts = 331
type_branch_prunes = 331
candidate_trials = 32
subtree_failures = 32
backtracks = 33
max_depth = 46
max_backtrack_depth = 46
branches_no_candidate_finished = 298
branches_no_candidate_incomplete = 32
branches_with_candidates = 1
generation_budget_hits = 32
trial_caps_hit = 1
```

搜索在 328 秒因启发式搜索树耗尽而结束，不是超时。

## 语义验证

深度 45 根状态：

- `type_branch_attempts = 11`：先尝试可产生候选的 `mesh-44-two-point`，其 32 个候选全部进入深度 46；没有解后，继续尝试其余 10 个类型分支；全部失败后才回退根状态。
- `backtracks = 1`。

深度 46 子状态：

- `states = 32`；
- `type_branch_attempts = 320`：每个 46 件状态都尝试了剩余 10 个类型；
- `candidate_trials = 0`：没有任何类型在该状态下接受新件；
- `backtracks = 32`：每个状态所有类型分支失败后回退到 45。

这意味着：

- 类型 P 失败后确实会在同一状态尝试 Q，而不是立刻回退上一层；
- P 没有被从库存删除；
- 子状态会再次看到 P；
- 所有类型都失败后才发生整状态回溯。

## 46 件结果独立复核

运行输出：

```text
hardest_first_best_poses.json
```

用独立 probe 模式重新载入：

```text
probe_seed_parts=46
```

说明 46 件布局的每个 placement 都通过现有精确边界、多边形碰撞、高度和支撑复核。

## 静态难度缓存

本轮已改为：

- 每个配件类型计算一次静态分：
  `0.5*area_ratio + 0.2*concavity + 0.2*slenderness + 0.1*height_ratio`
- 排序一次，缓存 `static_type_order`；
- DFS 中不再每次重新算分或排序；
- 只遍历缓存顺序并跳过 `remaining[type] == 0`。

当前实验缓存顺序前 10：

```text
main-rules-B7
solar-B5
planet-B6
technology-B4
player-board-B0
outer-ring-B11
outer-ring-B12
outer-ring-B10
expansion-rules-B23
mesh-41-data-1
```

## 产物

```text
runs/hf-v2-seed45-10m-rerun-20261202-005905/
  hardest_first_result.json
  hardest_first_best_poses.json
  hardest_first_best_preview.scad
  prefix_verify/probe_result.json
```

结论：

- 新的类型分支式回溯语义已经实现并验证；
- 但这组 seed 下的剩余 10 类在候选生成器里仍然全部找不到下一件，因此 best 未超过 46；
- 32 个分支是 generation-budget 结束，说明仍是启发式搜索树耗尽，不是严格无解证明；
- 下一步瓶颈仍是候选生成器覆盖面，而不是类型分支/回溯顺序。
