# 候选位姿列表持久化回溯搜索报告

## 本次改动

把 `--backtrack-seed` 搜索从递归局部变量改为显式 choice-point frame 栈。

每个 frame 保存：

- 当前搜索深度；
- 该父状态下的完整候选位姿列表；
- 当前尝试到的候选下标 `next`；
- 是否已经生成候选列表。

搜索过程：

1. 进入一个新 frame 时，为目标变量生成候选位姿列表并保存；
2. 依次尝试 `candidates[next++]`；
3. 放入当前 layout，进入下一个变量；
4. 后续失败后返回父 frame；
5. 父 frame 保留原候选列表和游标，直接尝试下一个候选位姿；
6. 只有当父状态变化、需要重新生成子变量候选列表时，才新建 frame。

这样“移动已有配件”就是：

> 回溯到该配件的 frame，换它的下一个候选位姿。

不再需要独立的 move 操作。

## 新增统计

`backtrack_result.json` 中新增：

- `candidate_lists_created`
- `candidate_frames_created`
- `candidate_frames_exhausted`
- `candidate_list_entries`
- `max_candidate_list_size`
- `candidate_trials`
- `backtracks`
- `candidate_generation_interrupted`

搜索结果中的 `search_trace` 记录每个节点：

- 深度；
- 变量类型；
- variable kind（target / released_existing）；
- 候选位姿数量；
- 接触方程数；
- 候选生成是否因时间预算中断。

## 回归结果

### 43 件 seed + alien-B15 + outer-ring-B12

- found = yes
- layout = 44 件
- candidate_frames_created = 2
- candidate_lists_created = 2
- candidate_trials = 2
- backtracks = 0
- elapsed ≈ 1.22 s

目录：

`runs/backtrack-persist-reg1-20261201-024437/`

### 44 件 seed + 第二个 alien-B15 + outer-ring-B11

- found = yes
- layout = 45 件
- candidate_frames_created = 2
- candidate_lists_created = 2
- candidate_trials = 2
- backtracks = 0
- elapsed ≈ 1.18 s

目录：

`runs/backtrack-persist-reg2-20261201-024439/`

### 失败路径回归

43 件 seed + alien-B15 + outer-ring-B11：

- found = no
- candidate_frames_exhausted = 1
- backtracks = 1
- 没有生成错误布局

目录：

`runs/backtrack-persist-fail-20261201-024445/`

## 当前限制

- 候选生成仍可能因为单次时间片结束而只返回部分候选；frame 持久化的是“本次已生成列表”，不是连续生成到某个数量上限的完整列表。
- 当前仍通过 `--backtrack-target` 和 `--backtrack-release` 指定变量；下一步可以自动选择需要重开位姿的局部配件。
- 当前 frame 栈只在一次搜索运行内持久化；还没有写入 checkpoint 做跨进程续跑。

## 下一步

1. 给 `placements()` 增加候选数量上限，让每个 frame 稳定生成固定数量的候选位姿；
2. 自动选择回溯变量集合（局部空腔邻域）；
3. 保存 frame 栈和候选游标到 checkpoint；
4. 将搜索结果自动转换为新的 seed，继续迭代补件。
