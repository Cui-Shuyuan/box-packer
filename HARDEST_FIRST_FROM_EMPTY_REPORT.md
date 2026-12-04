# 空盒动态最难件优先 + 候选位姿回溯：10 分钟原型报告

## 结论

已实现并跑通真正的空盒 DFS 原型：

- 从空盒开始，不需要任何人工 seed；
- 每个 DFS frame 动态评估剩余件候选数；
- 候选列表 append-only，生产游标持久化；
- 候选耗尽时继续同一游标生成；只有生产器真正 finished 后才弹出 frame；
- 不使用 exact cavity proof / critical_events 全局三线枚举。

真实 56 件输入的 10 分钟结果：

- **best_partial = 46 / 56**；
- 超过旧上限 44；
- 未找到完整 56 件方案；
- timed_out = yes；
- 46 件最佳前缀通过独立 `--probe-seed` 重新载入，说明其中每个 placement 都通过现有精确多边形、边界、高度与支撑复核；
- 没有把栅格近似写进最终输出。

运行目录：

```text
runs/hardest-first-real-10m-exactmrv-20261201-200054/
```

核心结果文件：

```text
hardest_first_result.json
hardest_first_best_poses.json
hardest_first_best_preview.scad
prefix_verify/probe_result.json
```

## 新增模式与 CLI

```text
--hardest-first
--hardest-first-seconds N
--hardest-first-top-k N
--hardest-first-probe-candidates N
--hardest-first-batch N
--hardest-first-probe-seconds N
--hardest-first-max-trials-per-frame N   # 0 = exhaustive frame, default 0
--hardest-first-honor-phases             # 默认跨阶段动态选件
```

复现命令：

```bash
./bin/cavity-packer.exe \
  --input runs/seti-scad-direct-20261128-221805/full/input.json \
  --output runs/hardest-first-real-10m-exactmrv-20261201-200054 \
  --face-tiling \
  --hardest-first \
  --hardest-first-seconds 600 \
  --hardest-first-top-k 4 \
  --hardest-first-probe-candidates 8 \
  --hardest-first-batch 8 \
  --hardest-first-probe-seconds 1.0 \
  --hardest-first-max-trials-per-frame 32
```

46 件前缀的独立精确载入复核：

```bash
./bin/cavity-packer.exe \
  --input runs/seti-scad-direct-20261128-221805/full/input.json \
  --output runs/hardest-first-real-10m-exactmrv-20261201-200054/prefix_verify \
  --face-tiling \
  --probe-seed runs/hardest-first-real-10m-exactmrv-20261201-200054/hardest_first_best_poses.json \
  --probe-seconds 0.05
```

输出：

```text
probe_seed_parts=46
```

## 实现要点

### 1. 每层动态 MRV（fail-first）

每个 DFS frame 先对剩余类型按静态体积/长边排序；静态指标只用于选择 top-K 探测对象，不用来直接决定下一件。

探测后按以下规则选题：

- 优先使用**完整枚举结束**的候选域做 MRV；
- cap 截断的候选数只视为下界，不能伪装成真实最小域；
- 若本轮 top-K 中有完整枚举的正域，选择其中候选数最少者；
- 候选数为 0 的件会记录，但只有整个被扫描的剩余类型都没有任何非零候选时，当前状态才回退。

这一步是本次 10 分钟结果从 30 -> 46 的关键。之前把 `cap=8` 当成真实候选数，会选中实际候选域巨大的件，把全部预算耗在同一个深度。

### 2. append-only 候选与持久游标

每个 frame 保存：

- `ProbeCandidateProducer`；
- append-only `vector<Tile> candidates`；
- `next` 游标；
- 当前 frame 已尝试数。

当前批候选耗尽时，继续同一个 producer cursor 生成下一批。不会因为批次结束丢候选；候选列表不会回退或清空。

### 3. 真正的 frame 栈回溯

- 放一个候选 -> 子 frame；
- 子状态无候选 -> 弹 frame、撤销该层 placement；
- 当前件所有候选失败 -> 弹 frame；
- 父 frame 换下一个候选；
- 某一层所有候选失败后继续向更早层回退。

### 4. 避免单帧候选平台

新增可选 `--hardest-first-max-trials-per-frame`：

- 0 = 无限候选，语义最完整；
- 正数 = 该 frame 试满 N 个候选后视为 heuristic exhausted，回到更早状态；
- 候选不会被删除，只是本轮不再继续该 frame。

本次 600 秒运行中该 cap 只触发 2 次，主要收益仍来自修正 MRV 的 exact/truncated 区分，不是靠 cap 丢解。

### 5. 最终精确复核

完整方案和最佳部分布局都会：

- 从空盒开始按放置顺序用 `Model::fits()` 重新逐件检查；
- 检查真实多边形碰撞、边界、高度、支撑；
- 侧向接触在候选生成阶段由接触方程约束；
- 46 件前缀另通过 `--probe-seed` 重新载入验证，不依赖求解过程中的缓存判断。

## 小规模回归

- `--selftest`：28/28 通过；
- 1 件盒内 case：found=yes，完整校验通过；
- 3 件空盒 case：found=yes，并用 `--verify-layout` 独立通过；
- 10 件压力 case：found=yes；
- 70mm 立方体放入 40mm 高盒：正确出现 `finished_zero` 并回溯。

## 真实 56 件实验

### 10 分钟最终统计

```text
found=no
timed_out=yes
best_partial_parts=46 / 56
selections=118
frames_created=49
type_probes=1633
candidate_trials=117
backtracks=71
zero_type_evals=757
incomplete_selection_backtracks=103
frame_trial_caps_hit=2
probe_wall_sec=599.5
candidate_continuation_wall_sec=0.459
```

### 最佳 46 件布局仍缺少

```text
gold-B27 x1
gold-B28 x1
gold-B29 x1
gold-B30 x1
inner-B26 x1
jupiter-B8 x1
mars-B14 x1
mesh-58-conditional x1
planet-B6 x1
starting-player-B25 x1
```

### 深度分布

- 深度 0..44：单链持续推进，没有回退；约 183 秒达到 best=46；
- 深度 44：3 个候选；
- 深度 45：70 个候选被尝试；
- 深度 46：69 次扩展全部找不到下一件，693 次类型探测；
- 整体 backtracks=71，说明 frame 栈真实工作，并非 beam 同层轮换。

### 剩余件候选探测分布

在深度 46 附近：

- `planet-B6`、`starting-player-B25`、`inner-B26`、四类 gold 以及 `mesh-58-conditional` 多次出现完整枚举零候选；
- `jupiter-B8`、`mars-B14` 的 probe 多次 incomplete，需要更长 probe budget 才能区分“真零”还是“未枚举完”；
- `mesh-58-conditional` 在部分 probe 中曾有截断正候选（cap hit），但最终没有推进到 47 件。

## 诊断

当前瓶颈已经不是：

- exact cavity proof；
- 单线程 DFS 无法回溯；
- 固定盒子/板件顺序；
- 缺少候选持久化。

当前瓶颈是：

1. **候选生成完整性/接触条件不足**  
   深度 46 的剩余件主要是薄板、标记 token 和一个小盒。它们需要嵌入由多个已放盒子顶面、侧壁、不同高度差形成的局部凹腔。现有三点接触生成器在这些拥挤混合高度状态下大量直接零候选，说明候选覆盖仍不完整。

2. **薄板支撑条件可能过强**  
   剩余薄板可能需要由多个共面顶面共同支撑（multi-support），并同时满足一到两个侧向接触；当前单件支撑/接触路径可能漏掉这种位姿。

3. **少件时不再需要宏骨架，但需要局部凹腔候选**  
   46/56 时盒子骨架已基本形成，下一步不是重新搭全局骨架，而是让薄板能进入局部凹腔。因此应优先增强候选生成，而不是先做难度系数学习或再跑 4 小时。

## 下一步建议

1. 为深度 46 的零候选状态增加逐组拒绝原因：
   - bounds / height；
   - exact collision；
   - side-contact equation 数量；
   - horizontal support 覆盖不足；
   - 可用 z level 缺失；
   - 2D cavity window 为空。
2. 针对薄板增强候选：
   - 多顶面共同水平支撑；
   - 高度不同的混合支撑；
   - 单侧壁 + 已放件侧壁 + 多顶面；
   - 局部凹腔内的任意 yaw 接触求解。
3. 不要在候选生成没有明确失败原因前继续 4 小时；当前 10 分钟已经给出可操作的失败分布。
4. 若候选生成确认完整而仍零候选，再进入宏观构造器/大邻域破坏重建。

## 文件修改

- `src/main.cpp`：新增 `--hardest-first` 及子选项、参数校验和帮助。
- `src/face_tiling.hpp`：
  - `append_probe_candidate_batch(..., max_add=0)` 支持带候选 cap 的持久游标；
  - 新增 `hardest_first_search()`；
  - 新增 exact-domain MRV、append-only frame、持久候选生成、frame 栈回退、逐深度诊断、精确复核和 poses/SCAD/JSON 输出。
