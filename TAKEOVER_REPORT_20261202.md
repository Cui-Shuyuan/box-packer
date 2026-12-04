# 接手报告：权重实验之后的状态、改进与当前 32/39 瓶颈

日期：2026-12-02  
工作区：`/mnt/d/3dprint/packing-tools/box-packer`  
目标：不依赖人工摆位 seed，从空盒开始自动找到完整装箱方案。

## 1. 程序在做什么

这是一个 2.5D 多边形柱体装箱/候选位姿求解器：

- 输入：盒子内尺寸、零件类型/数量、每个零件的真实外轮廓和高度；
- 搜索：从空布局开始，每次为某个剩余零件生成候选位姿；
- 候选来源：盒壁/已放零件的侧面向量 + 水平支撑面，解接触方程得到 yaw/XY；
- 回溯：候选失败时回退到更早状态，换候选或换类型；
- 最终用真实多边形做边界、碰撞、高度、支撑复核。

当前实验使用分组输入：

```text
runs/weight-best-long-20261202-091822/input_best.json
```

它有 33 个类型、39 个装箱单元，盒内搜索体积约 358 × 248 × 66.95 mm。

## 2. 上一个会话最后的工作

上一个会话已经完成：

1. 把路径分支搜索改成 type-branch hardest-first；
2. 加入多线程 type prefetch；
3. 加入 checkpoint/resume；
4. 做了静态难度权重扫描；
5. 最后用 `area30_slen_h30`（0.30, 0.05, 0.35, 0.30）跑了 1800 秒，best_partial = 28/39；
6. 权重结论：继续微调权重没有突破，28 附近形成平台。

相关产物：

```text
runs/weight-best-long-20261202-091822/run1800s/
runs/weight-sweep-r1-20261202-073725/
runs/weight-sweep-r1b-20261202-075706/
runs/weight-sweep-r2-20261202-081726/
runs/weight-sweep-r3-20261202-084803/
```

最后长时间运行结果：

```text
best_partial = 28 / 39
state_expansions = 1493
candidate_trials = 1492
backtracks = 1465
max_depth = 28
```

## 3. 本次接手后的关键发现

### 3.1 侧锚面上限是真正的候选覆盖瓶颈之一

输入原来是：

```json
"max_anchor_faces_per_part": 6
```

这会把复杂板件/凹多边形的可用侧锚面截断到最长的 6 条。把它改成：

```json
"max_anchor_faces_per_part": 0
```

即不截断后，同样 300 秒从空盒开始，best_partial 从 28 提升到 **31/39**。

最佳 31 结果：

```text
runs/takeover-ab-20261202/anchors_all/
```

这说明：之前权重扫描的很多差异，实际上被候选面截断掩盖了。继续只调权重收益有限。

### 3.2 强制类型顺序能进一步突破到 32/39

从一个仅用于诊断的类型顺序入手（不是人工位姿 seed），把顺序反向排列后搜索，best_partial 达到 **32/39**。

最佳 32 结果：

```text
runs/takeover-ab10-forced-20261202/manual_z_rev/
```

文件：

```text
hardest_first_result.json
hardest_first_best_poses.json
hardest_first_best_preview.scad
```

关键配置：

```json
{
  "max_anchor_faces_per_part": 0,
  "single_side_contact_fallback": false,
  "require_horizontal_support": true,
  "critical_z_alignments": false
}
```

32 件时仍然缺少的 7 个类型：

```text
data-boxes-adjustable
group-alien-boards
group-player-boards
planet-board
rune-decipher-board
solar-system-jupiter-saturn
technology-board
```

这不是严格无解证明——候选生成仍有预算截断；但它是一个强局部死端：对 32 件最佳布局做 20 秒独立 probe，7 个剩余类型全部 0 候选，其中部分 probe 正常结束、部分被截断。

### 3.3 其他实验结果

| 实验 | best_partial | 说明 |
|---|---:|---|
| 原输入权重扫描 | 28/39 | 上一个会话 |
| `max_anchor_faces_per_part=0` + 原权重 | 31/39 | 最稳定的无特殊顺序结果 |
| 基线（6 锚面）+ `filter_off` | 28/39 | 矩形 cavity filter 不是主因；尚未与全锚面组合长跑 |
| 全部锚面 + 面积重权重 | 30/39 | 与 31 接近 |
| 全部锚面 + support 放宽 | 31/39 | 支撑条件不是唯一瓶颈 |
| 全部锚面 + 单侧接触 fallback | 29/39 | 候选数增加但搜索更慢，未突破 |
| 全部锚面 + critical z alignment | 31/39 | 可增加高度层，但未突破 |
| 多种反向/交错强制顺序 | 32/39 | 多组顺序最终都卡在 32，且剩余集中在大型板件 |
| dynamic MRV（老动态选择路径） | ~12 件/90 秒 | 候选计数 probe 太慢，当前实现不可直接用于大搜索 |
| beam probe 原型 | 29/30 | 外部 subprocess 原型，未达到完整 |

## 4. 本次代码改动

代码默认行为保持原样，新能力通过显式配置/参数打开。

### 4.1 新增/可用的搜索配置

在 input JSON 的 `search` 中加入：

```json
{
  "max_anchor_faces_per_part": 0,
  "difficulty_type_order": ["type-a", "type-b"],
  "candidate_order_seed": 1,
  "single_side_contact_fallback": true,
  "single_side_contact_fallback_min_depth": 28,
  "critical_z_alignments": true,
  "require_horizontal_support": false
}
```

含义：

- `max_anchor_faces_per_part: 0`：不截断侧锚面，当前最有效的单项改动；
- `difficulty_type_order`：诊断/portfolio 用，把给定类型排到静态顺序最前；
- `candidate_order_seed`：对候选尝试顺序做确定性扰动；
- `single_side_contact_fallback`：正常三点候选为空时，沿单个侧接触滑动并取碰撞/支撑区间端点作为候选；
- `single_side_contact_fallback_min_depth`：只在指定深度后启用 fallback；
- `critical_z_alignments`：在 z 层中加入更多上下对齐临界高度；
- `require_horizontal_support: false`：研究用，放宽水平支撑；最终验证会明确写出该模式已关闭。

### 4.2 新增 CLI

```text
--hardest-first-mrv
--hardest-first-dynamic-branch-order
```

- `--hardest-first-mrv`：调用旧动态最小候选数（MRV）调度器；逻辑上符合“当前最难放件优先”，但当前串行 probe 太慢，未达到性能目标。
- `--hardest-first-dynamic-branch-order`：在 type prefetch 结果中按候选数从少到多尝试正候选分支。

### 4.3 构建状态

已重新构建：

```text
bin/cavity-packer.exe
bin/local-repack.exe
```

Windows 可执行文件 `--selftest`：

```text
passed = true
failures = 0
tests = 28
```

旧二进制已备份到：

```text
.build-tmp/cavity-packer.exe.pre-takeover-20261202
.build-tmp/local-repack.exe.pre-takeover-20261202
```

## 5. 当前判断

当前瓶颈已经不是：

- 单纯权重；
- cavity filter；
- 水平支撑阈值；
- checkpoint/resume；
- 单线程速度。

当前瓶颈是：

1. **搜索顺序一旦选错，大型板件会全部留到最后。**  
   多个不同顺序都到达 32/39，剩下 5~7 个大型板/盒，说明 32 附近存在很强的前缀依赖。

2. **候选生成虽然能构造单侧/临界候选，但空间被前面的盒子结构切碎后，剩余板件需要的中等高度连续支撑层已经不存在。**  
   32 件 probe 的剩余件大部分是 0 候选，且不只是接触方程失败，而是 free translation / support window 已经为空。

3. **动态 MRV 方向正确但当前实现太慢。**  
   每个状态串行 probe 8~16 个类型，90 秒只推进约 12 件，不适合直接跑真实输入。

4. **还没有证明 39 件在 66.95 mm 搜索高度下不可行。**  
   体积利用率约 77.2%，体积上有余量；但目前没有任何启发式或完整候选搜索找到 33 件，也没有构造性全排布。

## 6. 建议的下一步

### 优先级 1：把“大型板件截止时间”显式加入搜索顺序

当前多个 32/39 前缀都让 `technology-board`、`planet-board`、`jupiter`、`rune`、`group-player` 留到最后。建议：

- 在每个状态记录剩余大型件的**最晚可放深度/所需支撑层高度**；
- 当某大板的候选域开始接近 0 时，强制提高其分支优先级；
- type order 不再只按静态权重，而是按“候选域衰减速度”动态提前硬板。

这比继续扫权重更直接。

### 优先级 2：把 MRV 做成并行批量 probe

当前 MRV 串行 probe 是主要性能问题。可复用 v2 的 8-worker prefetch：

1. 对当前状态并行 probe 所有剩余类型；
2. 每个类型只生成最多 N 个候选，并记录是否 finished；
3. 在 finished 的正候选域中选候选数最少者；
4. 对一个候选递归，失败后再换候选或换类型。

这会把“动态最难件优先”真正落地，而不是 static order。

### 优先级 3：层感知的宏构造 / 多起点 portfolio

强制顺序从 28 提到 32，说明“先放什么”比权重数值更重要。建议做：

- 不依赖人工位姿的 generic 层顺序：按零件高度与支撑面分层；
- 对顺序做多种 portfolio（不是人工 seed）；
- 32 前缀进入局部死端时，不是继续在 32 下探查，而是回退到 25~28 层，改变大型板件插入点。

### 不建议

- 不建议继续只扫 `[area, concavity, slenderness, height]` 四维权重；
- 不建议开 4 小时同一静态顺序；
- 不建议把 `single_side_contact_fallback` 当万能解：它会找到局部候选，但在 32 死端仍为 0；
- 不建议在 39 件不可行性尚未确认前继续无界长跑。

## 7. 复现最佳当前结果

```bash
cd /mnt/d/3dprint/packing-tools/box-packer
./bin/cavity-packer.exe \
  --input runs/takeover-ab10-forced-20261202/manual_z_rev/input.json \
  --output runs/reproduce-32 \
  --face-tiling \
  --hardest-first \
  --hardest-first-seconds 300 \
  --hardest-first-batch 8 \
  --hardest-first-probe-seconds 2 \
  --hardest-first-max-trials-per-frame 0 \
  --checkpoint-every-sec 0 \
  --threads 8 \
  --hardest-first-progress-every-sec 30
```

当前最佳产物：

```text
runs/takeover-ab10-forced-20261202/manual_z_rev/hardest_first_best_poses.json
runs/takeover-ab10-forced-20261202/manual_z_rev/hardest_first_best_preview.scad
```

## 8. 一句话交接

已经确认候选面覆盖（`max_anchor_faces_per_part`）和类型顺序是这批 SETI 分组输入的两个关键变量；当前无人工 seed 的最佳记录是 **32/39**。下一步应优先实现并行的动态 MRV/大型板件截止时间，而不是继续权重微调或盲跑长实验。

## 9. 32 件布局的独立重新载入

用当前 Windows 构建 `bin/cavity-packer.exe` 对 32 件最佳布局做 `--probe-seed` 重新载入：

```bash
./bin/cavity-packer.exe \
  --input runs/takeover-ab10-forced-20261202/manual_z_rev/input.json \
  --output runs/verify-best32 \
  --face-tiling \
  --probe-seed runs/takeover-ab10-forced-20261202/manual_z_rev/hardest_first_best_poses.json \
  --probe-seconds 0.2
```

输出：

```text
probe_seed_parts=32
```

同时，对剩余 7 个类型各 probe 0.2 秒均为 0 候选。这说明 32 件前缀本身可以重新载入，且当前 32 件状态是一个强局部位形死端；但 0.2 秒 probe 不构成严格无解证明。

## 10. 按“大板面积优先”做的补充对照实验

针对“板件越大，得分越高，自然会排到前面”的假设，补做了直接实验。

### 10.1 纯面积权重

```json
{
  "difficulty_weight_area": 1.0,
  "difficulty_weight_concavity": 0.0,
  "difficulty_weight_slenderness": 0.0,
  "difficulty_weight_height": 0.0,
  "max_anchor_faces_per_part": 0
}
```

静态类型顺序前 12：

```text
technology-board
planet-board
group-player-boards
solar-system-jupiter-saturn
group-alien-boards
group-outer-ring-quarters
container-institutions
solar-system-mars
data-boxes-adjustable
container-species-rune
container-species-origin-ark
container-species-drillers
```

结果：

```text
best_partial = 31 / 39
```

剩余：

```text
container-main-1
container-main-2
container-main-4
planet-board
rune-decipher-board
solar-system-jupiter-saturn
solar-system-mars
starting-player-marker
```

### 10.2 强制按真实 footprint 面积降序

不看权重，直接按输入多边形/盒子的真实 footprint 面积从大到小排列，结果同样：

```text
best_partial = 31 / 39
剩余类型与纯面积权重完全相同
```

### 10.3 强制所有“板类”零件按面积优先

把有 `outer` 多边形的板类全部排在盒子前面，结果：

```text
best_partial = 31 / 39
```

### 10.4 大板优先 + 动态候选数分支顺序

把大板优先静态顺序和“候选数最少优先”的动态分支顺序组合：

```text
pure_area + dynamic_branch_order        = 29 / 39
footprint_desc + dynamic_branch_order   = 29 / 39
manual_z_rev + dynamic_branch_order     = 32 / 39
```

### 10.5 结论

这组实验说明：

1. `area_ratio` 已经能让大板排到最前面；
2. 纯按大板排序确实比原权重扫描的 28 好，达到 31；
3. 但它没有超过 32，反而在当前输入模型下会留下主要盒子或另一组板件；
4. 当前 32/39 的顺序不是纯按面积，而是混合顺序。

因此，“大板得分高”是必要的，但只靠静态面积分不够。下一步应该把面积分与**当前支撑层是否已经形成、剩余候选域是否开始衰减**结合起来，而不是继续提高静态 `area` 权重。

结果目录：

```text
runs/takeover-ab16-bigfirst-20261202/
runs/takeover-ab17-bigfirst-dyn-20261202/
```

## 11. “大板优先 + 继续回溯堆时间”验证

从两个 checkpoint 继续同一搜索树：

1. 纯面积大板优先，从 31/39 继续；
2. 混合顺序 + 动态候选数，从 32/39 继续。

额外运行约 5 分钟后：

```text
pure_area:
  total elapsed = 664 s
  additional states = +128
  backtracks = 140
  best_partial = 31 / 39  (没有增加)

manualzrev_dyn:
  total elapsed = 669 s
  additional states = +142
  backtracks = 202
  best_partial = 32 / 39  (没有增加)
```

结论：

- 回溯确实在发生，不是卡死；
- 但当前深度优先搜索主要在同一个根类型/候选子树里消耗时间；
- 5 分钟内新增了上百状态和上百次回溯，`best_partial` 没有提高；
- 因此“单纯堆时间”在当前 DFS 结构下收益极低，不能作为主要解法。
