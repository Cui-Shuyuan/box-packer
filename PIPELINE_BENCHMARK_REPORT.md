# SETI 多项式碰撞异步流水线验收报告

日期：2026-11-28

## 结论

1. 异步流水线可以工作：GPU 线程持续提交/回读下一批，CPU 主线程处理上一批；GPU dispatch 与 CPU refinement 的重叠时间占流水线总耗时的 **87%–95%**，队列峰值为 2 批。
2. 结果一致：所有已跑分支和重复中 `incorrect_results` 均为 0。每个结果都对照了 CPU 精确几何答案，而不是只比较 CPU/GPU 多项式 proof。
3. 相比同步 GPU 路径，流水线稳定提速约 **1.93x–2.20x**（7 次运行中位约 2.06x）。
4. 但相比纯 CPU 多项式的吞吐，流水线只快约 **1.01x–1.26x**（中位约 1.15x），部分运行接近持平。当前 GPU 多项式路径在 SETI 的自然小批量下本身慢于 CPU（同步 GPU 仅为 CPU 的约 0.5x–0.7x），流水线主要是在隐藏 GPU 与 CPU 复核的串行空转，而不是让 GPU 压过 CPU。
5. 自然批量远小于当前固定 packet：8 线程搜索下每 10ms 中位 **132–152** 次碰撞检查，p95 **222–253**，最大 **278–364**；单次 `placements()` 调用平均 **63–77** 次检查，中位 39–46，p95 345–451，最大 433–599。当前 packet target 固定为 2048（captured jobs 的三分之一），约为 10ms 自然 p95 的 8–9 倍。

## 验证环境

- GPU：NVIDIA GeForce RTX 4080 SUPER
- D3D11 compute + double precision shader
- 输入：`runs/seti-horizontal-prefilter-60s-20261128-181100/input.json`
- 分支 checkpoint：
  - `runs/seti-horizontal-prefilter-60s-20261128-181100/checkpoint.bin`
  - `runs/seti-cavity-profile-600s-20261128-203640/checkpoint.bin`
  - `runs/seti-moving-cover-cache-60s-20261128-204732/checkpoint.bin`
- 每次运行先用 8 秒真实搜索捕获碰撞任务，然后分别测 cpu、gpu_serial、gpu_pipeline 三种模式。

## 自然批量

搜索的 8 个 worker 均产生检查，8 秒内总检查数约 **107k–123k**。

| 指标 | 范围/值 |
|---|---:|
| 每 10ms 检查数中位 | 132–152 |
| 每 10ms 检查数 p95 | 222–253 |
| 每 10ms 检查数最大 | 278–364 |
| 有检查的 placements 调用数（8s） | 1364–1707 |
| 每次调用检查数均值 | 63–77 |
| 每次调用检查数中位 | 39–46 |
| 每次调用检查数 p95 | 345–451 |
| 每次调用检查数最大 | 433–599 |
| 被捕获回放任务数 | 6144（每线程上限 768） |
| 捕获覆盖率 | 约 5.1%–5.7% |

注意：为避免 benchmark 持有无限任务，捕获端每线程上限 768 条、每次调用上限 192 条；因此回放语料偏向搜索早期分支。后续若要做全量吞吐结论，应提高或参数化该上限。

## 吞吐结果（7 次运行）

| 模式 | 吞吐范围 |
|---|---:|
| cpu polynomial + exact fallback | 324k–446k checks/s |
| gpu serial | 193k–237k checks/s |
| gpu pipeline | 391k–491k checks/s |

派生指标：

| 指标 | 中位 | 范围 |
|---|---:|---:|
| pipeline / cpu | 1.15x | 1.01x–1.26x |
| pipeline / gpu_serial | 2.06x | 1.93x–2.20x |
| GPU dispatch 与 CPU refinement 重叠占比 | 约 91% | 87%–95% |

canonical JSON 结果示例：

- `runs/seti-pipeline-final2-20261128-231640/stdout.log`
- `runs/seti-pipeline-final-20261128-231255/stdout.log`
- `runs/seti-pipeline-branches-20261128-231008/`
- `runs/seti-pipeline-repeat-20261128-230849/`

## 代码改动

1. `tests/face-polynomial-overlap-benchmark.hpp`
   - 按每次 `placements()` 调用统计真实碰撞检查数，用于测量自然批量。
   - 增加每次调用检查数的均值/中位/p95/max 采样。
2. `tests/face-polynomial-pipeline-benchmark.hpp`
   - 修复 `tile.sides` 编译错误；分数元组改为与默认 `boundary_score` 的墙面 side/sum 语义一致。
   - 报告自然批量统计、捕获覆盖率。
   - 报告 `pipeline_speedup_vs_cpu`、`pipeline_speedup_vs_gpu_serial`、GPU/CPU 重叠比例。
3. 构建验证：`build.ps1` 成功；`tests/face-cavity-gpu.cpp` 成功编译为
   `.build-tmp/face-cavity-gpu-pipeline-test.exe`。

## 下一步建议

1. 先做 packet size 扫描（例如 64/128/256/512/1024/2048），判断 GPU 在哪个批次大小开始比 CPU 有优势；当前自然 batch 与固定 2048 不匹配。
2. 提高捕获上限，或让 benchmark 在捕获期间持续消费任务，而不是只回放每线程前 768 条。
3. 若要真正用于搜索，把 CPU 复核从“只对 unresolved 做 exact fallback + 对照预计算 reference”改为流水线内的增量验收，并避免预计算 reference 占据验证角色。

## 后续优化实验（2026-11-28 夜）

### 1. 编译参数

`build.ps1` 新增 `-Fast` 开关：

```powershell
.\build.ps1 -Fast
```

`-Fast` 会增加 `-march=native -flto`。在本机 i7-13700K 上，benchmark 的 CPU polynomial 吞吐从约 **1.2M checks/s** 提高到约 **2.2M–2.7M checks/s**（低 tolerance、16–24 线程）；GPU pipeline 从约 **0.34M** 提高到约 **0.72M–0.81M**。注意：native 二进制不保证能移到别的 CPU。

### 2. 多项式 tolerance / degree

新增 pipeline 参数：

```text
--polynomial-overlap-pipeline <seconds> <shader> <problem> <checkpoint> \
  [tolerance_mm] [maximum_degree] [cpu_threads] [packet_size] [work_copies]
```

紧 tolerance 显著降低 unresolved exact fallback：

| tolerance | degree | fallback rate | CPU 吞吐（native, 16 threads） |
|---:|---:|---:|---:|
| 0.100 | 5 | 4.4%–8.9% | 0.22M–0.39M |
| 0.010 | 5 | 1.3%–2.3% | 0.78M |
| 0.005 | 4 | 0.10%–1.4% | 2.27M |
| 0.002 | 4 | 0.10%–3.9% | 2.20M–2.33M |
| 0.001 | 5 | 0.10%–0.7% | 2.33M |

`fallback` 降低是主要收益来源；exact 几何 fallback 比多项式判定贵一个数量级以上。代价是 fit 时间增加和 profile 内存变大。

### 3. 批量大小

用 `work_copies` 复制回放任务，固定 1 秒测试（tolerance 0.002, degree 4, 16 threads, native+LTO）：

| jobs/replay | packet | CPU M/s | GPU serial M/s | GPU pipeline M/s | pipeline kernel ms | peak ready |
|---:|---:|---:|---:|---:|---:|---:|
| 6,144 | 2,048 | 2.12 | 0.49 | 0.60 | 853 | 1 |
| 6,144 | 6,144 | 2.96 | 1.16 | 1.61 | 815 | 1 |
| 24,576 | 24,576 | 3.87 | 3.57 | 5.21 | 810 | 1 |
| 49,152 | 49,152 | 5.76 | 6.26 | **8.56** | 808 | 1 |
| 98,304 | 98,304 | 5.00 | 4.65 | 5.75 | 838 | 1 |

结论：GPU 只有在 batch 达到约 **16k–50k** 时才明显超过 CPU；batch 2k 时 GPU 利用率很低。但把任务攒到 49k 需要多分支/多 checkpoint 持续供给，不能靠阻塞搜索来凑 batch。

### 4. 实际搜索瓶颈

重要：碰撞检查不是整个搜索的唯一大头。最近 120 秒 SETI debug profile：

| 配置 | exact polygon+horizontal | orientation_geometry | cavity_constraint_build | contact_index | 其他 |
|---|---:|---:|---:|---:|---:|
| `seti-scad-direct/full` | 9.35% | 20.30% | 14.80% | 12.55% | 其余 |
| `seti-constraint-query-comparison/constraints` | 18.13% | 17.96% | 17.14% | 8.92% | 其余 |
| `seti-scad-direct/plates` | 15.70% | 24.02% | 14.14% | 7.44% | 其余 |

因此即使碰撞检查无限快，整个搜索最多也只能快约 **1.10x–1.22x**。真正的总耗时优化应优先针对 `orientation_geometry`、`cavity_constraint_build`、`contact_index`、`layout_and_contact_preparation`、`cavity_horizontal_windows` 和 `cavity_cell_membership`。旧配置中曾出现 `cavity_moving_cover` 占 83%–94% 的 profile；如果当前仍使用该配置，应先修/复用 moving-cover cache，而不是做 GPU。

## 最终选择：CPU 多项式碰撞证明 + `-Fast` + `--local-rect-cover`

### 实现

- 新增 `src/face_polynomial.hpp`：把拟合代码移入正式源码，并加入保守的 CPU 多边形对证明。
  - `pair_overlapping`：证明必然重叠，可直接拒绝候选。
  - `pair_separated`：证明必然不重叠，可跳过 exact 几何检查。
  - `pair_unresolved`：回退到原有 `sweep::overlap` / `convex_overlap`，保证正确性。
- `src/face_tiling.hpp`：
  - 为候选 Tile 增加 source form/yaw/origin 元数据。
  - 按 `(type, form, c, s)` 缓存 moving profile，按实际 geometry 缓存 checkpoint/fixed profile。
  - 默认对 `geometric_packing + nominal_three_contacts + batch_by_part` 开启多项式碰撞；可用输入 `search.polynomial_collision=false` 关闭。
  - 默认 tolerance 0.005、degree 4。
  - result JSON 增加 `polynomial_collision` 统计。
- `build.ps1` 增加 `-Fast`，当前 `bin/cavity-packer.exe` 已用 `-march=native -flto` 构建。
- 测试新增：
  - `face-cavity-gpu --polynomial-cpu-proof <input> <result.json> ...`
  - 对真实搜索捕获的碰撞对直接比较多项式 proof 与 exact 结果。

### 正确性抽样

对 7 组真实 SETI snapshot 共 **2950** 个 captured collision pairs：

- definite 判定：2936 个
- unresolved：14 个
- 与 exact 不一致：**0 个**

最后又对 `seti-scad-direct/full` 开启多项式后的更深搜索状态做了 3305 对抽查：

- definite 判定：3255 个
- unresolved：50 个
- 与 exact 不一致：**0 个**

### 端到端 A/B

条件：30 秒、8 threads、`--local-rect-cover --cavity-constraints --debug-profile`、`-Fast` 构建、同一输入和原始配置，只切换 `polynomial_collision`。3 次重复：

| 指标 | 关闭多项式 | 开启多项式 | 变化 |
|---|---:|---:|---:|
| `face_equation_checks` 平均 | 7.11M | 11.36M | +60% |
| `expanded_states` 平均 | 815 | 1101 | +35% |
| exact polygon collision worker seconds | 73–103 s | 14.5–41.7 s | 大幅下降 |
| 多项式判定次数 | 0 | 1.9M–3.8M | — |
| unresolved fallback | — | 11k–33k（约 0.6%–0.9%） | — |
| profile builds | 0 | 708–918 | — |

因此选择：

1. 不把 GPU 小批量路径放进正式搜索热路径。
2. 正式使用 CPU 多项式碰撞证明 + exact fallback。
3. 用 `bin/cavity-packer.exe`（native+LTO 构建）。
4. SETI 搜索继续使用 `--local-rect-cover --cavity-constraints`。

### 仍可继续优化

- `exact_horizontal_overlap` 现在成为更大头（5 秒 smoke 中约 7.8/40 worker-seconds），下一步可做水平重叠的解析/多项式面积证明。
- `orientation_geometry`、`cavity_constraint_build`、`contact_index` 仍是主要 CPU 阶段，可继续做按 `(form, yaw)` 缓存旋转 geometry、side faces、contact matches。
- 当前多项式只用于 complex polygon pair；convex pair 仍走快速 exact。
- 若未来能把碰撞任务自然汇集成 16k–50k 的 batch，再考虑 GPU 大 batch；小 batch GPU 不纳入主路径。

## 原型：最大剩余配件空腔剪枝

### 功能

新增 CLI：

```text
--largest-remaining-cavity-prune
--cavity-prune-angle-step N
```

逻辑：

1. 当前状态下统计所有还没放完的配件类型。
2. 选择单件体积最大的剩余类型。
3. 忽略三点接触/支撑要求，只检查这个配件是否存在任何无碰撞几何放置：
   - 枚举绕 Z 轴的角度（默认 15° 一步，加墙面方向）；
   - 枚举有限个候选 z（地面、已放零件顶部、由已有零件高度推出的底部）；
   - 用 `FreeTranslations` 和 moving/fixed inner rectangles 做保守空域查询；
   - 只要任意一个 yaw/z 存在非空自由平移域，就认为“可能放得下”，继续搜索；
   - 所有测试的 yaw/z 都为空，则剪掉当前状态。
4. 结果 JSON 新增 `largest_remaining_cavity_prune` 统计：
   - `checks`
   - `fits`
   - `prunes`
   - `yaw_tests`

### 实测

30 秒、8 线程、从零开始，同一输入：

| 指标 | 关闭 | 开启 |
|---|---:|---:|
| `max_placed` | 37 | 43 |
| `face_equation_checks` | 2.646M | 2.651M |
| 扩展状态 | 1500 | 1494 |
| 空腔检查次数 | 0 | 15,700 |
| 空腔剪枝次数 | 0 | 1,042（6.6%） |
| 剪枝探测耗时 | 0 | 约 16.0 worker-seconds（总 240s 的 6.7%） |

从 32 件 checkpoint 恢复 10 秒：

- 空腔检查：11,878 次
- 判定无空腔并剪枝：4,397 次（37%）
- 判定可能放得下：7,481 次
- 但 10 秒内 `max_placed` 仍为 32，尚未超过原 checkpoint。

### 注意

这是**实验性启发式剪枝**，不是最终严格证明：

- 角度只采样了 15° 网格 + 墙面方向，不是连续全角度。
- 只测试了有限的 z 候选值。
- 当前只检查最大单件体积配件，不检查所有剩余类型。
- 由于后续配件可能提供新的接触锚点，这个检查只能作为“几何空腔必要条件的近似剪枝”。

因此当前默认关闭，只有显式传 CLI 才启用。若要正式启用，应做更长时间 A/B，并确认不会漏掉完整解。

## 修正：移除角度步进，改为纯几何必要条件

之前的“最大剩余件空腔检查”使用 15° 角度网格和有限 z 采样，这是错误的实现方向，已移除。

现在 `--largest-remaining-cavity-prune` 只执行严格单调的几何必要条件：

1. **体积必要条件**
   - 已放配件体积 + 全部剩余配件体积 > 箱子体积时剪枝。
2. **分高度截面积必要条件**
   - 按已放配件的 z / top 切成有限个高度 slab。
   - 每个 slab 内自由截面积 = 盒子面积 - 该 slab 内 active 配件的 footprint 面积。
   - 候选配件的 footprint 面积在水平旋转下不变。
   - 如果某个候选 form 的 footprint 面积 A，在任意连续高度窗口（长度等于该 form 高度）内都能被自由截面积容纳，则 area 必要条件通过；否则剪枝。
   - 这里不再枚举旋转角，也不再枚举有限 z 采样点。

该版本是**安全但保守**的：它只会在体积或截面积上证明不可能时剪枝，不会因为漏掉某个旋转角度而误剪。

在 32 件 checkpoint 上恢复 10 秒测试：

- 空腔检查：10,359 次
- 体积剪枝：0
- 截面积剪枝：0
- 剪枝后继续的判定：10,359 次
- 探测本身耗时可忽略（`worker_other ≈ 0.18s / 80 worker-seconds`）

结论：32 件状态在体积和截面积上仍有空间，真正的问题是 2D 形状和连续旋转下的构型空间包含性。下一步必须实现精确的二维自由空间多边形 + Minkowski/构型空间判定，才能检查真正的“空腔形状能否包住配件形状”。

## 修正 2：按空腔逐个做体积上界过滤

之前的“总体剩余体积”判断没有实际意义：所有配件都在箱子里，总体积当然小于箱子体积。现在已移除该判断，改为：

1. 对当前状态按 z 切片。
2. 每个 slab 内，用 active 配件的 inner rectangles 构造自由空间。
   - 使用 inner rectangles 是保守做法：障碍物被低估，自由空间被高估。
   - 因此算出的空腔体积是真实空腔体积的上界。
3. 用所有障碍矩形的 x/y 边界做精确矩形网格分解。
4. 2D 连通分量用 grid BFS 求出。
5. 相邻 z slab 中二维自由矩形有正面积重叠的分量合并成 3D 空腔。
6. 计算每个 3D 空腔的体积上界。
7. 取剩余最大配件的最小 form 体积：
   - 如果所有空腔的体积上界都小于配件体积，则当前状态必然放不下这个配件，剪枝。
   - 否则不能仅靠体积判定，继续搜索。

这完全不是角度/位置采样，而是有限几何分界点上的矩形分解。

### 32 件 checkpoint 恢复 5 秒实测

以下实测使用了修复前的跨层体积合并。合并分量时漏加子分量体积，可能误剪。这组数字保留用于复现问题。

- 空腔检查：19,231 次
- 体积上界至少能容纳最大件的状态：3,560 次
- 所有空腔体积上界都不够的剪枝：15,671 次（81.5%）
- `max_placed`：32 → 37
- 探测耗时：`worker_other ≈ 10.8s / 40 worker-seconds`，约 27%

这说明按空腔体积先过滤确实能剪掉大量状态，并让搜索在 5 秒内从 32 件推进到 37 件。

### 当前限制

这一步只做**体积上界过滤**。体积够大的空腔仍可能因为形状不匹配而放不下配件，所以它不是完整的空腔形状包含判定。下一步应只对通过体积过滤的少量空腔，做精确的二维自由空间形状 + 候选配件形状包含计算。

## 空腔体积剪枝 A/B：32 件 checkpoint 恢复 20 秒

以下 A/B 使用了同一旧版体积实现。剪枝率和深度推进需要在修复后重测。

条件：

- 同一 1 小时 checkpoint，`max_placed=32`
- 同一二进制、同一输入
- 8 threads
- 每边重复 3 次
- 只切换 `--largest-remaining-cavity-prune`

结果：

| 指标 | 关闭剪枝（3 次） | 开启剪枝（3 次） |
|---|---:|---:|
| `max_placed` | 32 / 32 / 32 | 36 / 32 / 40 |
| 新增 expanded states | 313 / 313 / 313 | 906 / 850 / 769 |
| 新增 unique states | 313 / 313 / 313 | 7542 / 4554 / 9283 |
| 新增方程检查 | 10.38M / 10.49M / 10.29M | 9.49M / 7.55M / 7.85M |
| 空腔检查次数 | 0 | 20,744 / 23,212 / 21,089 |
| 空腔体积剪枝次数 | 0 | 13,694 / 13,079 / 16,014 |
| 探测额外 worker 时间 | 约 0.08s | 平均 15.64s / 160 worker-seconds（约 9.8%） |

解释：

- 关闭剪枝时，3 次都卡在 32 件，且都只展开了 313 个新状态；说明它一直在一个局部子树里重复消耗。
- 开启剪枝后，平均新增 expanded states 提升约 **2.7x**，新增 unique states 提升约 **22.8x**；3 次中有 2 次突破 32 件，分别到 36 和 40 件。
- 体积过滤本身有约 10% 的 CPU 探测开销，但它剪掉了 56%–76% 的待检查状态，并让搜索跳出了原来卡住的区域。
- 这次测试时间只有 20 秒，还没有找到完整方案；但“是否值得继续探索”的过滤效果已经明显出现。

## 真实多边形与临界角验证

跨层合并补上了子分量的体积。回归覆盖连通层、仅边界相接的分量、恰好够大的空腔和带孔障碍物。

可选参数 `--largest-remaining-cavity-exact-prune` 在体积和截面尺寸筛选之后运行。它对真实多边形作凸分解，计算二维布尔差和由 Minkowski 和构造的平移禁区。摆位高度的分界来自上下表面接触。平面临界角来自支持线平行、重合及三线共点的方程。允许边界接触，浮点检查带保护余量。

小型回归验证了只能斜放、斜放后恰好贴边、任意角度都放不下和孔洞内贴边四种情形。使用已验证的 67 件装箱布局检查所有前缀时，全部保留，其中 65 个由复杂度或时间上限回退。

从同一个 43 件检查点用 8 线程各续跑 20 秒。仅做尺寸预筛的版本新增 662 个状态。打开真实多边形筛选后新增 641 个状态，共发起 2,325 次形状检查，全部回退，发生 0 次剪枝。两次最深均为 43/56。当前实现的几何规模和时间上限限制了完整 SETI 输入的覆盖率。 [对照目录](runs/seti-cavity-nofit-ab-20261129-031242/)

移除固定轮廓规模上限后，同一检查点再跑 20 秒。新版从真实配件内部取一个内接圆，用圆内的八边形与实际障碍轮廓计算禁区。圆随配件转动仍占同样的形状。如果某个高度的整个圆心可放区域都被覆盖，可以直接排除该高度的所有角度。未得到证明时仍保留该分支。

本轮共检查 2,303 次，构造 43,708 个摆放高度对应的二维投影，其中 42,343 个投影被内接圆排除。所有高度均排除的布局剪枝 741 次，另有 1,562 次检查达到时限。临界角检查数为 0。最深仍为 43/56，尚未观察到搜索深度提升。 [结果](runs/seti-cavity-nofit-scaled-20261129-032652/result.json)

## 单布局形状检查预算对照

从同一 43 件检查点用 8 线程各续跑 20 秒，只切换 `--cavity-proof-ms`。剪枝计数按检查次数统计，检查点里同一布局可能对应多个任务。

| 每次预算 | 剪枝次数 | 新增唯一状态 | 开始计算临界角方程 | 算完全部临界角方程 |
|---:|---:|---:|---:|---:|
| 15 ms | 1,203 | 461 | 0 | 0 |
| 150 ms | 9,006 | 1,015 | 121 | 0 |
| 15 s | 8,970 | 0 | 8 | 0 |

三组最深均为 43/56。15 秒组在临界角事件生成阶段处理了约 221 万个方程，没有完成任何一组。这个对照支持在当前输入上暂用 150 毫秒。 [原始结果](runs/seti-cavity-time-budget-ab-20261129-035946/)

## GPU 支持线方程筛选

从 15 秒预算试跑保存的 SETI 检查点采集了 4 份深度 30 的支持线表。每份有 5,236–5,244 条线。在每份表中抽取固定的三线组合，合计 495,782 组。各模式使用同一批组合和同一个 CPU 求根函数。GPU 收到支持线和连续组合索引，批量计算方程及 Bernstein 无根界，只回传保留位图。小批模式在 GPU 筛选下一批的同时，由 CPU 验证上一批。

| 工作方式 | 处理整批的中位耗时，3 次 |
|---|---:|
| CPU 8 线程直接求根 | 171.17 ms |
| CPU 8 线程筛选后求根 | 161.59 ms |
| GPU 筛选 + CPU 求根，批量 16,384 | 196.22 ms |
| GPU 筛选 + CPU 求根，批量 131,072 | 166.87 ms |

GPU 批量 131,072 的内核累计约 0.59 ms，整批耗时含数据上传、提交、读回和 CPU 求根。GPU 排除了 28,993 组，约 5.85%。三次与 CPU 逐组合核对，根数量零差异，另验证了相切及近相切方程会保留。样本中有 218,717 组方程实际产生根。GPU 结果对照局限在这些支持线组合，未计完整的临界角摆位检查和搜索。 [原始结果](runs/seti-gpu-nofit-equations-20261129-042147/)

## GPU 直接求临界角方程的根

同一组 495,782 个 SETI 三线组合，重复 3 次。GPU 直接构造方程，用双精度沿导数链定位多项式各根。输出是两个半角坐标区间内的根。CPU 解包并转换成角度，另跑一份独立的长双精度参考结果逐组核对。

- CPU 8 线程中位耗时 173.87 ms。
- GPU 路径中位耗时 28.42 ms，约 6.1 倍快。耗时包含上传、内核、读回和 CPU 解包。GPU 内核中位耗时 12.43 ms，每轮读回 36 MiB。
- 632 组被 GPU 标记为数值不确定，约 0.13%。其中 24 组与 CPU 的根集合有差异。其余组的角度结果逐组一致，配对根的最大角度差约 1.14×10⁻¹³ rad。合成测试覆盖重根、近相切、无根和四根。

本次仅测方程求根链路。整组临界角的合并、轮廓碰撞验证、未判定分支处置和完整搜索另计。 [原始结果](runs/seti-gpu-nofit-roots-ab-20261129-043126/)

## GPU 求根和轮廓验证门禁

从同一检查点选择 4 个真实局面，分别给 CPU 和 GPU 原型 2 秒处理当前最大剩余件。GPU 批量求根后立即按真实轮廓检查返回的角度。标记数值不确定的方程用 CPU 复核。本次运行在测试入口中进行。

只斜放可行和所有角度均不可行的合成用例通过。4 个 SETI 局面在两条路径上都未判定。每个 GPU 局面计算了约 3.27 万个三线组合，调用了约 1.88 万至 1.97 万次角度几何检查。GPU 内核不足 6 ms，布局检查耗尽 2 秒。求根提前完成并未使这批布局完成判定。 [原始结果](runs/seti-gpu-nofit-layout-gate-20261129-054750/result.json)

同样 4 个局面再次续测。在完整轮廓检查前，按盒内平移范围排除候选事件。通过三条支持线的交点求出配件的平移位置，若其轮廓超出盒界（另留 0.001 mm 数值保护余量），即可跳过该事件。近乎平行和数值不确定的事件仍进一步检查。

同样每局面 2 秒，处理的三线组合增至 352.8 万–369.1 万，约为原型上一轮的 108–113 倍。每个局面排除 376.6 万–396.4 万个盒外根，完整几何检查仍约 1.8 万–2.1 万次。两个合成用例通过，4 个真实局面均未判定。组合吞吐改善，完整布局的剪枝和搜索深度还没有实测提升。 [原始结果](runs/seti-gpu-nofit-layout-screened-20261129-055017/result.json)
