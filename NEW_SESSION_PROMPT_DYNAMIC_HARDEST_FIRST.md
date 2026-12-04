# 新会话交接 Prompt：从空盒开始、动态最难件优先的启发式装箱

你接手 Windows/WSL 工作区：

```text
Windows: D:\3dprint\packing-tools\box-packer
WSL:     /mnt/d/3dprint/packing-tools/box-packer
```

这是一个桌游 3D 打印收纳盒/装箱求解器。当前目标是：**不依赖任何人工 seed，从空盒开始自动找到可行的完整装箱方案。**  
用户明确拒绝“先人工做方案再让程序局部优化”作为最终产品。seed/local repair 只能作为验证或辅助工具。

## 用户确认的核心装箱思路

不要先做独立的“剩余空腔能不能放下最大件”的严格证明，然后才装箱。  
改为：

> **先塞当前最难塞的配件；生成它的候选位姿这一过程本身就是可行性检查和装箱尝试。**

基本搜索循环：

1. 对当前盒内状态，从剩余未放配件中选择“当前最难放”的一件 `P`；
2. 生成 `P` 在当前状态下的候选位姿列表；
3. 如果没有任何候选：当前状态回溯；
4. 有候选：逐个尝试，放入后继续递归；
5. `P` 的某个候选失败，换 `P` 的下一个候选；
6. `P` 所有候选都失败，回溯到上一层，换上一层配件的候选；
7. 某一层的配件候选都耗尽后，可以回到更早状态，改变更早配件的候选位姿，再重新尝试后续第 N+1 件。

不要再用“严格无解证明”阻塞搜索。  
用户接受启发式不完整、可能丢解，只要能被实际验证的可行方案更多、更深。

## 候选位姿的要求

不要用 1°、1mm 暴力步进扫连续空间。

候选应来自接触/几何关系：

- 三点接触：盒底/台阶/已放件顶面 + 两个不平行侧面接触等；
- 两点接触但逼近第三面也可作为候选；
- 顶点贴边、边贴顶点、边贴边、圆弧/折线段的局部接触；
- 任意 yaw，不限制 0°/90°；
- 优先大面/关键面；
- 四分之一环这类件要能嵌进由盒壁、多个盒子、不同高度差共同形成的局部凹腔；
- 使用 2.5D/高度层：z 候选来自盒底、已放件顶面、台阶；高度区间重叠才算真碰撞；
- 精确多边形验证最终候选，避免栅格误差进入最终输出。

“最难放”的动态定义优先考虑：

- 当前状态下候选位姿数量最少（MRV / fail-first）；
- 候选数为 0 直接回溯；
- 静态面积/凹度/细长/高度等指标只用于排序、tie-break、选择 top-K 先检查，不应该直接主导最终选择。

用户说：**先把“动态最难件优先 + 候选位姿回溯”落实，再讨论学习难度系数。**  
不要提前投入大量时间调权重。

## 已知失败经验

不要回到以下路线：

1. **exact cavity proof / critical_events 全局三线枚举**
   - 1 小时实验：0 次 expansion，max_placed 43，8 个 exact proof 直到 deadline unresolved；
   - `critical_events` 占 exact proof 99.98%；
   - support line 42,456 / yaw，`C(n,3) ≈ 1.27e13`；
   - 这是之前最大的时间浪费，不要默认启用。

2. **只做 micro-optimization**
   - 过去大量 phase 级优化通常只有 1% 左右收益，用户已经明确不接受继续这个循环。

3. **4 小时从空盒 batch/queue 搜索**
   - 结果 max_placed = 44 / 56；
   - 44 件在 15 秒内达到，之后接近 4 小时没有增加；
   - expanded 474,087，unique 477,351，duplicates 960,209，face equation checks 969,549,800；
   - 同深度切换和候选批处理导致巨大平台。
   - 详细见 `FROM_ZERO_4H_REPORT.md`、`FROM_ZERO_AUTONOMOUS_EXPERIMENTS.md`。

4. **固定“盒子先全部放完，再放板件”的 DFS**
   - 10 分钟 6 个顺序组合，best partial 仅 26~27 / 56；
   - 盒子能放下 26 个，但板件继续不下去；板件优先又无法建立支撑骨架。
   - 说明动态选择下一件是必要的。

5. **batch_by_part=false 的 10 分钟测试**
   - 仍然 max_placed = 44，说明单纯换调度策略不够。

## 当前代码状态

源码是 C++20、无第三方几何库。构建：

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File 'D:\3dprint\packing-tools\box-packer\build.ps1'
```

可执行文件是 Windows PE；从 WSL 可直接运行 `./bin/cavity-packer.exe`。  
程序内部有 `--selftest`；近期修改后 selftest 28/28 通过。

近期新增/修改：

- `src/face_parallel.hpp`
  - 进度日志增加区间增量、速率、cavity/exact 指标。
- `src/face_profile.hpp`
  - 新增 `cavity_layout_gate`、`cavity_exact_proof` phase。
- `src/face_tiling.hpp`
  - 新增 probe/backtrack 原型；
  - `ProbeCandidateProducer` / append-only candidate list / `PlacementCursor` 持久化；
  - `backtrack_seed_search()` 使用 frame 栈做真正回溯；
  - 支持 repeatable `--backtrack-target` 和重复数量的 target；
  - 有 `backtrack_best_preview.scad`、`backtrack_result.json`。
- 相关 CLI：
  - `--probe-seed`, `--probe-type`, `--probe-seconds`, `--probe-release`
  - `--backtrack-seed`, `--backtrack-target`, `--backtrack-release`, `--backtrack-seconds`, `--backtrack-max-candidates`（0 = 不设候选总数上限）
- 可用工具：
  - `tools/difficulty_score.py`：静态难度指标试算（面积、凹度、细长、高度，无 numpy/shapely）。
  - `tools/scad_packing.py`：SCAD/STL 到输入 JSON 的几何提取与结果导出。
- 当前工作区不是 git 仓库，修改前先备份到 `.build-tmp/`。

## 重要参考文件

- `FROM_ZERO_4H_REPORT.md`
- `FROM_ZERO_AUTONOMOUS_EXPERIMENTS.md`
- `PROBE_REPAIR_PROTOTYPE_REPORT.md`
- `BACKTRACK_LAZY_CANDIDATES_REPORT.md`
- `NEW_SESSION_PROMPT_DYNAMIC_HARDEST_FIRST.md`
- 手工真实布局 SCAD：`/mnt/d/3dprint/SETI/design-v2/height-76p5/assembly.scad`
  - 这个只用于验证模型/做回归，不作为求解 seed。

常用输入：

```text
runs/seti-scad-direct-20261128-221805/full/input.json
```

该输入有 45 个类型、56 个实例，盒内尺寸约 358 × 248 × 70 mm。

## 建议的下一步

先实现“从空盒开始 + 动态最难件优先 + 候选位姿回溯”的原型。

建议最小实现：

1. 在每个 DFS frame 对剩余配件做候选数评估；
2. 先只评估静态难度前 3~5 件，避免每层全量生成；
3. 选候选数最少且非零的件作为下一件；
4. 候选列表持久化，游标不回退；
5. 任何候选数为 0 立即回溯；
6. 候选生成使用现有接触/几何引擎，并逐步加入任意 yaw、2.5D 高度、支撑和凹槽；
7. 不做 exact cavity proof；
8. 已找到的布局用真实多边形精确复核。

第一阶段验收标准：

- 10 分钟从空盒开始，最大放置数能否超过当前 44/56；
- 若不能，记录每个深度上“候选为空 / 回溯”的分布，判断是候选生成不完整、动态选择错误，还是缺少宏观构造；
- 不要在 10 分钟没有信号时直接再跑 4 小时。

## 后续再讨论

- 静态难度系数的学习/优化；
- 候选数预测器；
- 宏观骨架构造器；
- 多起点 / 大邻域破坏重建；
- 仅作为验证/辅助工具时，才使用人工 SCAD seed。

当前阶段的核心一句话：

> **程序从空盒开始，先塞当前最难塞的件，用候选位姿生成同时完成可行性判断和装箱，失败就回溯；不追求严格证明，不在 4 小时同层平台或 exact proof 上继续浪费时间。**
