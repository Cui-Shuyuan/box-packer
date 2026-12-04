# 新会话交接 Prompt：候选森林 + 不规则轮廓特征解析

你接手一个 Windows/WSL 工作区里的桌游 3D 打印收纳盒/装箱求解器。

## 0. 工作区

```text
Windows: D:\3dprint\packing-tools\box-packer
WSL:     /mnt/d/3dprint/packing-tools/box-packer
```

工作区不是 git 仓库。修改 `src/face_tiling.hpp` 等关键文件前，先备份到 `.build-tmp/`。

## 1. 最终目标

对 SETI 等桌游，从空盒开始，不依赖人工摆位 seed，自动找到完整装箱方案。

用户明确要求：

- 不能依赖人工 seed/局部修复作为最终产品；
- 候选位姿生成本身就是可行性检查；
- 不做独立的“剩余空腔能不能放下”的严格证明；
- 不做 1° / 1mm 网格暴力；
- 任意 yaw、真实多边形碰撞、2.5D 高度层、支撑检查；
- 候选生成不能因为 per-type 时间预算超时就判失败、跳过潜在方案；
- 允许多个搜索上下文/候选流，worker 空闲就必须去计算候选。

## 2. 程序做什么

C++20、无第三方几何库的 2.5D 多边形柱体装箱器。

输入：

```text
box.inner_size_mm
parts[].geometry
  type=box,size_mm
  type=polygon_extrusion,outer,holes,height_mm
search 配置
```

求解器只支持：

- 矩形盒子；
- 2D 轮廓沿 Z 恒定挤出的板件。

它不读真实三角网格做碰撞；STL 容器输入一般被 AABB 盒子代替。当前这是用户接受的设计。

## 3. 当前关键架构：候选清单就是搜索树

最新 C++ 实现已经把旧结构：

```text
候选 worker -> 返回候选 -> 主线程负责装箱
```

改成：

```text
worker task = expand(context, candidate stream)
  -> 计算候选位姿
  -> 每个候选直接构造 child state：
       child.layout = parent.layout + candidate
       child.remaining = parent.remaining - 1
  -> child state 回到 frontier
```

即：

```text
candidate pose = search tree edge
candidate list = branching
child state creation = packing
candidate search = packing
```

主循环只负责：

- frontier 调度；
- 收 child state；
- 完整布局验证；
- checkpoint/日志。

没有单独的 packing worker。

实现函数在 `src/face_tiling.hpp`：

```text
hardest_first_context_switch_search(...)
```

CLI：

```text
--hardest-first-context-switch
```

结果文件：

```text
candidate_forest_result.json
candidate_forest_best_poses.json
candidate_forest_best_preview.scad
```

找到完整布局时写：

```text
candidate_forest_poses.json
candidate_forest_preview.scad
```

### 候选流语义

每个 context 可并行多个候选流：

- 每个流对应一个类型；
- 每个流有自己的 `ProbeCandidateProducer` cursor；
- `in_flight` / `finished` 独立；
- 所有流进入全局 worker 优先队列；
- per-type 时间预算取消；
- 50ms 只是 cooperative yield，producer cursor 保留，之后再继续；
- 真正的 zero 只能是 `producer.finished && 没有 child`；
- `candidate_timeout_prunes = 0`。

## 4. 当前重要代码/CLI

### 4.1 构建

Linux 快速构建：

```bash
cd /mnt/d/3dprint/packing-tools/box-packer
g++ -std=c++20 -O2 -DNDEBUG -pthread -o .build-tmp/linux/cavity-packer src/main.cpp
```

Windows 构建：

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File 'D:\3dprint\packing-tools\box-packer\build.ps1'
```

当前 `bin/cavity-packer.exe` 已经用候选森林版本构建过，`--selftest` 28/28 通过。改 C++ 后要重新构建。

### 4.2 常用搜索模式

#### A. 普通 finite-candidate face tiling

用于较简单、全部是盒子的输入，例如 Dune。示例：

```bash
./bin/cavity-packer.exe \
  --input runs/dune-imperium-closed-lid-side-priority-30s/input.json \
  --output runs/dune-run \
  --face-tiling \
  --time 120 \
  --threads 16 \
  --beam-width 24 \
  --max-candidates 24
```

#### B. 候选森林 / 上下文切换

```bash
./bin/cavity-packer.exe \
  --input runs/takeover-ab-20261202/anchors_all/input.json \
  --output runs/candidate-forest \
  --face-tiling \
  --hardest-first \
  --hardest-first-context-switch \
  --hardest-first-seconds 3600 \
  --hardest-first-batch 1 \
  --threads 16
```

`--hardest-first-seconds 0` 表示不限时。正数只是整个进程的 wall stop，不是 per-type 失败判据。

### 4.3 长跑必须 detach

之前后台进程被 WSL 会话重置杀过。长跑用：

```bash
setsid bash -c 'exec ... > log 2> err' </dev/null >/dev/null 2>&1 &
```

把 PID 和日志路径写入 `.build-tmp/`。不要依赖普通 `nohup` 的后台进程在会话重置后存活。

## 5. 当前实验结果

### 5.1 SETI grouped 输入

当前常用输入：

```text
runs/takeover-ab-20261202/anchors_all/input.json
```

33 类型、39 装箱单元、盒内 358×248×66.95 mm。

历史最佳不完整结果：

```text
32 / 39
```

在旧 type-branch 搜索的强制类型顺序实验中：

```text
runs/takeover-ab10-forced-20261202/manual_z_rev/
```

重要：这个 32/39 不是最新候选森林的结果，而是旧 type-branch 搜索的结果。

候选森林 60 秒真实输入：

```text
runs/candidate-forest-real60-200500/
best=30/39
candidate_timeout_prunes=0
```

之前 multi-stream 8 小时长跑：

```text
runs/multistream-8h-20261203-073651/
best=30/39  (8 小时)
```

它证明了：

- 16 threads 时 worker 可以长期满载；
- 没有 per-type timeout 剪枝；
- 但有 800 万+ batches、只有 7107 个 accepted candidates，绝大多数时间在扫 zero-candidate 流；
- 8 小时没有突破 30/39；
- 另一次只跑 60 秒的同模式 run 曾达到 32/39，说明异步调度路径敏感、长跑不单调。

### 5.2 Dune Imperium

Dune 是纯矩形盒输入，共 20 类型、23 装箱单元，盒内 293×291×79 mm。

使用普通 finite-candidate face tiling 从空盒开始：

```text
runs/dune-solution-current-202623/
```

结果：

```text
23 / 23
总高 79 mm
lid lift 0 mm
```

独立复核：

```text
verified_reference parts=23 height_mm=79 lid_lift_mm=0
```

关键产物：

```text
runs/dune-solution-current-202623/result.json
runs/dune-solution-current-202623/preview.scad
runs/dune-solution-current-202623/dune_layout.scad
runs/dune-solution-current-202623/dune_poses.json
runs/dune-solution-current-202623/dune_plan.md
runs/dune-solution-current-202623/verify/result.json
```

候选森林模式在 Dune 上 60–120 秒能到 21/23，但 frontier 爆炸很快。Dune 完整解是普通 finite-candidate 模式找到的。

## 6. 当前核心判断：不规则板图是主要瓶颈

Dune 全是盒子，0.89 秒就 23/23。

SETI 卡住的是不规则板：

- 外轮廓 300–1800 条离散边；
- 当前用 `max_anchor_faces_per_part=6` 会丢关键面；
- 设 0 又会让候选数量爆炸。

用户的关键想法：

- 圆板只需要 `1 center + 1 radius + 厚度`；
- 圆板贴两面墙 = 圆心到两墙距离都等于半径；
- 圆心到盒子最近点距离 = 半径，就是圆-盒边/角接触；
- 圆弧、直线可以解析成少量特征；
- 几何面数、候选接触面数、支撑面必须分开。

## 7. 轮廓特征解析原型

已新增：

```text
tools/extract_contour_features.py
```

功能：

- 解析 polygon_extrusion 的 outer/holes；
- 拟合 line / arc / circle / polyline；
- 每条原始边做 densify 采样，不仅看顶点；
- 避免矩形四角被误识别成圆；
- 输出 features、最大误差、压缩率。

运行：

```bash
python3 tools/extract_contour_features.py \
  --input runs/takeover-ab-20261202/anchors_all/input.json \
  --output runs/contour-feature-sweep/v3_features_tol_0.10.json \
  --tolerance 0.10 \
  --min-arc-sweep-deg 2
```

当前结果：

```text
原始边数: 7333
tolerance=0.10mm -> 2015 features
tolerance=0.20mm -> 1791 features
tolerance=0.50mm -> 1389 features
```

典型：

```text
group-outer-ring-quarters: 1806 -> 86 features
group-alien-boards:         471 -> 85
technology-board:           305 -> 100
planet-board:               909 -> 163
starting-player-marker:     360 -> 1 circle
sun:                         48 -> 1 circle
```

按 feature 长度过滤后：

```text
>=1mm: 906
>=2mm: 445
>=3mm: 247
>=5mm: 102
```

重要结论：

- 不要把全部 2015 个 features 都当候选锚面；
- 长特征用于主要侧向接触；
- 短特征只在局部凹槽/贴边时启用；
- 极小特征只用于精确碰撞，不进入全局候选锚面。

报告：

```text
CONTOUR_FEATURE_EXTRACTION_REPORT.md
```

## 8. 下一步优先级

### 优先级 1：把 features 接入 solver

1. 往 input JSON 的 polygon_extrusion geometry 写入 line/arc/circle/original-polyline features。
2. Model 仍保留原始 outer/holes 做精确碰撞。
3. 候选生成使用 features，而不是所有原始边。
4. 长 features 作为全局候选锚面；短 features 作为局部候选锚面。
5. 加 A/B 指标：
   - 候选数；
   - yaw 数；
   - 候选方程数量；
   - 搜索深度；
   - 运行时间。

### 优先级 2：专用弧形接触方程

先做圆形/圆弧：

```text
圆-墙：center 到墙的距离 = radius
圆-盒边：center 到边距离 = radius
圆-盒角：center 到角点距离 = radius
圆-圆：圆心距 = r1 + r2
圆弧-墙/边：圆心到目标线距离 = r，并检查接触角是否在 arc span 内
```

候选 yaw 从 line direction / arc tangent 来，不需要 1° 扫描。

### 优先级 3：支撑面积改为并集

当前 `Model::fits()` 中水平支撑判断看起来是逐个已放件单独判断覆盖面积；需要确认并改成：

```text
support_union = union(同 z 平面上的已放件顶面)
supported_area = area(moving_polygon ∩ support_union)
supported_area >= support_ratio * moving_area
```

否则大板靠多个小盒共同支撑时会被错误拒绝。

### 优先级 4：候选森林 frontier 管理

当前候选森林容易爆炸：

- Dune 60 秒生成几十万 child context；
- 需要 canonical state 去重；
- 需要 finished-zero stream 缓存；
- 需要 checkpoint；
- 需要限制/持久化 frontier；
- 需要根据深度、候选域衰减、大型板件紧迫度调度。

### 优先级 5：不要回到只调静态权重

实验证明：

```text
pure area / footprint desc 大板优先 = 31/39
mixed order = 32/39
```

静态面积权重有用但不是全部。板件插入时机、支撑层是否形成、候选域衰减更重要。

## 9. 用户明确要求

用户最新思路是：

1. 没有单独 packing 阶段；
2. 候选清单就是搜索树；
3. worker 空闲时继续计算候选；
4. 不接受 per-type 时间限制导致潜在候选被跳过；
5. 不规则板需要解析成 line/arc/circle 特征；
6. 圆板用圆心/半径做接触；
7. 下一步先做轮廓解析，再讨论如何放置。

## 10. 建议新会话首先做的事

1. 读：

```text
CONTOUR_FEATURE_EXTRACTION_REPORT.md
CANDIDATE_FOREST_SEARCH_REPORT.md
CONTEXT_SWITCH_SEARCH_REPORT.md
TAKEOVER_REPORT_20261202.md
```

2. 跑自测：

```bash
./bin/cavity-packer.exe --selftest
```

3. 检查最新候选森林的 `src/face_tiling.hpp::hardest_first_context_switch_search`。
4. 继续下一阶段：把 `tools/extract_contour_features.py` 的输出 features 接入 input/model，并实现板件 feature-based candidate generation。
5. 不要先继续 8 小时盲跑。

## 11. 注意事项

- 工作区没有 git；改前备份。
- 长跑用 `setsid`，不要用普通 nohup。
- 不要用日志监控 sleep 超过 300 秒，否则工具调用可能超时并重置 shell。
- 不要把 AABB/拟合特征做最终碰撞；最终始终用原始精确 polygon。
- 候选生成可以不完整，但最终布局必须精确复核。
- 当前 bin 是候选森林版本，C++ 修改后需重新 Windows 构建。
