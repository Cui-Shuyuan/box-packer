# 轮廓特征接入求解器报告

日期：2026-12-03  
工作区：`/mnt/d/3dprint/packing-tools/box-packer`

## 1. 本次完成内容

已经把 `tools/extract_contour_features.py` 输出的 line / arc / circle / polyline 特征接入 C++ 求解器，但严格保持：

```text
原始 outer / holes = 唯一碰撞、边界、支撑检查几何
contour features   = 仅用于候选位姿生成
```

新增/修改：

```text
src/main.cpp
  - ContourFeature / ContourFeatureSet 数据结构和 JSON 解析
  - ShapeDef.contour_features
  - 归一化后特征坐标平移
  - 镜像版本特征坐标与圆弧方向修正
  - --use-contour-features
  - --contour-anchor-min-length N
  - --no-contour-circle-contacts

src/face_tiling.hpp
  - Form.contour_features
  - feature_anchor_faces()
  - target_anchor_faces()
  - 特征锚面缓存
  - 整圆解析接触方程
  - contour feature 诊断计数
  - 结果 JSON 输出 feature 配置和计数

tools/apply_contour_features.py
  - 把离线特征 JSON 写回 input JSON 的 geometry.contour_features
```

## 2. 输入格式

`tools/apply_contour_features.py` 会把特征输出注入到每个 `polygon_extrusion`：

```json
{
  "geometry": {
    "type": "polygon_extrusion",
    "outer": [[...]],
    "holes": [[...]],
    "height_mm": 10,
    "contour_features": {
      "schema": "seti-contour-features/v1",
      "tolerance_mm": 0.1,
      "rings": [
        {
          "ring": "outer",
          "features": [
            {"type":"line","p0":[...],"p1":[...],"max_error_mm":0.0},
            {"type":"arc","center":[...],"radius_mm":123.0,"start_angle_deg":...,
             "sweep_deg":...,"max_error_mm":0.1},
            {"type":"circle","center":[...],"radius_mm":20.5,"sweep_deg":360.0}
          ]
        }
      ]
    }
  }
}
```

使用：

```bash
python3 tools/extract_contour_features.py \
  --input runs/takeover-ab-20261202/anchors_all/input.json \
  --output runs/contour-feature-sweep/v3_features_tol_0.10.json \
  --tolerance 0.10 --min-arc-sweep-deg 2

python3 tools/apply_contour_features.py \
  --input runs/takeover-ab-20261202/anchors_all/input.json \
  --features runs/contour-feature-sweep/v3_features_tol_0.10.json \
  --output runs/contour-feature-sweep/input_features_tol_0.10.json \
  --require-all-polygons
```

求解时可在 input `search` 中启用：

```json
"use_contour_features": true,
"contour_anchor_min_length_mm": 2.0,
"contour_arc_tangent_samples": 8,
"contour_circle_tangent_samples": 8,
"contour_circle_contacts": true
```

或 CLI：

```bash
--use-contour-features
--contour-anchor-min-length 2.0
--no-contour-circle-contacts
```

## 3. 候选生成策略

### 3.1 line / arc / circle 特征锚面

- 长 line feature 直接生成一个精确的候选侧锚面。
- polyline feature 拆成线段；低于 `contour_anchor_min_length_mm` 的短段只参与精确碰撞，不作为全局锚面。
- 整圆和圆弧不再为每条离散边建一个锚面，而是生成少量 feature-scale 切线锚面。
- 圆轨道使用固定少量切向量，没有 1° 网格。
- 对已放件，target anchor 优先从同一 form 的特征生成并变换到世界坐标；缺少 profile 信息的 checkpoint 布局回退到原始轮廓，保证兼容性。
- 特征锚面按 `const Form*` 缓存，避免每次 candidate batch 重新解析展开。

### 3.2 整圆解析接触方程

对单一 outer `circle` feature 的完整圆，旋转不影响几何，因此一次性生成候选圆心，而不是匹配离散边。

精简后的实现只做用户要求的接触类别：

```text
圆 - 墙面：n · center = offset + radius
圆 - 已放件侧面：n · center = offset + radius
```

每个圆盘候选圆心只由两条非平行面约束求交得到：

```text
n1 · center = d1
n2 · center = d2
```

不再枚举：

```text
角点 - 角点
角点 - 圆
圆 - 圆
```

小倒角/小圆角也不会成为候选圆弧锚面。候选圆弧默认要求：

```text
arc length >= 5 mm
arc radius >= 1 mm
```

最终每个候选仍通过 `add_pose()` -> `Model::fits()` 的原始多边形精确检查。

圆弧目前使用 feature-scale 切线锚面，尚未实现“两个目标法线与同一圆弧 span 联立”的完整解析 arc-pair 方程；这是下一步。

## 4. 测试

Linux 构建：

```bash
g++ -std=c++20 -O2 -DNDEBUG -pthread \
  -o .build-tmp/linux/cavity-packer-contour src/main.cpp
```

自测：

```text
passed = true
failures = 0
tests = 29
```

新增自测：

```text
contour feature parsing preserves exact circle centre/radius
```

Windows 构建也已重跑：

```text
bin/cavity-packer.exe       rebuilt
bin/local-repack.exe        rebuilt
Windows --selftest          passed=true, failures=0, tests=29
```

旧二进制备份：

```text
.build-tmp/cavity-packer.exe.pre-contour-20261203
.build-tmp/local-repack.exe.pre-contour-20261203
```

独立 smoke：

```text
一个 radius=25mm 的圆盘，整个搜索找到完整布局。
face_equation_checks=0 表明解由解析圆接触方程直接生成，而不是离散边 pair 扫描。
contour_feature_metrics.circle_contact_equations_checked=12
contour_feature_metrics.circle_origins_emitted=4
```

## 5. A/B 实验结果

同一输入、同一搜索配置、8 threads、30s context-switch 搜索。

### 5.1 一轮对照

| 模式 | best | candidates | contexts | max depth | 备注 |
|---|---:|---:|---:|---:|---|
| 原始离散轮廓 | 30/39 | 77 | 78 | 30 | baseline |
| 特征锚面，关闭圆解析方程 | 33/39 | 89 | 90 | 33 | 本轮最优 |
| 特征锚面 + 圆解析方程 | 33/39 | 94 | 95 | 33 | 圆方程有额外开销 |

另一轮较早的 30s 特征运行曾达到 **34/39**；候选森林本身对线程调度和路径非常敏感，不能把单轮差异当成严格 A/B。

### 5.2 诊断计数

特征 + 关闭圆方程的一轮：

```text
anchor_face_batches_built      44883
anchor_faces_emitted         3055762
yaw_candidates_considered    2652941
```

特征 + 圆方程的一轮（这是简化前的旧实现数据）：

```text
anchor_face_cache_hits         48053
anchor_faces_emitted            7092
yaw_candidates_considered    2619115
circle_contact_equations_checked 6288840
circle_origins_emitted        1570109
```

该旧实现后来按第 11 节精简：不再生成角点/点-点/圆-圆圆心，并过滤小圆弧候选。

结论：

- 特征锚面缓存显著减少了重复锚面构建。
- 整圆解析方程产生大量候选圆心，其中绝大多数被精确 collision/support 检查淘汰。
- 当前圆解析路径正确，但性能开销仍高；下一步应加圆接触方程的顺序/去重和有界特征优先级，而不是盲目增加线程或时间。

### 5.3 长跑对照

关闭圆方程、60s：

```text
best = 29/39
```

短跑能到 33/39，长跑反而更差，再次验证候选森林 frontier 和调度路径敏感，不能靠无界长跑判断。

## 6. 最终几何正确性

- 特征不替换碰撞几何。
- `fits()` 仍使用原始 `tile.poly()` / `placed.poly()`。
- 候选生成中的 line/arc/circle 只影响尝试哪些 pose。
- 完整布局仍然通过 `model.fits(tile, prior, true)` 全量复核。
- 输出 JSON 增加：

```text
use_contour_features
contour_anchor_min_length_mm
contour_arc_tangent_samples
contour_circle_tangent_samples
contour_circle_contact_equations
contour_feature_metrics
collision_geometry_source = original outer/holes; contour features are candidate hints only
```

## 7. 当前限制

1. 圆弧解析接触尚未闭环：只做到 feature-scale 切线锚面，尚未实现 arc span + 两目标法线联立。
2. 圆解析候选已从“点-点/点-圆/圆-圆组合”精简为纯面-面方程，但目标线对仍可能随 layout 重复扫描。
3. 特征拟合有 tolerance；候选可能因为特征近似而偏离真实边界。最终精确检查会拒绝坏 pose，但可能漏掉边界附近的可行 pose。
4. 长特征/短特征的局部触发策略仍是第一版：短特征目前只由最小长度阈值排除，没有在局部凹槽条件满足时按需启用。
5. 候选森林的 path sensitivity、frontier 爆炸和 checkpoint 仍独立于本工作存在。
6. 普通多线程 hardest-first probe 路径的 worker feature 计数尚未合并；候选森林路径已合并。

## 8. 建议下一步

1. 给整圆解析候选加去重和确定性优先级：
   - wall-wall 方程优先；
   - 目标线/角点按距离候选区域排序；
   - 同一条无限直线上的多个 target segments 合并；
   - 用 producer cursor 持久化解析方程进度，避免一次 batch 扫完或重复扫描。
2. 实现真正 arc-pair 解析：
   - 由两个目标法线差求 arc 上两个 contact angle；
   - 检查两角度是否都在 arc span 内；
   - 求唯一 yaw，再解两切线方程得到 origin。
3. 对复杂板件做“长特征全局锚面 + 局部凹槽短特征按需启用”的两级策略。
4. 重新评估 support 并集判定；当前 `fits()` 仍是逐已放件覆盖，不是多个已放件顶面并集。
5. 用固定 seed/固定布局的 probe A/B 评估特征候选数，而不是只靠 30s 全局搜索的单轮 best。

## 9. 产物

```text
tools/apply_contour_features.py
runs/contour-feature-sweep/input_features_tol_0.10.json
runs/contour-feature-sweep/input_features_tol_0.10_solver.json
runs/contour-ab2-baseline-30s/
runs/contour-ab2-feature-nocirc-30s/
runs/contour-ab3-feature-circle-30s/
runs/contour-feature-nocirc-60s-20261203/
.build-tmp/linux/cavity-packer-contour
```

## 10. 2026-12-03 一小时长跑结果

### 10.1 运行配置

```text
input:  runs/contour-feature-sweep/input_features_tol_0.10_solver.json
mode:   --face-tiling --hardest-first --hardest-first-context-switch
time:   3600 s
batch:  1
threads: 16
output: runs/contour-feature-1h-20261203-214435/
```

配置包含：

```text
use_contour_features=true
contour_anchor_min_length_mm=2.0
contour_circle_contact_equations=true
```

### 10.2 结果

```text
found=false
best_partial_parts=31/39
candidate_timeout_prunes=0
elapsed_sec=3600.0
max_depth=31
contexts_created=2491
candidate_streams_created=17712
children_created=2490
candidates_generated=2490
candidate_batches_generated=1158264
cooperative_generation_yields=1139025
```

剩余 8 件：

```text
container-main-1
container-main-2
container-main-4
container-public-markers
container-technology
group-outer-ring-quarters
player-supply-boxes x2
```

### 10.3 长跑行为

- `best=30/39` 出现在 30 秒。
- `best=31/39` 在约 10 分钟前达到。
- 之后约 50 分钟没有再提升，frontier 一直保有约 155 个 live context、约 950 个 active streams。
- 最终 best 仍停在 31/39。

特征/候选计数：

```text
anchor_face_batches_built       230
anchor_face_cache_hits          17313227
anchor_faces_emitted            16618
yaw_candidates_considered       605130540
circle_contact_equations_checked 9811777
circle_origins_emitted          2450844
```

这说明 1 小时里绝大部分工作量用于重复的候选/yaw 扫描，而不是产生新的 accepted child state。即使没有 per-type timeout，搜索仍被超长零候选流和路径调度主导。

### 10.4 31/39 前缀局部 probe

对 31 件 best prefix 的剩余 7 个类型做 `--probe-seconds 3`：

```text
container-main-1                  finished, 0 candidates
container-main-2                  finished, 0 candidates
container-main-4                  finished, 0 candidates
container-public-markers          finished, 0 candidates
container-technology              finished, 0 candidates
player-supply-boxes               finished, 0 candidates
group-outer-ring-quarters         interrupted at 3s, 0 candidates
```

除一个被 probe 预算截断的板件外，其余剩余类型在 3 秒内完整结束且 0 候选。结合 50 分钟无提升，可以判断 31/39 布局是一个很强的局部死端；3 秒 probe 不是严格无解证明。

### 10.5 结论

- 这轮 1 小时长跑没有超过此前短跑 33/39 或历史 32/39，说明候选森林仍存在明显的路径敏感/长跑不单调问题。
- 特征接入和精确圆接触方程本身工作正常，但当前实现产生了巨量 yaw/contact 检查。
- 不建议直接追加 8 小时盲跑。下一步应优先做：
  1. 解析方程进度持久化，避免重复扫描同一 producer batch；
  2. frontier canonical state 去重和 finished-zero stream 缓存；
  3. 按候选域/深度调度，而不是长期保留 155 个 context 各自扫零；
  4. 对圆解析候选做确定性去重和接触方程优先级排序。


## 11. 按用户反馈简化：只保留面-面与面-圆心接触

### 11.1 变更

用户指出：

- 候选生成应只有面-面接触，以及圆心到面的距离计算；
- 角点-角点、圆-圆这类额外组合不应产生候选圆心；
- 小倒角、小圆角不能当圆弧/圆心候选。

已完成：

1. 删除整圆解析中的：
   - 线-角点候选；
   - 角点-角点候选；
   - 线-圆候选；
   - 圆-圆候选；
   - 角点-圆候选。
2. 整圆只保留两条目标直线面的交点作为候选圆心。
3. 新增候选圆弧阈值：
   ```json
   "contour_arc_candidate_min_length_mm": 5.0,
   "contour_arc_candidate_min_radius_mm": 1.0
   ```
4. 新增 CLI：
   ```text
   --contour-arc-min-length N
   --contour-arc-min-radius N
   ```
5. 精确碰撞仍然使用原始 outer/holes，小倒角不会被删除，只是不参与候选锚面。

### 11.2 有效特征数量

SETI 特征输入中，两侧 flip form 合计：

```text
arc_features_total = 268
arc_features_candidate_eligible = 30
```

约 89% 的 arc feature 不进入候选圆弧锚面。它们仍属于精确多边形几何。

### 11.3 圆心候选数量对比

简化前一轮 30 秒：

```text
circle_origins_emitted = 1,570,109
```

简化后的 30 秒运行出现波动：

```text
run A: best=32/39, circle_origins=22,494, circle_equations=5,002,402
run B: best=29/39, circle_origins=30,348, circle_equations=2,166,220
```

圆心候选生成量稳定下降到约 2~4 万个量级，相比简化前的 150 万级下降约 40~70 倍。剩余 equation check 仍来自“每个 layout 反复枚举目标线对”，但不再包含点数平方组合。

注意：候选森林本身的 best 仍受路径调度影响，所以 29/32 的 short-run best 差异不能归因于该几何简化。

### 11.5 小倒角从 extractor 输出层面标记

`tools/extract_contour_features.py` 新增参数：

```text
--candidate-arc-min-length-mm 5.0
--candidate-arc-min-radius-mm 1.0
```

每个 feature JSON 现在有：

```json
"candidate_anchor": true | false
```

对于小圆弧/倒角：

```json
{
  "type": "arc",
  "candidate_anchor": false,
  "note": "exact collision geometry only; not a global candidate anchor"
}
```

solver 解析该字段并跳过 `candidate_anchor=false` 的候选锚面；原始 outer/holes 几何完全不变。

重新生成 v4 特征后：

```text
features = 2015
lines = 1859
arcs = 134
circles = 2
arc_candidate_anchors = 15
arc_exact_only = 119
```

也就是说约 89% 的 arc feature 只参与精确碰撞，不再进入候选圆弧锚面。两侧 flip form 后 solver 统计为：

```text
arc_features_total = 268
arc_features_candidate_eligible = 30
```

产物：

```text
runs/contour-feature-sweep/v4_features_tol_0.10.json
runs/contour-feature-sweep/v4_summary_tol_0.10.json
runs/contour-feature-sweep/input_features_v4_tol_0.10.json
runs/contour-feature-sweep/input_features_v4_tol_0.10_solver.json
```

### 11.4 当前结论

- 用户指出的点-点/点-圆/圆-圆圆心组合确实是之前候选爆炸的直接原因。
- 小倒角候选过滤后，候选圆弧从 268 个降到 30 个。
- 目前圆件候选生成已经回到“面-面接触”的合理模型，不再产生数百万个不合理圆心。
- 后续若还要降低 line-pair 检查量，应做共线约束合并、局部目标线筛选和 cursor 进度持久化。

### 11.6 为什么圆心计数仍有约 1 万

最新 30 秒诊断运行：

```text
circle_analytics_passes                   1270
avg target line groups per pass           82.94
circle_contact_equations_checked          9,562,092
avg pair checks per pass                  7529
circle_origins_emitted                    11,388
avg in-bounds centres per pass            8.97
```

这说明剩余圆心数量主要不是单次解析组合爆炸，而是乘法：

```text
circle centers = analytic passes
               x (valid face pairs per pass)
               x (z-levels / flip forms / contexts / producer resumes)
```

进一步优化方向：

1. 对 z>0 的圆件，在进入解析扫描前先做一个保守的“是否存在支撑平面”快速检查；
2. 对同一个 producer/context，把 `(layout, z, form)` 的已扫描解析中心持久化；
3. 目标线只保留与当前候选区域相交/相邻的线；
4. 继续把 analytic pass 的进度写入 `PlacementCursor`，避免每次 job 从同一 z/form 重扫。

已加入的临时优化：

- 共线同 offset 目标线分组，圆接触验证时检查组内任一有效线段；
- `emit_circle_origin` 在送入 `add_pose/fits()` 前先做旋转后尺寸域的快速 bounds 拒绝；
- 同一 producer 的圆心按 `(x, y, z, form)` 持久去重。

这些优化让单次误生产候选显著下降，但 context/z-level 重复仍会造成总计约万级圆心尝试。

### 11.7 单板实例：technology-board

为了直接检查“给一块板配了几个圆心”，用 v4 特征输入只保留 `technology-board`，在空盒中运行单件搜索。

输入特征：

```text
line features     92
arc features      5
polyline features 3
circle features   0
```

其中 5 个 arc 全部是 <5 mm 的小倒角/小圆角，`candidate_anchor=false`。solver 运行结果：

```text
arc_features_total             10   (flip form 后)
arc_features_candidate_eligible 0
circle_analytic_passes          0
circle_contact_equations_checked 0
circle_origins_emitted          0
anchor_faces_emitted           70
```

结论：

```text
technology-board 的候选圆心数 = 0
```

它的候选生成只用直线面锚面；5 个真实小圆弧仍留在原始 outer 中用于精确碰撞，但没有被当成圆心候选。

作为对照，真正的整圆件 `starting-player-marker` 在空盒单件状态下：

```text
forms_with_features             1
circle_analytic_passes          1
circle_contact_equations_checked 6
circle_origins_emitted          4
```

完整圆是旋转对称的，因此不再生成镜像 flip form。作为空矩形箱中的第一件，180° 箱体旋转等价关系为：

```text
(x, y) ~ (W-x, D-y)
```

四个角接触位置因此折叠成两个对角线代表：

```text
代表 1: (r,r)       ~ (W-r,D-r)
代表 2: (W-r,r)     ~ (r,D-r)
```

所以空箱第一件完整圆的候选圆心更新为 2 个。它们是两个候选摆放状态，不是两个零件圆心特征；零件本身仍然是 1 center + 1 radius。

产物：

```text
runs/contour-circle-count-technology-board/result.json
runs/contour-circle-count-starting-player-marker/result.json
```

### 11.8 旋转对称候选与状态去重

用户要求：

- 长方形箱第一件圆形件时，180° 旋转等价的候选只算一个；
- 正方形箱还要考虑 90° 旋转；
- 不是只对第一件去重，所有搜索状态都要检查旋转等价。

实现分两层。

#### 第一层：空箱第一件圆心的旋转折叠

对完整圆，候选圆心世界坐标按允许的箱体旋转轨道取字典序最小代表：

```text
长方形：0° / 180°
正方形：0° / 90° / 180° / 270°
```

实测空盒单件：

```text
圆件 + 长方形盒：circle_origins_emitted = 2
圆件 + 正方形盒：circle_origins_emitted = 1
```

对应几何：

```text
长方形四个角位置 -> 两组 180° 等价对角位置
正方形四个角位置 -> 一组 90° 等价位置
```

#### 第二层：candidate forest 所有 child state 去重

候选森林在插入 child context 前，对整个 layout 做旋转规范化哈希：

```text
rectangle child rotations = 0°, 180°
square child rotations    = 0°, 90°, 180°, 270°
```

哈希包含：

```text
每个 tile 的 type、z、height、旋转后 outer/holes 多边形
```

相同旋转等价 layout 不再创建新 context。

两圆件 smoke：

```text
rectangle x2: child_states_created=7, contexts_created=5,
              rotation_duplicate_child_states_dropped=2
square x2:    child_states_created=10, contexts_created=3,
              rotation_duplicate_child_states_dropped=7
```

真实 v4 SETI 30 秒 smoke：

```text
rotation_duplicate_child_states_dropped=5
child_state_canonicalization=rotation_0_180_rectangle
```

去重只作用于旋转等价，不做镜像折叠；这与当前用户指定的箱体对称规则一致。哈希使用双 64-bit 旋转规范化键，碰撞概率可忽略，但仍是启发式状态去重而非全局最优证明。

产物：

```text
runs/contour-symmetry-rectangle/result.json
runs/contour-symmetry-square/result.json
runs/contour-rotation-dedup-rect-x2/candidate_forest_result.json
runs/contour-rotation-dedup-square-x2/candidate_forest_result.json
runs/contour-rotation-dedup-v4-30s/candidate_forest_result.json
```

## 12. 最新简化后从头 10 分钟结果

运行：

```text
runs/contour-v4-10m-20261204-000027/
input:  runs/contour-feature-sweep/input_features_v4_tol_0.10_solver.json
mode:   candidate-forest context switch, empty start
time:   600 s
threads: 16
batch:  1
```

结果：

```text
found = false
best_partial_parts = 36 / 39
elapsed_sec = 600.0
candidate_timeout_prunes = 0
contexts_created = 264
candidate_streams_created = 1369
child_states_created = 270
candidates_generated = 270
rotation_duplicate_child_states_dropped = 7
max_depth = 36
```

剩余 3 件：

```text
container-public-markers
group-alien-boards
planet-board
```

### 12.1 候选增长

时间线：

```text
30 s  -> 34/39
270 s -> 36/39
600 s -> 36/39
```

约 4.5 分钟后达到 36/39，剩下 5.5 分钟没有提升。

### 12.2 圆心生成量

```text
circle_analytic_passes            2
circle_contact_equations_checked  8556
circle_origins_emitted            55
arc_features_total                268
arc_features_candidate_eligible   30
```

整个 10 分钟搜索只产生 55 个整圆候选圆心，而之前 1 小时旧实现产生过 2,450,844 个。说明圆/圆弧候选生成已经从异常量级回到小量级。

其他候选指标：

```text
anchor_face_batches_built         261
anchor_faces_emitted              19267
anchor_face_cache_hits            2622946
yaw_candidates_considered         175313664
```

仍有 1.75 亿量级 yaw 检查，这是下一阶段的主要性能瓶颈；但 accepted child 只有 270 个，说明大量生成时间仍花在无效 candidate stream 扫描上。

### 12.3 36/39 前缀 probe

用 36 件 best prefix probe 剩余 3 件，每件 5 秒：

```text
container-public-markers       finished, 0 candidates
group-alien-boards             interrupted at 5s, 0 candidates
planet-board                   interrupted at 5s, 0 candidates
```

该前缀看起来是很强的局部死端；两个被截断的 probe 不构成严格无解证明。

产物：

```text
runs/contour-v4-10m-20261204-000027/candidate_forest_result.json
runs/contour-v4-10m-20261204-000027/candidate_forest_best_poses.json
runs/contour-v4-10m-20261204-000027-probe/probe_result.json
```

## 13. 去掉 50ms wall-clock 切片后的 10 分钟试跑

修改：

- 候选生成内部不再使用 50ms wall-clock 时间片；
- worker 沿 producer cursor 直到：
  - 找到一个 accepted child，或
  - producer.finished 且无候选（真正剪枝），或
  - 显式全局 checkpoint/deadline interrupt；
- 每次 handoff 只产生一个 child edge，作为 DFS 分支边界，不截断候选域；
- `PlacementWorkspace` 跨 handoff 保留；
- 候选域 accepted-candidate 截断、per-type timeout 均为 0/none；
- 每 120 秒 checkpoint 一次。

运行：

```text
runs/contour-noslice-branch-10m-20261204-201126/
```

结果：

```text
found = false
best_partial_parts = 33 / 39
elapsed_sec = 602.1
max_depth = 33
candidate_batches_generated = 6,577
candidate_streams_created = 6,580
child_states_created = 1,573
candidates_generated = 1,573
cooperative_generation_yields = 318
candidate_timeout_prunes = 0
checkpoint_writes = 7
rotation_duplicate_child_states_dropped = 467
```

剩余 6 件：

```text
container-main-1/2/3/4
player-supply-boxes x2
```

配置结果：

```text
candidate_batch = 1 (semantic DFS edge handoff)
candidate_domain_limits = none
cooperative_preemption_quantum_sec = 0
per_type_candidate_time_budget = none
```

checkpoint 大小增长到约 103 MB；周期性落盘和 resume 逻辑正常。

产物：

```text
runs/contour-noslice-branch-10m-20261204-201126/candidate_forest_result.json
runs/contour-noslice-branch-10m-20261204-201126/candidate_forest_checkpoint.json
runs/contour-noslice-branch-10m-20261204-201126/candidate_forest_best_poses.json
```

## 14. 候选特征压缩：异形板线条/圆心数量

新增：

```text
tools/compact_candidate_features.py
```

压缩规则：

- 删掉候选长度 < 5mm 的 line；
- line 按法线方向每 10° 分组，每组每个 ring 只保留最长 2 条；
- arc 只保留：
  - radius >= 1mm
  - arc length >= 5mm
  - sweep >= 20°
- polyline 不作为全局候选锚面；
- 完整圆全部保留；
- 原始 outer/holes 完全不动，仍用于精确碰撞。

产物：

```text
runs/contour-feature-sweep/v6_compact_features.json
runs/contour-feature-sweep/v6_compact_summary.json
runs/contour-feature-sweep/input_features_v6_compact.json
runs/contour-feature-sweep/input_features_v6_compact_solver.json
```

### 14.1 总体结果

```text
input features                    2015
candidate features                  68
input lines                       1859
candidate lines                     65
input arcs                         134
candidate arcs                      11
input circles                        2
candidate circles                    2
input candidate circle centers      17
candidate circle centers            13
```

### 14.2 异形板逐件结果

oldAnchor = line>=2mm + polyline>=2mm + significant arc tangent anchors。  
oldC/newC = 候选圆心 unique center 数。

```text
part                             all_lines oldLine oldPoly oldArc oldAnchor newLines newArc newAnchor oldC newC
technology-board                        92      21      14      0        35        5      0         5    0    0
planet-board                           151      42      91      0       133        4      0         4    0    0
solar-system-jupiter-saturn            409      88      47      6       141       17      2        19    3    2
solar-system-mars                      194      26      33      8        67        4      3         7    4    3
rune-decipher-board                    439      91      13      7       111       13      2        15    3    2
solar-system-inner                     239      64      14     10        88        4      3         7    4    3
gold-scoring-tiles                     160      21      10      0        31        3      0         3    0    0
group-player-boards                      4       4       0      0         4        4      0         4    0    0
group-alien-boards                      83      23      64      0        87        3      0         3    0    0
group-outer-ring-quarters               88       8       2      2        12        8      1         9    1    1
```

异形板合计：

```text
旧候选侧锚面     约 707
新候选侧锚面     约 68
旧候选圆心       15
新候选圆心       11
```

### 14.3 solver smoke

10 秒 compact-feature smoke：

```text
features_in_forms              134
features_in_forms              154
arc_features_total              22
arc_features_candidate_eligible 22
anchor_faces_emitted          1266
yaw_candidates_considered     578,507
```

对比旧 v4 10 分钟运行：

```text
yaw_candidates_considered      234,690,723
anchor_faces_emitted           14,707
circle_origins_emitted         32,313
```

候选面与 yaw 计算量已大幅下降。

## 15. v6 compact features 10 分钟试跑

配置：

```text
input:  runs/contour-feature-sweep/input_features_v6_compact_solver.json
mode:   candidate forest, empty start
time:   600 s
threads: 16
batch:  1
checkpoint every 120 s
```

结果：

```text
found = false
best_partial_parts = 30 / 39
elapsed_sec = 601.1
max_depth = 30
candidate_timeout_prunes = 0
```

统计：

```text
features_in_forms               154
anchor_faces_emitted           2884
yaw_candidates_considered      52,635,552
circle_analytic_passes           280
circle_contact_equations_checked 704,948
circle_origins_emitted          11,194
candidate_batches_generated      10,548
child_states_created              1,625
checkpoint_writes                     7
rotation_duplicate_states_dropped   143
```

对比未压缩 v4 的 10 分钟试跑：

```text
                               v4 full      v6 compact
best_partial_parts             33           30
anchor_faces_emitted           14707        2884
yaw_candidates_considered      234.7M       52.6M
circle_origins_emitted         32313        11194
```

结论：

- 候选面/yaw 计算量下降约 4~5 倍；
- 但 best depth 从 33 降到 30；
- 说明当前 compact 规则可能过度删除了对装箱有用的局部候选面，或者只是路径调度差异；
- 不应直接从一次 short run 断言特征压缩有害，但 `planet-board`/`solar-system-inner` 只剩 4 个候选面，确实可能偏少。

较温和的下一档可以是每法线方向保留 3 条：

```text
planet-board                    6 面
rune-decipher-board            17 面
solar-system-jupiter-saturn    18 面
其他件保持 3~9 面
```

这样总候选面仍远低于几百，但比当前 top2 规则保留更多局部接触机会。

## 16. Fidelity=50% 多尺度拟合 10 分钟试跑

拟合输入：

```text
runs/multiscale-fidelity-50/input_fidelity50_solver.json
```

拟合配置：

```text
fidelity = 50%
max deviation = 5mm
min arc sweep = 15 deg
min arc radius = 1mm
max arc radius = 300mm
```

结果：

```text
found = false
best_partial_parts = 32 / 39
elapsed_sec = 601.5
max_depth = 32
candidate_timeout_prunes = 0
```

剩余 8 件：

```text
gold-scoring-tiles x3
group-alien-boards
planet-board
player-supply-boxes
technology-board
```

统计：

```text
features_in_forms                 196
arc_features_total                 96
arc_features_candidate_eligible    96
anchor_faces_emitted             7447
yaw_candidates_considered        228,522,220
circle_analytic_passes              419
circle_contact_equations_checked   2,574,772
circle_origins_emitted              28,257
candidate_batches_generated          9891
child_states_created                 1965
checkpoint_writes                        7
rotation_duplicate_states_dropped      326
```

对比之前 10 分钟：

```text
                          v4 full   fidelity50
best_partial_parts        33        32
anchor_faces_emitted      14707     7447
yaw_candidates            234.7M    228.5M
circle_origins            32313     28257
```

观察：

- 拟合轮廓 primitive 数明显下降，但 yaw 仍未同比例下降；
- 原因是每条圆弧仍被采样成多个切线锚面，且候选枚举仍会把大量目标面组合起来；
- 这轮 10 分钟 best=32，略低于之前 full-resolution 的 33/39，但高于更激进的 v6 compact 的 30/39；
- 单次 candidate-forest 运行仍受调度路径影响，不能单独作为 fidelity 是否更好的严格结论。

产物：

```text
runs/multiscale-fid50-10m-20261204-222428/candidate_forest_result.json
runs/multiscale-fid50-10m-20261204-222428/candidate_forest_checkpoint.json
runs/multiscale-fid50-10m-20261204-222428/candidate_forest_best_poses.json
```
