# 新会话交接 Prompt：后端必须真正消费 line/arc/circle 特征

## 0. 工作区

```text
Windows: D:\3dprint\packing-tools\box-packer
WSL:     /mnt/d/3dprint/packing-tools/box-packer
```

不是 git 仓库。改 `src/main.cpp` / `src/face_tiling.hpp` 前先备份到 `.build-tmp/`。

当前 Linux 构建：

```bash
g++ -std=c++20 -O2 -DNDEBUG -pthread \
  -o .build-tmp/linux/cavity-packer src/main.cpp
```

Windows 构建：

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File 'D:\3dprint\packing-tools\box-packer\build.ps1'
```

`--selftest` 当前 29/29 通过。

---

## 1. 本会话最重要的结论

### 之前拟合优化的性能收益没有落地

我们已经实现：

- 多尺度轮廓拟合；
- line/arc/circle primitive；
- fidelity 百分比参数；
- 拟合结果写入 input；
- 完整圆解析接触。

但 **C++ 候选生成后端仍然使用旧的 `SideFace` 两两直线接触模型**。

当前实际链路：

```text
拟合结果 line/arc/circle
        ↓
feature_anchor_faces()
        ↓
line -> 一个 SideFace
arc  -> 通过 add_arc_tangents() 采样成多个切线 SideFace
        ↓
target_anchor_faces() 同样把 arc 采样成切线 SideFace
        ↓
未来候选生成仍然是：
  moving SideFace × target SideFace
  两条直线方程求交
```

也就是说：

> 拟合层做完了，候选生成核心没有做。

当前 backend 不保存 `ArcContact(center, radius, span, side)`，也没有 arc-line / arc-arc 方程。因此拟合后的圆弧在进入候选生成前就又被展开成多个切线面，导致 yaw 仍然爆炸。

---

## 2. 当前优先级（非常重要）

**先不要继续调 fidelity、不要继续跑 8 小时、不要继续讨论调度。**

第一优先级：

1. 让 C++ 后端真正消费 line/arc/circle primitive；
2. 不再把 arc 展开成多个切线 SideFace；
3. 实现 arc-line / arc-arc 等真实接触方程；
4. 用小型合成测试和空盒短跑验证候选生成，不依赖任何人工 seed。

注意：

> 外部完整 seed 的唯一用途是证明该实例可解。  
> **不要把它作为搜索输入，不要用它反推或引导搜索，也不要以复现它为验证目标。**

只有 candidate backend 完成后，之前的拟合工作才有性能意义。

---

## 3. 完整 seed 的唯一意义：证明解存在

外部完整 seed 只用于说明“这个实例确实存在一个合法 39/39 装箱方案”。  
**不要把它作为 solver 输入，不要用它反推/引导搜索，也不要以“复现它”为当前验证目标。**

源工作区有：

```text
/mnt/d/3dprint/SETI/design-v2/thin-sleeve-trial/fit-check/paper-single-stack-players-wider/seed.json
/mnt/d/3dprint/SETI/design-v2/thin-sleeve-trial/fit-check/paper-single-stack-players-wider/verification.json
/mnt/d/3dprint/SETI/design-v2/thin-sleeve-trial/fit-check/paper-single-stack-players-wider/input.json
```

`seed.json`：

```text
placements_in_valid_insertion_order = 67 个物理摆放
```

`verification.json` 记录：

```text
all_parts_present = true
bounds_ok = true
no_collisions = true
contact_rule_at_insertion = true
phase_order_valid = true
passed = true
total_height_mm = 71.815
lid_lift_mm = 1.815
```

`make_seti_grouped_input.py` 已经从同一源输入生成了当前 grouped input：

```text
67
- 15 fixed top assembly items
= 52 movable physical items

stack groups:
  dual-layer-player-boards 4 -> group-player-boards 1
  alien-boards 8             -> group-alien-boards 1
  outer-ring-quarter 4       -> group-outer-ring-quarters 1
  (-13 units)

52 - 13 = 39 grouped packing units
```

这正好对应当前 grouped input 的 39 件。

**注意：grouped input geometry 已经做过，但还没有把 67 件 seed 转换成 39 件 grouped face-layout-poses。**

---

## 4. 完整 seed 转换不是当前任务

**不要先做这个，也不要把它当验证目标。**

仅当未来需要离线研究一个已知合法布局时才考虑把源 `seed.json` 转成当前 grouped input 可加载的：

```text
face-layout-poses/v1
```

规则：

- 跳过 15 个固定顶层组件：
  - species-rulebooks x8
  - player-aids x4
  - solar-system-folded-board
  - expansion-rulebook
  - rulebook

- 三个 stack group 各合并成一个 Tile：
  - `dual-layer-player-boards` 4 个同 xy、同 orientation_index=0、z 连续
    -> `group-player-boards`，z=min_z，height=18.0
  - `alien-boards` 8 个同 xy、同 orientation_index=0
    -> `group-alien-boards`，z=min_z，height=17.0
  - `outer-ring-quarter` 4 个同 xy、同 orientation_index=0
    -> `group-outer-ring-quarters`，z=min_z，height=8.5

- 其他 type_id 保持不变。

- 当前 `seed.json` 使用 `orientation_index`；目标 grouped 布局使用：
  ```json
  {
    "type_id": "...",
    "form_index": 0,
    "rotation_deg": 0,
    "position_mm": [x, y, z]
  }
  ```

大多数 seed orientation_index 是 0/1，复杂板有 2/3/4。需要确认 source orientation_index 到 grouped form/yaw 的映射。最稳妥做法：

1. 用 source input + source `Problem` 的 `oriented_of()` 产生世界 polygon；
2. 对 grouped model 的每个 form 找到一个 yaw + origin，使 world polygon 匹配；
3. 输出 grouped face-layout-poses；
4. 用当前：

```bash
./bin/cavity-packer.exe \
  --input runs/takeover-ab-20261202/anchors_all/input.json \
  --output runs/grouped-verify \
  --face-tiling \
  --verify-layout <generated_poses.json>
```

做精确复核。

如果这条完整布局通过，可以把它作为**离线回归基准**，用来检查 candidate generator 是否漏掉已知可行 pose。它不能替代“从空盒搜索”的产品要求。

---

## 5. 第二优先级任务：重写候选生成后端

### 5.1 当前问题代码

关键位置：

```text
src/main.cpp:
  ContourFeature
  ContourFeatureSet
  SideFace
  parse_contour_feature_set

src/face_tiling.hpp:
  Form
  feature_anchor_faces()     # line 转 SideFace，arc 通过 add_arc_tangents 转多个 SideFace
  target_anchor_faces()      # 同样处理 target
  whole_circle_feature()     # 只处理完整圆
  placements()               # 当前核心仍是 moving SideFace × target SideFace -> 两条直线求交
```

当前 `add_arc_tangents()` 会受：

```text
contour_arc_tangent_samples = 8
```

控制，一条 arc 生成多个切线面。这是当前最主要的重复计算来源之一。

### 5.2 目标数据结构

新增 typed contact primitive，不要让 arc 退化成 SideFace 数组：

```cpp
struct LineContact {
    Vec2 p0, p1;
    Vec2 normal;
    double offset;
};

struct ArcContact {
    Vec2 center;       // 可以位于板件 bbox 外
    double radius;
    double start_angle;
    double end_angle;
    double sweep;
    bool ccw;
    // 材料在圆弧的哪一侧 / 凸凹
    int side;
};

struct CircleContact {
    Vec2 center;
    double radius;
};
```

### 5.3 候选方程

必须实现至少：

```text
line-line    已有
line-arc     新增
arc-line     新增
arc-arc      新增（外切/内切）
circle-line  完整圆已有解析特例，迁移到统一模型
circle-arc
circle-circle
```

基本方程：

```text
line:   n · x = d

arc-line:
  n · C = d + s * radius
  接触点角度必须在 arc span 内

arc-arc:
  外切: |C1 - C2| = r1 + r2
  内切: |C1 - C2| = |r1 - r2|
  接触点必须同时在两边 arc span 内

circle-line:
  n · C = d + s * radius

circle-circle:
  |C1 - C2| = r1 + r2 或 |r1 - r2|
```

圆心在板件 bbox 外是合法的。不能限制 `arc.center` 在板内。

### 5.4 最终碰撞

最终 collision/bounds/support 仍然必须使用：

```text
原始 outer/holes polygon
```

拟合数据只用于候选生成。不要用拟合 polygon 做最终合法性判断。

### 5.5 target anchors 局部化

当前 target anchors 仍来自所有已放件的特征面。必须加：

- z 层重叠筛选；
- 当前空腔/局部距离附近筛选；
- 共线同 offset 目标线合并；
- 不把远处已放件所有面都塞进当前 anchors。

---

## 6. 已实现的其他重要改动

### 6.1 多尺度拟合工具

```text
tools/multiscale_contour_fit.py
```

参数：

```text
--fidelity 0..100
```

当前映射：

```text
0%   -> 简化凸包（无圆弧）
100% -> exact raw edges
0<f<100:
  max_deviation_mm = (100 - f) / 100 * 10mm
```

例如：

```text
fidelity 50 -> 5mm global max deviation
```

拟合包括 outer + holes，允许 arc center 在板外。

推荐输出：

```text
runs/multiscale-fidelity-50/summary.json
runs/multiscale-fidelity-50/*.json
runs/multiscale-fidelity-50/*.svg
```

当前 fidelity50 结果：

```text
99 primitives
49 lines
48 arcs
2 full circles
50 centers
```

### 6.2 注入工具

```text
tools/apply_multiscale_fits.py
```

把拟合结果写入：

```text
geometry.contour_features
```

并设置：

```text
use_contour_features = true
contour_anchor_min_length_mm = 0
contour_arc_candidate_min_length_mm = 0
contour_arc_candidate_min_radius_mm = 0
```

生成的 solver input：

```text
runs/multiscale-fidelity-50/input_fidelity50_solver.json
```

### 6.3 已修复的 bug

- 旧圆解析中角点-角点、角点-圆、圆-圆组合被删除；
- 小倒角/小圆弧候选过滤；
- 完整圆不再生成重复 flip form；
- 长方形第一件圆候选 2 个，正方形第一件 1 个；
- line 端点投影 bug 已修：
  - 使用相对 centroid 的投影；
  - 旧代码绝对投影导致 line p0/p1 沿直线平移出 polygon；
  - `tools/extract_contour_features.py` 已修复。
- candidate forest 旋转等价 child state 去重；
- checkpoint/resume 已实现；
- 50ms candidate wall slice 已移除；
- 当前 worker 使用 one-child semantic handoff，workspace 保留。

---

## 7. 当前实验数据

### 7.1 旧 v4 full feature，10 分钟

```text
best = 33/39
anchor_faces_emitted = 14707
yaw_candidates_considered = 234.7M
circle_origins_emitted = 32313
```

### 7.2 fidelity50，10 分钟

```text
best = 32/39
anchor_faces_emitted = 7447
yaw_candidates_considered = 228.5M
circle_origins_emitted = 28257
```

说明：primitive 数下降，但 yaw 几乎没有同比例下降，因为 arc 仍被采样成多个切线面。

### 7.3 之前 8 小时

最新可恢复 8h run：

```text
runs/contour-v4-resumable-8h-20261204-073449/
best = 31/39
```

更早一次 10min candidate forest 曾到：

```text
best = 36/39
runs/contour-v4-10m-20261204-000027/candidate_forest_best_poses.json
```

这 36/39 布局的剩余 3 件：

```text
container-public-markers
group-alien-boards
planet-board
```

对这 3 件从 36 prefix 做 probe，均 0 候选；需要释放已放件才能改变死端。

---

## 8. 建议的新会话执行顺序

1. 读本 prompt。
2. 运行 selftest。
3. **先修改 C++ candidate backend**，让 line/arc/circle 直接参与接触方程。
4. 用合成小例和固定 prefix probe 验证候选方程；不要依赖完整 seed。
5. 完整 seed 的存在只证明可解，不是输入/目标；当前不从它反推。
6. 修改 C++ backend 的核心内容：
   - typed line/arc/circle contacts；
   - 删除 arc tangent sampling；
   - 实现 arc-line/arc-arc 方程；
   - target anchors 局部化。
7. 从空盒跑短时间验证：
   - 检查不同 depth 是否持续产生 accepted child；
   - 检查各类 line/arc/circle 候选是否进入 frontier；
   - 不再用 8h 盲跑。
8. 只有候选完备性验证后，才讨论性能/调度。

---

## 9. 绝对不要做

- 不要继续调 fidelity 然后直接跑 8h；
- 不要继续把 arc 拆成 8 个 tangent SideFace 还称之为圆弧支持；
- 不要用拟合轮廓做最终碰撞；
- 不要把“候选被截断/时间片/数量上限”当成 finished/pruned；
- 不要在候选生成不完备时用“时间不够”解释失败。

一句话：

> **当前最大的错误不是拟合参数，而是 C++ backend 仍然把拟合结果还原成旧的 SideFace 切线锚面。下一步必须让 backend 真正按 line/arc/circle primitive 计算接触。**
