# SETI 内接圆空腔局部化报告

日期：2026-11-29

## 结论

实现了按 moving part 内接圆收缩 free space 的 cavity localization。

完整真实难例：

```text
outcome = excluded
arrangements = 3
triples_submitted_to_gpu = 7,373,340
gpu_root_records_returned = 225,625
angles_checked_against_polygon = 124,830
wall_ms = 2,317.9 ms
```

结果目录：

- `runs/seti-nofit-inscribed-local-final-20261129-222215/result.json`
- `runs/seti-nofit-inscribed-local-final-20261129-222215/debug.log`

相比上一轮全局支持线版本：

| 指标 | 上一轮 | 本轮 |
|---|---:|---:|
| wall_ms | 59,991.9 | **2,317.9** |
| triples | 792,034,855 | **7,373,340** |
| root records | 7,539,637 | **225,625** |
| angles checked | 4,248,770 | **124,830** |
| outcome | excluded | excluded |

候选 triple 减少约 **107x**，完整 wall 减少约 **25.9x**。

## 核心思路

### 1. moving part 内接圆

新增：

```cpp
InscribedDisk moving_inscribed_disk(const Pieces& moving)
```

对每个凸分解 piece：

- 取 piece 质心；
- 计算该质心到所有边的半平面距离；
- 取最大内接圆半径。

该圆在 moving part 内，因此绕 Z 旋转时始终位于 moving part 内部。

设：

```text
c_local = 内接圆圆心
r       = 内接圆半径
c_world = q + R(theta)*c_local
```

任何合法摆放都必须满足：

```text
以 c_world 为圆心、半径 r 的圆完全位于自由空间内
```

### 2. 保守 erosion

用内接八边形 O 近似 disk：

```text
O subset of disk(c_world, r)
```

因此：

```text
solid inflated by O  subset of solid inflated by full disk
```

补集是真实可行圆心集合的**超集**，不会漏掉合法 center。

实现：

- 对每个 solid convex piece 与八边形做 Minkowski 顶点和；
- 取 convex hull；
- 用 safe free_space 重新减出 center-free cells。

若 erosion 失败、为空或没有有效缩减，直接回退全局支持线。

### 3. 局部支持线筛选

设：

```text
center_radius = max distance from c_local to any moving point
```

任何真实接触点 f 必须满足：

```text
||f - c_world|| <= center_radius
```

因此：

- wall 线永远保留；
- kind unknown / 无 feature 的线永远保留；
- obstacle_fixed / wall 使用 feature_a/feature_b；
- obstacle_rotating 使用其 solid source vertex；
- 只有 source feature 的 bbox 与某个 eroded free cell bbox 相交，才保留该支持线。

这不是采样；被剔除的线可证明不可能参与任何合法摆放。

### 4. rotating line source feature 修复

同时修复了一个基础表示 bug：

```text
obstacle_rotating 支持线的源接触特征是 solid vertex line.point
但旧代码把 feature_a/feature_b 留成了 (0,0)
```

现在 rotating line 的 source feature 正确设置为：

```cpp
line.feature_is_segment=false;
line.feature_a=line.feature_b=line.point;
```

否则 expanded feature bbox 和 pair distance range 都会用错点。

### 5. 局部 triple 和局部 pair-event

局部线集同时用于：

- triangle enumeration；
- pair-event critical angle generation；
- GPU compact root 输入。

原因：任何合法姿态的接触线都必须在这个局部线集中，因此两条接触线/三条接触线的事件也都在局部排列中。

exact_verify 仍使用**全部 solids 和完整 room**，没有因为局部化而缩小真实轮廓验证范围。

## 各 arrangement

| arrangement | 全局线 | 局部线 | 候选三角 | 检查角 | 耗时 |
|---:|---:|---:|---:|---:|---:|
| 1 | 6,640 | 852 | 1,888,513 | 27,642 | 0.594 s |
| 2 | 6,608 | 840 | 1,833,632 | 61,683 | 0.655 s |
| 3 | 6,576 | 1,080 | 3,651,195 | 124,830 | 0.923 s |

eroded free cells：

```text
79 / 79 / 91
```

moving inscribed radius：

```text
34.799993 mm
```

## 正确性证据

1. **内接圆包含性**
   - 内接圆位于 moving convex piece 内；
   - 旋转不改变圆/点的包含关系。

2. **erosion 保守性**
   - 使用内接八边形膨胀 obstacle；
   - 得到的 center-free 区域是真实可行 center 区域的超集。

3. **局部线覆盖**
   - 任意接触点距离内接圆圆心的距离不超过 center_radius；
   - 因此 source feature bbox 必然与某个 eroded free cell bbox 相交，线必定被保留。

4. **回退路径**
   - erosion 失败、为空、局部线太少或没有缩减时回退全局支持线；
   - 不把无法证明的局部分组用于剪枝。

5. **测试**
   - 新增 cavity localization fixture：小孔 frame 中只保留孔附近可达 feature，剔除远处 feature，wall 线保留；
   - pair q-box active-root fixture 通过（2,115 个真实活跃三线共点）；
   - 完整真实难例 `excluded`；
   - 1 s 预算 smoke 返回 `unresolved`，正常退出；
   - `build.ps1 -Fast` 成功；
   - `cavity-packer.exe --selftest`：28/28 通过；
   - 自定义回归 4 项全部通过。

预算 smoke：

- `runs/seti-nofit-inscribed-local-budget-smoke-20261129-222234/result.json`

## 当前耗时结构

本轮 wall 约 2.32 s：

| 项目 | 约耗时 |
|---|---:|
| 候选枚举等待 | 173 ms |
| exact_verify | 430 ms |
| root_parse | 91 ms |
| GPU readback | 173 ms |
| GPU kernel | 122 ms |
| GPU submit | 15 ms |
| pipeline / synchronization | 约 200–250 ms |

现在继续优化全局 triple/GPU 已经没有意义；主要成本转移到：

1. exact_verify；
2. pair graph / 局部候选构建；
3. 线程/流水线同步和小批次固定开销。

## 下一步建议

1. 对局部化后的 800–1000 条线继续做更强的局部 pair/triple 过滤；
2. 减少 arrangement 启动和线程创建固定开销；
3. 在更多真实前缀布局上跑 cavity localization 回归，确认不同 z 投影和多个 cavity 的情况；
4. 如果出现多个 eroded components，可以按 component 分开求候选线集，再取并集或分别证明。

本轮没有启动 8 小时长跑。

## 复跑确认

同一输入/checkpoint 再跑一次完整门禁：

```text
outcome = excluded
wall_ms = 2,246.8
triples_submitted_to_gpu = 7,373,340
gpu_root_records_returned = 225,625
angles_checked_against_polygon = 124,830
```

结果目录：

- `runs/seti-nofit-inscribed-local-repeat-20261129-222418/result.json`

## 覆盖验证补充

### 1. 同一 checkpoint 的 4 个 captured samples

全部 4 个 samples 均返回 `excluded`：

| case | outcome | wall_ms | 局部支持线 |
|---:|---|---:|---:|
| 1 | excluded | 2610.3 | 852 / 840 / 1080 |
| 2 | excluded | 2280.9 | 852 / 840 / 1080 |
| 3 | excluded | 2379.5 | 852 / 840 / 1080 |
| 4 | excluded | 2472.7 | 852 / 840 / 1080 |

结果目录：

- `runs/seti-nofit-inscribed-local-4samples-20261129-224021/result.json`

### 2. Positive / negative cavity fixture（实际走 gate_device 局部化路径）

新增 GPU fixture：

- frame 10×10，中心 6×6 孔；
- 6×6 plug：期望 `possible`；
- 6.1×6 plug：期望 `excluded`。

fixture 通过，没有因局部线筛选漏掉 positive placement。

运行目录：

- `runs/seti-nofit-inscribed-fixture-full-20261129-224407/result.json`

### 3. 短预算取消

500 ms 预算 smoke：

```text
outcome = unresolved
wall_ms = 561.9
```

结果目录：

- `runs/seti-nofit-inscribed-budget-final-20261129-224531/result.json`

### 4. 最终 clean run

另一次完整 clean run：

```text
outcome = excluded
wall_ms = 3383.6
triples = 7,373,340
root records = 225,625
angles checked = 124,830
```

结果目录：

- `runs/seti-nofit-inscribed-final-clean-20261129-224517/result.json`

单轮 wall 在 2.25–3.38 s 间受机器状态波动，但所有验证运行的候选、root、角集合和 outcome 完全一致。

### 5. 16-bit root record 限制

用另一个不同 checkpoint 探测时发现某些 part 会生成 163,746 条支持线，超过 16-bit compact record 的 65,535 上限。现在遇到该情况会安全返回 `unresolved`，不再抛出异常或丢失分支。当前目标难例局部化后只有 840–1,080 条线，不受影响。
