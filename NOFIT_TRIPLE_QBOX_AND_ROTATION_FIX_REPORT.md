# SETI pair q-box 预过滤与 rotating line offset 修正报告

日期：2026-11-29

## 结论

本轮继续优化 triangle enumeration，并发现/修复了一个影响保守性的现有 bug。

最终完整真实难例：

```text
outcome = excluded
arrangements = 3
triples_submitted_to_gpu = 792,034,855
gpu_root_records_returned = 7,539,637
angles_checked_against_polygon = 4,248,770
wall_ms = 59,991.9 ms
```

结果目录：

- `runs/seti-nofit-qbox-clean-full-20261129-215511/result.json`
- `runs/seti-nofit-qbox-clean-full-20261129-215511/debug.log`

## 重要：修复 rotating line offset 区间符号 bug

`line_angle_bounds()` 原先把 rotating 和 fixed line 都用了：

```cpp
const double b=-x*py+y*px;
```

但 rotating line 的 offset 应为：

```text
dot(R(theta)*n, p) = a*cos(theta) + b*sin(theta)
b = x*py - y*px
```

fixed line 才是：

```text
b = -x*py + y*px
```

已修正为：

```cpp
const double b=line.rotating ? x*py-y*px : -x*py+y*px;
```

这个 bug 会让 `pair_translation_may_fit()` 对部分 rotating-line pair 产生错误区间，可能过度剪枝。此前包含该 bug 的 49–54 s 结果不能作为严格正确基线。

## 本轮新增：pair q-box 预计算

pair graph 阶段为每条可行 pair 预计算一个保守 translation q 包围盒：

- 覆盖该 pair 所有共同有效角域；
- 使用现有 cos/sin/interval 保守区间；
- 若 pair 可能接近平行，q-box 置为无界，绝不强行剪枝。

triple enumeration 时，三条边 (u,v)、(u,k)、(v,k) 的 q 盒必须共同相交；否则不存在同一 q 同时满足三条 support line 方程，可以安全拒绝。

## q-box 正确性 fixture

新增随机线组 fixture：

- 随机 fixed/rotating 支持线和角域；
- 对 triple 方程实际求根；
- 只考察根同时落在三条线有效角域内的情况；
- 用 `triple_root_translation` 计算真实 q；
- 校验 q 必须落在三个 pair q-box 中。

结果：

```text
PASS: pair q-box contains active concurrent triple roots（2115 roots）
```

早期未修正 rotating offset 时，这个 fixture 立即发现过滤器误删真实三线共点；修正后通过。

## 最终实测

| 指标 | 本结果 |
|---|---:|
| wall_ms | 59,991.9 |
| candidate triples | 792,034,855 |
| GPU root records | 7,539,637 |
| angles checked | 4,248,770 |
| exact_verify_ms | 14,180.6 |
| root_parse_ms | 2,385.3 |
| gpu_readback_ms | 7,747.6 |
| gpu_kernel_ms | 7,541.8 |
| enumeration_wait_ms | 35,451.5 |
| pair_edges_after_graph | 7,299,860 |
| outcome | excluded |

候选数相比修正前的 659M 增加，是因为修复后 pair graph 更保守，重新纳入了一些之前被错误区间剪掉的 pair 边。

候选枚举吞吐：

```text
本轮: 792,034,855 / 35.45 s ≈ 22.3M triples/s
旧正确性可疑路径: 659,715,085 / 31.46 s ≈ 21.0M triples/s
```

即枚举吞吐有小幅提升，但保守修复增加了总候选数。

## 12 s 预算 smoke

```text
outcome = unresolved
wall_ms = 12,117.9
```

结果目录：

- `runs/seti-nofit-qbox-budget-smoke-20261129-215353/result.json`

没有死锁，预算中止仍保留 unresolved 语义。

## 正确性验证

- 完整真实难例 `outcome = excluded`；
- q-box 随机 active-root fixture 通过；
- `build.ps1 -Fast` 成功；
- `cavity-packer.exe --selftest`：28/28 通过，failures=0；
- 自定义回归 4 项全部通过；
- 未改真实轮廓验证、相切/近退化处理或 exact prune。

## 剩余瓶颈

1. 候选枚举约 35.5 s，仍为最大项；
2. 候选数 792,034,855，数量仍很大；
3. exact_verify 约 14.2 s；
4. root_parse 约 2.4 s；
5. GPU 阶段大部分已隐藏在枚举和 CPU 工作之后。

下一步建议：

- 对 q-box 按角域子区间拆分，做更精确的“同角域 q-box 相交”检查；
- 或继续优化 triangle enumeration 的角域三交/occupancy 过滤；
- 不再使用旧的 49–54 s 数字作为正确基线。

本轮没有启动 8 小时长跑。

## 空腔局部 exact enumeration 诊断（未启用）

按“局部空腔”方向额外统计了 `free_space_projection` 的连通分量和每个分量需要的候选支持线数量。

诊断结果：

```text
free_cells = 812
components = 63
mean local support lines per component = 1,873.0
max local support lines = 6,640
max component cells = 683
```

解释：

- 有一个巨大的 free-space component 覆盖 683/812 个 cell；
- 它几乎需要全部 6,640 条支持线；
- 其他小分量虽然更局部，但不能代表当前难例的有效自由空间主体。

因此在这个真实难例上，直接“按 free-space component 跑局部 exact triple enumeration”不会把问题从 6.6–7.9 亿候选降到有意义的规模，尚未启用。

### 这对算法方向的含义

当前 free-space 投影是**点自由空间**，没有考虑 moving part 的实际半径/内接形状。按它做连通分量无法把“大房间但窄通道”自然切开。

真正可用的局部化需要：

1. 用 moving part 的内接圆/内接形状对 free space 做保守 shrink；
2. 在 shrink 后的分量上按局部 solid BVH 取支持线；
3. 或者由调用方直接传入当前感兴趣的具体 cavity ROI；
4. 对 `possible` 场景增加构造性 witness 搜索，避免先跑完整 exact arrangement。

在未实现上述 shrink/ROI 之前，不建议把当前 component 直接接入 exact 证明，避免出现“局部集合不完整”或做了大量小分量却没有覆盖主自由区域的情况。
