# SETI no-fit debug 门禁优化第二轮

日期：2026-11-29

## 结果

在保留 exact prune 的前提下继续优化，完整 layout 从第一轮优化的：

```text
320.63 s
```

降到：

```text
283.95 s
```

同一个难例、同一检查点、同一台 RTX 4080 SUPER、同样 24 线程测试路径，最终结论仍是：

```text
outcome = excluded
arrangements = 3
triples_submitted_to_gpu = 659,715,085
angles_checked_against_polygon = 3,892,592
```

结果目录：

- `runs/seti-nofit-opt2-full-20261129-135643/result.json`
- `runs/seti-nofit-opt2-full-20261129-135643/debug.log`

## 三个 arrangement

| arrangement | 支持线 | 三角候选 | 耗时 | 结果 |
|---:|---:|---:|---:|---|
| 1 | 6,640 | 216,057,342 | 87.04 s | excluded |
| 2 | 6,608 | 222,075,742 | 98.64 s | excluded |
| 3 | 6,576 | 221,582,001 | 97.39 s | excluded |
| 合计 | — | 659,715,085 | **283.95 s** | **excluded** |

## 本轮改动

### 1. GPU 侧代表点自由空间预过滤

在 GPU 求根 shader 中直接计算每个根的平移 `q` 和移动件内部代表点：

```text
center_world = q + R(theta) * center_local
```

并用 0.5 mm 自由空间占用位图做保守检查：

- 自由空间单元包围盒映射到 GPU 位图；
- 位图向四周额外膨胀一格，避免浮点边界误删；
- 如果代表点落在不可能自由的格子，GPU 不返回该根；
- 数值不确定的根继续完整回传 CPU。

效果：

- CPU 侧 `roots_rejected_by_center_free_space` 从 **519,051,000** 降到 **84,073,752**；
- GPU 内核时间从约 9.66 s 增加到 15.98 s；
- 但 CPU 根处理减少，最终完整 layout 仍有约 11.4% 的端到端提升。

### 2. 精确阶段耗时拆分

新增：

```text
root_parse_ms
exact_verify_ms
```

最终三个 arrangement 合计：

```text
root_parse_ms   = 30.25 s
exact_verify_ms = 111.82 s
gpu_kernel_ms   = 15.98 s
```

说明现在最大的单相开销是**真实轮廓验证**，不是 GPU 求根。

### 3. at_angle Minkowski 包围盒 broad-phase

`at_angle` 在计算每个 solid 的 Minkowski 禁区前，先用：

- solid 包围盒；
- 旋转后 moving piece 包围盒；
- 当前平移 domain 包围盒；

检查 Minkowski 包围盒是否可能相交。不相交时直接跳过该 solid。

这层是严格保守的，不会漏掉碰撞。但本轮统计：

```text
minkowski_bbox_skips = 373
```

在实际数据上只跳过了 373 次 solid 计算，收益很小。它目前主要是正确的兜底优化，真正精确阶段的大头仍需要用更细的空间层次结构。

## 当前完整时间构成

三个 arrangement 总耗时约 284 s：

| 项目 | 约耗时 | 占比 |
|---|---:|---:|
| 候选构建/三角枚举 | 约 80 s | 28% |
| root 解包和根过滤 | 30.25 s | 11% |
| 精确轮廓验证 | 111.82 s | 39% |
| GPU 内核 | 15.98 s | 6% |
| 上传、读回、批处理和其他 | 约 46 s | 16% |

所以下一轮不能再只盯着 GPU 求根，必须同时处理：

1. 2.2 亿/arrangement 的候选三角；
2. 112 秒精确轮廓验证；
3. 约 80 秒候选构建。

## 验证

- 完整 layout 仍得到 `excluded`；
- 自由空间 GPU 位图和 CPU 点索引 fixture 通过；
- 凹轮廓、孔洞、斜放、相切、分裂空腔回归通过；
- `.\build.ps1 -Fast` 成功；
- `cavity-packer.exe --selftest` 28/28 通过。

## 下一轮重点

1. **按自由空间单元局部枚举候选**
   - 这是把 6.6 亿候选三角降一个数量级的核心。
2. **优化精确轮廓验证**
   - 现有 Minkowski bbox broad-phase 太粗，只跳过 373 次；
   - 需要 solid-level BVH / 按角度缓存几何 / 跳过不可能相交的 solid。
3. **候选构建流式化**
   - 目前每个 arrangement 先完整构造 2.2 亿候选，再做 GPU；
   - 改成构造一批、处理一批，可省掉约 80 秒串行空档的一部分。
4. **跨 arrangement 复用候选图**
   - 三个 arrangement 支持线数量非常接近；
   - 复用共同配对边/扩展框可以进一步降低候选构建时间。
