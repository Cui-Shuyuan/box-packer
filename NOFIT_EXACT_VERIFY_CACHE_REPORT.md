# SETI exact_verify 常量优化与 cell bounds 缓存报告

日期：2026-11-29

## 结论

本轮只做既定的第一项：**exact_verify 常量级预计算、cell bounds 缓存和并行调度优化**。没有改变任何几何排除条件，没有删除 exact prune，也没有用采样替代临界角证明。

完整真实难例仍是：

```text
outcome = excluded
arrangements = 3
triples_submitted_to_gpu = 659,715,085
gpu_root_records_returned = 10,527,853
angles_checked_against_polygon = 4,829,393
wall_ms = 102,366.6 ms
exact_verify_ms = 20,692.1 ms
```

结果目录：

- `runs/seti-nofit-exact-final-full-20261129-200458/result.json`
- `runs/seti-nofit-exact-final-full-20261129-200458/debug.log`

## 前后对比

与上一轮最终版使用同一输入、同一 checkpoint、同一机器、同一门禁命令：

| 指标 | 上一轮 | 本轮 | 变化 |
|---|---:|---:|---:|
| wall_ms | 103,546.4 | **102,366.6** | **-1.1%** |
| exact_verify_ms | 22,236.9 | **20,692.1** | **-6.9%** |
| root_parse_ms | 7,021.9 | **5,755.2** | **-18.0%** |
| angles checked | 4,829,393 | 4,829,393 | 不变 |
| triples | 659,715,085 | 659,715,085 | 不变 |
| GPU root records | 10,527,853 | 10,527,853 | 不变 |
| outcome | excluded | excluded | 不变 |

`gpu_kernel_ms` 和 `gpu_readback_ms` 的单轮波动很大，因此不以 GPU kernel 时间作为加速比结论；本轮主要可归因收益在 `exact_verify_ms` 和 root parse 阶段。

## 改动内容

### 1. 预计算 solid 边法向与 support

新增：

```text
EdgeSupport
ExactSolidGeometry
PreparedExactGeometry
```

每个 arrangement 开始时对每个 solid 的凸边界预计算：

- 外法向；
- 该法向下的 support 值；
- 全局唯一 solid 法向索引。

后续 `at_angle` 不再每次对每个 solid 重新执行 `normals(solid)` 和 `support(solid,n)`。

只对坐标完全相同的重复法向去重；近邻但不同的法向永不合并。

### 2. 预计算 reflected moving piece 的边 support

每个 moving piece 在某个角度反射后：

- 法向和自身 support 只计算一次；
- 后续所有 solid 复用这份 moving 数据；
- 不再每个 solid 重新构造 reflected normals/support。

Minkowski 平面仍然由同样的两组支持平面组成：

```text
solid 法向:  support_solid(n) + support_reflected(n) - guard
moving 法向: support_reflected(n) + support_solid(n) - guard
```

因此几何结果与原 `minkowski()` 等价。

### 3. 复用 Minkowski plane 临时向量

`at_angle_local_cells` 中复用同一个 `vector<Plane>`，避免每 solid 分配新平面数组。

### 4. cell bounds 每 solid 只计算一次

旧逻辑在 solid-cell 循环中反复调用 `bounds_of(cell)`：

- 先判断是否有任意 cell 与 solid Minkowski bbox 相交；
- 再进入第二次 cell 循环执行裁剪。

本轮每个 solid 前一次性计算：

```text
domain_bounds[cell_index] = bounds_of(domain[cell])
```

两次判断和实际裁剪都复用缓存，不再重复做 polygon bounds 扫描。

### 5. exact verification 动态调度

把固定 `i += thread_count` 的静态分片改为原子 work queue：

- 每个 worker 动态取下一个角度；
- 线程数按当前 pending 角度数自适应；
- 保留 `possible_found` 早停；
- 预算耗尽后对应角度仍记为 `unresolved`，不会伪装成 excluded。

真实难例中角度成本不完全均匀，动态调度使长尾更小。

## 评估但已移除的改动

试过在 `at_angle` 前增加代表点自由空间占用前缀和过滤。

结论：

- GPU compact root 阶段已经对代表点和外轮廓点做过自由空间预过滤；
- CPU 再加一层基本重复，实测没有降低 exact 检查；
- 会引入额外网格构建/查询开销。

因此该过滤器已从最终代码移除，避免无收益复杂度。

## 正确性验证

- `build.ps1 -Fast` 成功；
- `cavity-packer.exe --selftest`：28/28 通过，failures=0；
- 自定义回归 4 项全部通过：
  - fast pair-event generator covers exhaustive pair equations；
  - concave, diagonal, tangent, split-cavity and hole fixtures；
  - boundary-feature filtering agrees with unfiltered fixtures；
  - cell-local at_angle agrees with full-solid path（352 个 fixture/angle 对照）；
- 完整真实难例仍为 `excluded`；
- 候选数、GPU root records、angles checked 均与上一轮一致，说明没有通过减少真实轮廓检查或丢弃临界角获得速度；
- 所有无法在预算内完成的路径仍返回 `unresolved`。

## 当前瓶颈

本轮完整 wall 约 102.4 s，剩余主要成本：

1. 候选构建/三角枚举：本轮约 38.1 s（单轮受机器状态影响有波动）；
2. GPU kernel + readback：本轮约 17.1 s；
3. exact_verify：20.7 s；
4. root_parse：5.8 s；
5. 候选数仍是 **659,715,085**，没有下降。

精确阶段本轮已获得约 7% 的单阶段改善，但进一步只做常量级优化收益会递减。

## 下一步建议

1. 做候选生成和 GPU/CPU 验证的双缓冲流水线，隐藏串行空档；
2. 把 compact root record 从 24 字节压到 16 字节；
3. 再研究 triple 级保守必要条件，目标直接降低 6.6 亿候选；
4. 不继续投入粗粒度 free-space 单元候选分组，当前 moving radius 下局部线集合太大。

本轮没有启动 8 小时长跑。
