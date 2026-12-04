# SETI exact no-fit cell-local BVH 与 compact 批回读优化报告

日期：2026-11-29

## 结论

在继续保留 exact prune、临界角证明和真实轮廓验证的前提下，本轮完成了：

1. **solid AABB 空间索引 + cell-local 精确裁剪**，`exact_verify` 从约 127.1 s 降到 22.2 s；
2. **compact GPU 4 批统一 readback**，减少每批 counter/output Map 和同步次数；
3. **事件合并改为仅合并逐位相同的角**，避免更大的 GPU 批分组改变临界角集合；
4. **候选三角分块存储并直接流式供批**，消除 6.6 亿候选的最终大数组拷贝。

完整真实难例结果仍然正确：

```text
outcome = excluded
arrangements = 3
triples_submitted_to_gpu = 659,715,085
gpu_root_records_returned = 10,527,853
wall_ms = 103,546.4 ms
```

结果目录：

- `runs/seti-nofit-final-round4-full-20261129-160824/result.json`
- `runs/seti-nofit-final-round4-full-20261129-160824/debug.log`

## 基线与本轮对比

同一输入、同一 checkpoint、同一机器、同样 `--nofit-layout-gate ... 0 debug 1`：

| 指标 | 基线 compact final | 本轮 |
|---|---:|---:|
| wall_ms | 274,805.6 | **103,546.4** |
| outcome | excluded | **excluded** |
| arrangement 数 | 3 | **3** |
| candidate triples | 659,715,085 | 659,715,085 |
| GPU root records | 10,527,853 | 10,527,853 |
| angles checked | 4,497,045 | **4,829,393** |
| root_parse_ms | 17,942.7 | **7,021.9** |
| exact_verify_ms | 127,090.7 | **22,236.9** |
| gpu_submit_ms | 1,602.1 | 817.0 |
| gpu_kernel_ms | 16,457.2 | 19,257.9 |
| gpu_readback_ms | 17,961.3 | 20,907.0 |
| free-space local grouping diagnostic | — | 未启用 |

完整 wall 时间约提升 **2.65x**。

`gpu_kernel_ms` 和 `gpu_readback_ms` 是批内实测值，受 GPU 并发状态和驱动调度影响，不能直接当作加速比；本报告的结论以完整 `wall_ms` 和最终真实轮廓检查为准。

## 三个 arrangement

| arrangement | 支持线 | 候选三角 | 本轮耗时 |
|---:|---:|---:|---:|
| 1 | 6,640 | 216,057,342 | 32.53 s |
| 2 | 6,608 | 222,075,742 | 34.95 s |
| 3 | 6,576 | 221,582,001 | 35.50 s |
| 合计 | — | **659,715,085** | **103.55 s** |

基线三个 arrangement 分别为 78.08 s / 94.48 s / 101.32 s。

## 改动细节

### 1. solid AABB 索引和 cell-local exact 裁剪

新增 `SolidBoxIndex`：

- 对每个 z 投影的 solid 建立 AABB 层次索引；
- 按 solid bbox 面积做保守优先级排序，先处理更大障碍通常能更早切碎 q 域；
- 每个 solid 执行前，只对当前 domain 中与该 solid 的 Minkowski bbox 可能相交的 cell 调用原 `subtract`；
- 不相交的 cell 原样保留，不丢弃；
- `subtract` 仍使用原来的凸多边形/半平面精确布尔差，没有改为采样、步进或近似碰撞。

正确性边界：

- bbox 相交测试带正向容差，保证候选 solid 不会因浮点误判被跳过；
- `subtract` 单元数溢出、预算中止、无法完成时都返回 `unresolved`；
- 不把“没检查的 cell”当作排除；
- 相切、近平行、重根和真实轮廓检查路径保持不变。

### 2. 事件合并只保留逐位相同角

此前 `merge_coincident_events()` 用 `1e-12` 近似合并。GPU readback 分组变大后，同一批内会有更多近邻角被合并，导致实际检查的临界角数量随批大小变化，证明集合收缩。

本轮改为：

```text
只合并 remainder 规范化后逐位相同的角
```

因此：

- 临界角集合不再受 GPU 批分组影响；
- 本轮真实难例检查了 **4,829,393** 个角，比基线的 4,497,045 更多；
- 这是更保守而不是更激进的裁剪。

### 3. compact 4 批统一 readback

GPU 端仍使用同一 compact shader 和同一 24 字节 root record。CPU 侧把最多 4 个 16,384-job 批：

- 拼接 `k_indices`；
- 重定位每个 job 的 index offset；
- 在一次 dispatch/readback 中统一提交；
- 只读一次 counter，再按实际 used records 读 output。

这保持了 shader 的 root 语义不变，同时显著减少每批 counter/output staging `Map` 和 CPU/GPU 同步次数。

### 4. 候选三角分块流式存储

原来每个 arrangement 会先构造 2.16–2.22 亿个 `CandidateTriple`，并在多个 worker 的 `vector` 中反复扩容，最后再一次性复制到全量 `candidates` 数组。本轮改为：

- 每个 worker 使用固定大小 chunk 追加候选；
- chunk 直接 move 到 `TripleBatches`；
- `next()` 直接跨 chunk 生成 GPU 批；
- 不再构造全量候选大数组，也不做最终 flatten 拷贝。

候选枚举条件和候选数量没有改变。

### 5. 自由空间局部候选分组诊断：未启用

尝试评估“按自由空间单元局部枚举候选”的收益：

```text
free_cells = 812
mean_local_lines = 1248.2
max_local_lines = 2696
local triple upper bound = 396,282,246,888
```

由于 moving spatial radius 约 58.04 mm，每个 free cell 的扩展源特征包围盒几乎覆盖大量支持线，局部线集合仍然很大，因此该分组上界远大于现有候选数，不能作为有效剪枝。本轮没有启用它，避免做无收益的结构改动。

## 正确性验证

- `build.ps1 -Fast` 成功；
- `cavity-packer.exe --selftest`：28/28 通过，failures=0；
- 自定义回归通过：
  - fast pair-event generator covers exhaustive pair equations；
  - concave, diagonal, tangent, split-cavity and hole fixtures；
  - boundary-feature filtering agrees with unfiltered fixtures；
  - cell-local at_angle agrees with full-solid path（新增，352 个 fixture/angle 对照）；
- 完整真实难例仍为 `excluded`；
- 候选总数、GPU root records 与基线一致；
- 实际轮廓检查角数更多（4,829,393 vs 4,497,045），说明没有靠减少检查数获得加速。

## 仍然存在的瓶颈

当前完整 wall 约 103.5 s，主要剩余项：

1. **候选三角仍为 6.597 亿**
   - 三个 arrangement 的候选数没有下降；
   - 候选构建约 25.7 s，GPU kernel + readback 约 40 s；
   - 自由空间单元局部线分组已验证收益不足。

2. **GPU kernel/readback 仍是主要单项**
   - 真实 6.6 亿候选使 GPU 仍需要大量工作；
   - 4 批统一 readback 已把 CPU 同步次数压下去，但候选量本身未变。

3. **exact_verify 约 22.2 s**
   - 已经从 127 s 降到目标以下；
   - 后续若继续优化，应优先减少候选数，而不是继续细化 solid BVH。

4. **root_parse 约 7.0 s**
   - 其中约 8,537,150 个数值不确定 triple 仍需 CPU 重算方程；
   - 后续可考虑减少 GPU 不确定性，但必须保留 CPU fallback。

## 下一步建议

1. 不再尝试粗粒度 free-cell 线分组，因为当前 moving radius 下局部线集合过大。
2. 研究更强的 triple 级保守必要条件，例如：
   - 三线共同角域上的保守 q 区间交集；
   - 三线方程是否存在实根的 CPU/GPU 低成本前置筛选；
   - 支持线几何重复组的等价压缩。
3. 若要大幅降低 GPU 时间，目标应是直接将 6.6 亿候选减少 2–5 倍，而不是仅改变批调度。
4. 任何新 filter 都必须保留无法证明事件的原路径，并在小回归、cell-local 全路径对照和同一真实难例完整门禁上同时通过。

本轮没有启动 8 小时长跑。
