# SETI no-fit debug 门禁性能优化实测

日期：2026-11-29

## 结论

保留 exact prune，没有回退。通过四个改动把同一 layout 的实测时间从“首 arrangement 22.4 分钟、整 layout 预计 55–60 分钟以上”降到：

```text
完整 layout 三个 arrangement 全部排除
总耗时 320.63 s ≈ 5.34 分钟
最终结果 excluded
```

结果目录：

- `runs/seti-nofit-opt-full-20261129-131238/result.json`

debug 日志：

- `runs/seti-nofit-opt-full-20261129-131238/debug.log`

## 优化内容

### 1. 自由空间点查询改为网格索引

旧实现：

```text
每个点线性扫描最多 812–1094 个自由空间凸单元
```

新实现：

- 建立 `FreeSpacePointIndex`；
- 按自由空间单元包围盒映射到均匀网格；
- 点查询只检查所在网格桶内的少量单元；
- 保留 float 容差和凸多边形精确检查。

这直接消除了 1.68 亿根级别的线性扫描成本。

### 2. 配对/三角候选增加自由空间占用前缀和

新增 `FreeSpaceOccupancy`：

- 把自由空间单元包围盒映射到细网格；
- 建立二维前缀和；
- 查询“某个扩展源特征包围盒交集里是否可能有自由空间”为 O(1)。

用于：

- 配对候选：若两个源特征扩展框的交集不覆盖任何自由空间，直接拒接；
- 三角候选：若三个扩展框的交集不覆盖任何自由空间，直接拒绝。

这个过滤器是严格保守的，只排除可证明不可能同时满足接触和自由空间中心位置的组合。

效果（第一个 arrangement）：

- 可行配对边：1,217,603 -> **1,154,438**
- 三角候选：250,190,547 -> **216,057,342**

### 3. 移动件内部代表点优先过滤

选择最大凸分解块内部的一个质心作为移动件代表点。任何有效摆放都要求该点位于自由空间内。

根过滤顺序改为：

1. 由三条支持线求平移 `q`；
2. 先检查移动件代表点是否在盒内；
3. 再检查代表点是否在自由空间；
4. 只有代表点通过后，才检查外轮廓顶点；
5. 最后才进入 `at_angle` 精确布尔验证。

本次三个 arrangement 共因代表点不在自由空间而提前拒绝：

```text
519,051,000 个根
```

这是最大的单项根过滤收益。

### 4. GPU 批处理后的 CPU 根过滤并行化

旧实现中，每个 GPU 批次回传后，主线程串行处理所有根。

新实现：

- GPU 每批从 1024 jobs 提高到 4096 jobs，即约 131,072 个三角/批；
- 每批根解包、盒检查、自由空间点查询、CPU fallback 和近退化处理分到 24 个线程；
- 每线程使用本地 angle/counter 缓冲，最后合并；
- 精确轮廓验证仍保持独立并行阶段。

效果：

- GPU 内核累计时间约 9.66 s；
- CPU 根处理和轮廓验证成为剩余主要成本；
- 实测根处理吞吐提升到约 200 万三角/秒量级。

## A/B 对比

### 优化前

基线 debug 长跑：

```text
arrangement 1:
  candidates = 250,190,547
  candidate build = 24.1 s
  triple-root/verify stage ≈ 1,308 s
  pair-event ≈ 5.6 s
  total = 1,344,912 ms ≈ 22.42 min
  result = excluded

arrangement 2:
  candidates = 245,538,256
  在 340.7 s 时仍未完成
```

按照已观测吞吐，优化前整 layout 预计至少 55–60 分钟，且可能更多。

### 优化后

同输入、同检查点、同一台 RTX 4080 SUPER、24 线程门禁路径：

| arrangement | 支持线 | 三角候选 | 候选构建 | arrangement 总耗时 | 结果 |
|---:|---:|---:|---:|---:|---|
| 1 | 6,640 | 216,057,342 | 23.85 s | 97.45 s | excluded |
| 2 | 6,608 | 222,075,742 | 28.54 s | 111.07 s | excluded |
| 3 | 6,576 | 221,582,001 | 28.00 s | 111.07 s | excluded |
| **合计** | — | **659,715,085** | 约 80 s | **320.63 s ≈ 5.34 min** | **excluded** |

关键统计：

```text
arrangements_entered = 3
triples_submitted_to_gpu = 659,715,085
angles_checked_against_polygon = 3,916,541
roots_rejected_by_center_free_space = 519,051,000
roots_rejected_outside_free_space = 89,746,269
roots_rejected_outside_room = 97,409,974
numerically_uncertain_triples_recomputed = 8,537,150
gpu_kernel_ms = 9,657.8
free_space_point_index_build_ms = 0.48
```

速度提升：

- 首 arrangement：1,344.9 s -> 97.45 s，约 **13.8x**
- 整 layout：从预计 55–60 分钟以上降到实测 **5.34 分钟**
- 这是完整执行了 6.6 亿个候选三角和 392 万次真实轮廓角度检查后的结果，不是中途超时。

## 正确性检查

已通过：

- `FreeSpacePointIndex` 对随机/网格点与线性自由空间查询逐一对照；
- `verify_gpu_arrangement_fixtures()`；
- 快速 pair-event 生成器对旧穷举线对事件不丢根；
- 孔洞、凹轮廓、斜放、相切、分裂空腔回归；
- 真实边界特征过滤与未过滤路径结果一致；
- `.\build.ps1 -Fast` 成功；
- `cavity-packer.exe --selftest` 28/28 通过。

## 现在还剩什么瓶颈

1. **候选三角仍然多**
   - 三个 arrangement 合计 6.597 亿候选；
   - 每个 arrangement 候选构建 24–28 秒。

2. **CPU 根过滤仍是最大头**
   - GPU 内核只有约 9.66 秒；
   - 其余几百秒主要是根解包、代表点自由空间查询、外轮廓点检查、CPU fallback 和真实轮廓验证。

3. **精确轮廓验证仍有 392 万次**
   - 这一层目前仍是正确性必需的，但对排除证明来说量很大。

## 下一轮建议

1. 保持 exact prune 打开，不退回旧版本。
2. 继续把候选三角降一个数量级：
   - 按自由空间局部单元分组；
   - 每个 arrangement 只枚举与局部空腔相关的支持线；
   - 复用跨 arrangement 的配对图。
3. 把代表点自由空间检查也放到 GPU 或更紧凑的 CPU SIMD 路径，减少根回传后的 CPU 工作。
4. 候选构建与 GPU 求根/根过滤做流水线重叠，进一步压缩 24–28 秒/arrangement 的空档。
5. 用本报告的 5.34 分钟作为新基线，继续跑 4 个难例和短搜索 A/B。不要再用旧的 2 秒门禁判断。
