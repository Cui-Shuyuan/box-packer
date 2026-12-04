# SETI 16-byte compact root record 与多 dispatch 单次 readback 报告

日期：2026-11-29

## 结论

完成第三项：

1. compact root record 从 **24 B 压到 16 B**；
2. compact readback group 从 7 扩到 **14**；
3. 一个 readback group 内部拆成 **2 个合法 dispatch**，共享 counter/UAV，最后只做一次 counter/output readback；
4. 大索引缓冲只上传一次，通过 raw-buffer subrange SRV 切给两个 dispatch，避免复制几十 MB 索引。

最终完整真实难例：

```text
outcome = excluded
arrangements = 3
triples_submitted_to_gpu = 659,715,085
gpu_root_records_returned = 10,527,853
angles_checked_against_polygon = 4,829,393
wall_ms = 86,237.6 ms
```

结果目录：

- `runs/seti-nofit-compact16-multidispatch14c-full-20261129-204517/result.json`
- `runs/seti-nofit-compact16-multidispatch14c-full-20261129-204517/debug.log`

## 与上一轮对比

| 指标 | 上一轮 group7 + 24 B | 本轮 group14 + 16 B |
|---|---:|---:|
| wall_ms | 91,519.9 | **86,237.6** |
| gpu_readback_ms | 7,435.0 | **6,073.1** |
| gpu_submit_ms | 708.6 | 820.5 |
| gpu_kernel_ms | 7,097.4 | 5,909.4 |
| root_parse_ms | 5,299.9 | 5,075.3 |
| exact_verify_ms | 17,753.8 | 16,077.4 |
| angles checked | 4,829,393 | **4,829,393（完全一致）** |
| candidate triples | 659,715,085 | 659,715,085 |
| GPU root records | 10,527,853 | 10,527,853 |
| outcome | excluded | excluded |

`gpu_readback_ms` 降低约 **18.3%**。完整 wall 降低约 **5.8%**，但单轮 CPU/GPU 状态有波动，readback 是本次改动最直接的指标。

## 16-byte record 设计

最终布局：

```text
uint32 ij       = i | (j << 16)
uint32 k_flags  = k | (flags << 16)
double angle    = root angle
```

共 16 bytes。

原因：

- 每个 arrangement 的实体支持线约 6,640 条，远小于 65,536；
- 使用 16-bit line indices 不会丢信息；
- CPU fallback 仍拿到和旧路径完全相同的 `i,j,k`，不依赖额外候选映射；
- gate 增加硬限制：单个 arrangement 超过 65,535 条支持线时直接报错，不会静默截断。

### 尝试过但已拒绝的 candidate_id 方案

先试过另一种 16 B 布局：

```text
flags + candidate_id + double angle
```

GPU 只回传候选编号，CPU 再从 `k_indices` 查回 `i,j,k`。

问题：

- 完整门禁虽然仍返回 `excluded`，但 `angles_checked` 从 4,829,393 降到 4,829,367，少了 26 个临界角；
- root records / uncertain 数量不变，说明不是预算或输出溢出，而是映射/数值路径不可接受；
- 该方案已移除。

最终采用 16-bit packed indices 后，三个 arrangement 的角数恢复为：

```text
1,410,149
3,026,585
4,829,393（累计）
```

与旧路径逐项完全一致。

## 多 dispatch 统一 readback

D3D11 单次 Dispatch 的 X 维度上限是 65,535 个 thread groups。

当前 compact shader：

```text
64 threads/group
32 lanes/job
=> 131,070 jobs 是单次 dispatch 上限
```

一个 readback group 现在默认是：

```text
14 * 16,384 = 229,376 jobs
=> 7,340,032 triples
```

因此内部拆成两个 dispatch：

```text
dispatch 0: 114,688 jobs
dispatch 1: 114,688 jobs
```

### 避免索引复制

如果每个 dispatch 都复制自己的索引切片，会额外复制约 44 MB/切片，实测让 `gpu_submit_ms` 从 0.7 s 涨到 3.4 s。

最终实现：

- 完整 `k_indices` 只上传一次；
- 为每个 dispatch 用 raw-buffer subrange SRV 指向对应索引区间；
- 只复制很小的 job 元数据并重定位 offset；
- 两个 dispatch 共享 compact counter 和 output UAV；
- 最后只做一次 counter + output readback。

实测 `gpu_submit_ms` 回到约 0.82 s。

### 容量

group 14 理论上限：

```text
229,376 jobs * 32 lanes = 7,340,032 triples
7,340,032 * 8 records * 16 B = 939,524,096 B ≈ 896 MiB / buffer
```

output + staging 约 1.8 GiB，RTX 4080 SUPER 上正常。

## 正确性验证

- 完整真实难例 `outcome = excluded`；
- 候选数、GPU root records、实际轮廓检查角数均与旧路径一致；
- 自定义回归 4 项全部通过；
- `cavity-packer.exe --selftest`：28/28 通过，failures=0；
- `build.ps1 -Fast` 成功；
- 没有改 Minkowski、临界角、相切/近退化、真实轮廓验证或 exact prune；
- 预算无法完成时仍返回 `unresolved`。

## 当前完整耗时结构

本轮完整 wall 约 86.2 s：

| 项目 | 约耗时 |
|---|---:|
| 候选构建/三角枚举 | 约 37.1 s |
| exact_verify | 16.1 s |
| GPU kernel | 5.9 s |
| GPU readback | 6.1 s |
| GPU submit | 0.8 s |
| root_parse | 5.1 s |

候选三角数量仍是 **659,715,085**，没有下降。剩余最大结构性机会仍是候选生成与 GPU/CPU 验证的流水线重叠，以及 triple 级保守候选筛选。

本轮没有启动 8 小时长跑。
