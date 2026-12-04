# SETI compact readback group 4→7 A/B 报告

日期：2026-11-29

## 结论

本轮完成第二项：compact root 输出 readback group 从 4 扩到 6/7 的 A/B，并把默认值定为 **7**。

完整真实难例仍为：

```text
outcome = excluded
arrangements = 3
triples_submitted_to_gpu = 659,715,085
gpu_root_records_returned = 10,527,853
angles_checked_against_polygon = 4,829,393
wall_ms = 91,519.9 ms
gpu_readback_ms = 7,435.0 ms
gpu_kernel_ms = 7,097.4 ms
gpu_submit_ms = 708.6 ms
```

结果目录：

- `runs/seti-nofit-readback-g7-default-full-20261129-201801/result.json`
- `runs/seti-nofit-readback-g7-default-full-20261129-201801/debug.log`

## A/B 结果

同一输入、同一 checkpoint、同一机器、同一门禁命令：

| readback group | wall_ms | readback_ms | kernel_ms | submit_ms | exact_verify_ms | root_parse_ms |
|---:|---:|---:|---:|---:|---:|---:|
| 4（上一轮基线） | 102,366.6 | 8,774.1 | 8,335.0 | 736.5 | 20,692.1 | 5,755.2 |
| 6 | 102,482.9 | 7,829.9 | 7,474.9 | 712.2 | 18,346.9 | 5,208.6 |
| 7（首次） | 92,129.2 | 7,599.1 | 7,259.9 | 716.6 | 17,529.2 | 5,263.1 |
| 7（默认复验） | **91,519.9** | **7,435.0** | 7,097.4 | 708.6 | 17,753.8 | 5,299.9 |

直接受本改动影响的指标是 `gpu_readback_ms`：

```text
group 4: 8,774.1 ms
group 7: 7,435.0 ms
降低约 15.3%
```

完整 wall 从 102.37 s 降到 91.52 s，但单轮 wall 也受候选构建、GPU 调度和 CPU 状态波动影响；因此不把 wall 全部归因于 readback group，只把它作为最终端到端验收指标。

两次 group 7 完整门禁分别为 92.13 s 和 91.52 s，结果稳定在 91–92 s 区间。

## 实现

### 1. 环境变量 A/B 开关

门禁代码增加：

```text
NOFIT_READBACK_GROUP=1..7
```

未设置时默认：

```text
compact readback group = 7
```

非法值会忽略并回退默认值。

### 2. 为什么最大只能到 7

当前每个 dispatch：

```text
16,384 jobs
32 lanes/job
64 threads/group
```

每个 dispatch 使用：

```text
16,384 * 32 / 64 = 8,192 个 thread groups
```

D3D11 Dispatch X 维度上限是 65,535：

```text
7 * 8,192 = 57,344 < 65,535
8 * 8,192 = 65,536 > 65,535
```

因此合并上限安全地设为 7，8 不合法。

### 3. 资源容量

group 7 每次最多合并：

```text
7 * 16,384 * 32 = 3,670,016 triples
```

compact output 仍按最多 8 条 root records/triple 预留：

```text
3,670,016 * 8 * 24 = 704,643,072 bytes ≈ 672 MiB
```

output + staging 约 1.4 GiB。RTX 4080 SUPER 16 GB 上实测可用；后续若 compact record 从 24 B 压到 16 B，该容量可进一步下降。

## 正确性

候选数、GPU root records、实际轮廓检查角数均与上一轮完全一致：

```text
triples: 659,715,085
root records: 10,527,853
angles checked: 4,829,393
```

说明扩大 readback group 没有改变候选集合、根记录或临界角验证集合。

验证结果：

- `outcome = excluded`；
- 自定义回归 4 项全部通过；
- `cavity-packer.exe --selftest`：28/28 通过，failures=0；
- compact gate 编译成功；
- 没有改 shader 语义、Minkowski 判定、真实轮廓验证或 exact prune。

## 当前剩余瓶颈

本轮 group 7 完整门禁约 91.5 s。剩余较大项：

1. 候选三角仍为 **659,715,085**；
2. 本轮候选构建约 35.5 s（三个 arrangement 合计，单轮有波动）；
3. exact_verify 约 17.8 s；
4. GPU kernel/readback 约 14.5 s；
5. root_parse 约 5.3 s。

下一阶段最值得做的是：

- 候选生成 / GPU / CPU 验证双缓冲流水线；
- compact root record 24 B → 16 B；
- triple 级保守候选筛选。

本轮没有启动 8 小时长跑。
