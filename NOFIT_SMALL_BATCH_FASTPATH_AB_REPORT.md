# SETI 小批量 fast path A/B 报告

日期：2026-11-29

## 结论

实现了“小批量跳过 producer/consumer 流水线”的可选 fast path，但 A/B 实测**更慢**，所以默认不启用。

原因：

- 当前局部化后每个 arrangement 候选约 1.8–3.7M triples，确实能放进一个 readback group；
- 但现有 pipeline 会在这约 0.2 s 的枚举阶段同时让 GPU 生产/回读；
- fast path 必须等枚举结束后再同步 GPU，丢掉了这部分重叠；
- 去掉 queue 的收益小于丢失 overlap 的成本。

默认配置仍使用原 overlapped pipeline。

## A/B 结果

同一输入/checkpoint，各跑 2 次：

| 模式 | run | wall_ms | exact_verify_ms | enumeration_wait_ms | pipeline_wait_ms |
|---|---:|---:|---:|---:|---:|
| fast path | 1 | 2,354.5 | 303.0 | 222.0 | 0 |
| legacy pipeline | 1 | **2,259.0** | 271.8 | 213.3 | 187.0 |
| fast path | 2 | 3,117.1 | 618.5 | 470.0 | 0 |
| legacy pipeline | 2 | **2,478.3** | 287.1 | 189.1 | 202.2 |

A/B 运行目录：

- fast 1: `runs/seti-nofit-fastpath-ab-20261129-225610-fast`
- pipeline 1: `runs/seti-nofit-fastpath-ab-20261129-225620-legacy`
- fast 2: `runs/seti-nofit-fastpath-ab-20261129-225629-fast`
- pipeline 2: `runs/seti-nofit-fastpath-ab-20261129-225640-legacy`

## 实现

新增可选 fast path：

- 条件：`localization.used && lines <= 2000`，或通过环境变量显式允许；
- 不再启动 GPU producer / result queue / consumer condition variable；
- 等枚举完成后同步调用 compact GPU；
- 使用与 pipeline 完全相同的 batch 处理、root parse、exact_verify 和 pair-event 逻辑。

环境变量：

```text
NOFIT_ENABLE_SMALL_BATCH_FAST_PATH=1
```

默认未设置，因此仍走 pipeline。

## 最终默认配置复验

```text
outcome = excluded
wall_ms = 2,159.7
exact_verify_ms = 285.7
root_parse_ms = 101.3
gpu_readback_ms = 163.2
gpu_kernel_ms = 111.6
gpu_submit_ms = 17.8
enumeration_wait_ms = 166.2
pipeline_wait_ms = 195.8
angles_checked_against_polygon = 124,830
small_batch_fast_path = false
```

结果目录：

- `runs/seti-nofit-fastpath-final-default-20261129-225745/result.json`
- `runs/seti-nofit-fastpath-final-default-20261129-225745/debug.log`

## 验证

- 完整门禁 `excluded`；
- 4 个 captured samples 之前已全部 `excluded`；
- positive/negative cavity fixture 通过；
- 500 ms 预算 smoke 返回 `unresolved`；
- `build.ps1 -Fast` 成功；
- `cavity-packer.exe --selftest`：28/28 通过；
- 自定义回归 4 项通过。

## 判断

这个方向本身合理，但在当前数据点上：

```text
枚举约 0.17–0.21 s
GPU kernel + readback 约 0.11–0.16 s
```

两者重叠的收益明显大于 producer/consumer 固定开销。因此：

- 默认保留 overlapped pipeline；
- fast path 仅作为环境变量实验路径；
- 如果未来单个 arrangement 小到枚举 < 几十毫秒，再重新评估阈值。

下一步更值得优化的是：

1. persistent verify worker pool；
2. root parse / merge/seen 的串行开销；
3. 减少 per-arrangement 初始化。
