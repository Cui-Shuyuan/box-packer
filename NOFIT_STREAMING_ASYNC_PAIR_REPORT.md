# SETI 流式候选枚举与异步 pair-event 生成报告

日期：2026-11-29

## 结论

完成候选生成和 pair-event 的流式/异步重叠优化：

1. triangle enumeration 改为有界流式生产，GPU producer 在枚举尚未结束时就开始消费；
2. `CandidateTriple` 索引从 3×32-bit 压成 3×16-bit，单候选 12 B → 6 B；
3. CPU root parse / exact_verify 等枚举结束后再开始，避免 CPU 严重超订；
4. pair-event 角生成放入后台线程，与候选枚举和 GPU 生产重叠；
5. 预算中止和提前结束通过 RAII 取消、join，仍返回 `unresolved`。

完整真实难例结果：

```text
outcome = excluded
arrangements = 3
triples_submitted_to_gpu = 659,715,085
gpu_root_records_returned = 10,527,853
angles_checked_against_polygon = 4,829,393
wall_ms = 58,971.0 ms
```

结果目录：

- `runs/seti-nofit-async-pair-full-20261129-211326/result.json`
- `runs/seti-nofit-async-pair-full-20261129-211326/debug.log`

## 对比上一轮

| 指标 | 上一轮 GPU/CPU pipeline | 本轮 |
|---|---:|---:|
| wall_ms | 68,833.7 | **58,971.0** |
| outcome | excluded | excluded |
| candidate triples | 659,715,085 | 659,715,085 |
| GPU root records | 10,527,853 | 10,527,853 |
| angles checked | 4,829,393 | **4,829,393（完全一致）** |
| exact_verify_ms | 16,688.5 | 16,276.0 |
| root_parse_ms | 5,314.5 | 5,350.6 |
| gpu_readback_ms | 6,179.5 | 6,161.5 |
| gpu_kernel_ms | 6,025.0 | 5,994.5 |
| gpu_submit_ms | 1,033.8 | 1,238.7 |
| enumeration_wait_ms | — | 31,464.4 |
| pipeline_wait_ms | 1,002.2 | **0.004** |
| pair_generation_wait_ms | — | **0.022** |

完整 wall 降低约：

```text
(68,833.7 - 58,971.0) / 68,833.7 ≈ 14.3%
```

三个 arrangement：

| arrangement | 上一轮 | 本轮 |
|---:|---:|---:|
| 1 | 21.68 s | **17.11 s** |
| 2 | 23.11 s | **19.12 s** |
| 3 | 23.11 s | **22.23 s** |

## 实现

### 1. 流式 triangle enumeration

`TripleBatches` 不再同步构造全部 candidate chunks：

- pair graph 仍在构造阶段同步完成；
- 完成后立即返回，并启动后台 enumeration thread；
- 24 个枚举 worker 填满一个 chunk 后，通过线程安全有界队列交给 GPU producer；
- 队列最多缓存 32 个 chunk；
- GPU producer 可以在候选枚举仍在进行时提交和回读 batch。

候选筛选条件完全保留：

- pair graph；
- triple active-domain intersection；
- triple free-space occupancy；
- feature boxes；
- contact-distance consistency。

### 2. CandidateTriple 索引压缩

当前每个 arrangement 支持线最多 6,640 条，小于 65,536，因此候选索引可以安全使用 16-bit。

```cpp
struct CandidateTriple {
    uint16_t i,j,k;
};
static_assert(sizeof(CandidateTriple)==6);
```

单候选从 12 B 降到 6 B，候选队列写带宽和内存约降低 50%。

若未来某个 arrangement 超过 65,535 条支持线，现有 compact record guard 会直接报错，不会静默截断。

### 3. CPU verify 与枚举隔离

尝试过枚举和 exact_verify 完全并发，但 24 个枚举线程加 24 个 verify 线程严重抢核：

```text
wall = 75.6 s
exact_verify = 32.4 s
root_parse = 17.1 s
```

因此最终方案是：

- GPU producer 与枚举并发；
- GPU 结果队列最多缓存 512 个 batch；
- 主线程等待枚举结束后才开始 root parse / exact_verify；
- 枚举结束后 GPU 结果已经准备好，不形成新的等待。

### 4. 异步 pair-event 生成

pair-event 临界角只依赖 support lines，不依赖候选/GPU root 结果。

本轮在候选枚举开始前启动独立后台线程执行：

```cpp
critical_events(lines, pair_events, pair_budget, false)
```

该线程与候选枚举和 GPU 生产重叠。主线程仅在候选阶段结束后 join，并做原 pair-angle 验证。

实测：

```text
pair_generation_wait_ms = 0.022 ms
```

pair-event 生成已完全被前面的枚举/GPU 阶段覆盖。

### 5. 取消与预算

- GPU producer / consumer 使用有界队列和 condition_variable；
- 枚举 chunk 队列和 GPU result 队列都有界；
- 提前 `possible` / `unresolved` / 预算耗尽时统一 cancel + notify + join；
- enumeration thread、GPU producer、pair-event thread 都通过 RAII guard 保证 join；
- producer / pair 线程异常通过 `exception_ptr` 回传主线程。

12,000 ms 预算 smoke：

```text
outcome = unresolved
wall_ms = 12,252.6
```

进程正常退出，无死锁。

结果目录：

- `runs/seti-nofit-async-pair-budget-smoke-20261129-211443/result.json`

## 正确性

- 三个 arrangement 累计角数逐项完全一致：1,410,149 / 3,026,585 / 4,829,393；
- candidate 数完全一致：659,715,085；
- GPU root records 完全一致：10,527,853；
- 最终 `outcome = excluded`；
- 自定义回归 4 项全部通过；
- `cavity-packer.exe --selftest`：28/28 通过，failures=0；
- `build.ps1 -Fast` 成功；
- 未改 Minkowski、临界角验证、真实轮廓、相切/近退化处理或 exact prune。

## 当前耗时结构

本轮 wall 约 59.0 s：

| 项目 | 约耗时 |
|---|---:|
| 候选枚举（主线程等待） | 31.5 s |
| exact_verify | 16.3 s |
| root_parse | 5.4 s |
| GPU submit/readback/kernel | 已大部分隐藏在枚举或 verify 阶段 |
| pair-event 生成等待 | ≈ 0.02 s |

当前真正串行在关键路径上的主要是：

1. 候选枚举约 31.5 s；
2. exact_verify 约 16.3 s；
3. root_parse 约 5.4 s；
4. pair-angle 验证和收尾。

## 下一步建议

1. 对 triangle enumeration 做常量优化，重点是预计算 pair contact distance ranges，避免每个 triangle 重复做距离范围计算。
2. 研究 triple-level 保守 q/角域联合过滤，直接降低 6.6 亿候选。
3. 当前不建议再加大流水线并发；枚举与 exact_verify 同时跑会因 CPU 超订明显变慢。

本轮没有启动 8 小时长跑。
