# SETI GPU producer / CPU exact verify 流水线报告

日期：2026-11-29

## 结论

完成下一项：**GPU compact batch 生产与 CPU root parse / exact_verify 双阶段流水线重叠**。

完整真实难例仍正确返回：

```text
outcome = excluded
arrangements = 3
triples_submitted_to_gpu = 659,715,085
gpu_root_records_returned = 10,527,853
angles_checked_against_polygon = 4,829,393
wall_ms = 68,833.7 ms
```

结果目录：

- `runs/seti-nofit-pipeline-full-20261129-205538/result.json`
- `runs/seti-nofit-pipeline-full-20261129-205538/debug.log`

## 前后对比

| 指标 | 上一轮 group14 串行 | 本轮流水线 |
|---|---:|---:|
| wall_ms | 86,237.6 | **68,833.7** |
| outcome | excluded | excluded |
| candidate triples | 659,715,085 | 659,715,085 |
| GPU root records | 10,527,853 | 10,527,853 |
| angles checked | 4,829,393 | **4,829,393（完全一致）** |
| exact_verify_ms | 16,077.4 | 16,688.5 |
| root_parse_ms | 5,075.3 | 5,314.5 |
| gpu_readback_ms | 6,073.1 | 6,179.5 |
| gpu_kernel_ms | 5,909.4 | 6,025.0 |
| gpu_submit_ms | 820.5 | 1,033.8 |
| pipeline_wait_ms | — | **1,002.2** |

完整 wall 降低约：

```text
(86,237.6 - 68,833.7) / 86,237.6 ≈ 20.2%
```

三个 arrangement 耗时：

| arrangement | 上一轮 | 本轮 |
|---:|---:|---:|
| 1 | 24.43 s | **21.68 s** |
| 2 | 29.07 s | **23.11 s** |
| 3 | 32.00 s | **23.11 s** |

## 实现

### 1. GPU producer 线程

新增一个 producer `std::jthread`，只负责：

- 从 `TripleBatches` 取 14 个 16,384-job 批；
- 拼接并重定位 job/index；
- 调用现有 compact GPU 路径；
- 完成后把 readback records 和阶段计时放入有界队列。

GPU 资源仍只在该 producer 线程使用，D3D11 immediate context 没有跨线程并发调用。

### 2. CPU consumer 主线程

主线程持续消费 GPU batch：

- 并行解析 compact records；
- CPU fallback 重算 uncertain triple；
- 合并/去重临界角；
- 运行 exact_verify 并更新 `seen`。

这样 GPU kernel + readback 的等待时间和 CPU root parse + exact_verify 重叠。

### 3. 有界队列与取消

- ready queue 最多 2 个 batch，避免 records 无限堆积；
- consumer 发现 `possible`、`unresolved`、预算耗尽时设置 cancel；
- producer 在 queue wait 中可被唤醒并退出；
- 函数退出依赖 RAII guard 统一 join；
- producer 异常通过 `exception_ptr` 回传并重新抛出。

### 4. 预算行为

新增 12,000 ms 预算烟雾门禁：

- `outcome = unresolved`；
- 进程正常退出；
- 未出现 producer 等待或 join 死锁。

结果目录：

- `runs/seti-nofit-pipeline-budget-smoke-20261129-205715/result.json`

## 正确性

- 候选总数完全一致：659,715,085；
- GPU root records 完全一致：10,527,853；
- CPU fallback 数完全一致：8,537,150；
- 三个 arrangement 的累计检查角数逐项完全一致：1,410,149 / 3,026,585 / 4,829,393；
- 最终仍为 `excluded`；
- 自定义回归 4 项全部通过；
- `cavity-packer.exe --selftest`：28/28 通过，failures=0；
- `build.ps1 -Fast` 成功；
- 没有改 shader 求根语义、Minkowski、真实轮廓验证或 exact prune。

## 当前耗时结构

本轮完整 wall 约 68.8 s，其中：

| 项目 | 约耗时 |
|---|---:|
| 候选构建/三角枚举 | 约 31.4 s（9.70–10.91 s/arrangement） |
| exact_verify | 16.7 s |
| gpu_readback | 6.2 s |
| root_parse | 5.3 s |
| GPU kernel | 6.0 s |
| GPU submit | 1.0 s |
| consumer 等待 GPU | 1.0 s |

`pipeline_wait_ms ≈ 1.0 s` 说明大部分 GPU 等待已经被 CPU parse/verify 覆盖。

## 剩余瓶颈

1. **候选构建仍完全串行在流水线开始之前**
   - 三个 arrangement 合计约 31.4 s；
   - 也是当前最大单项。

2. **候选三角仍为 659,715,085**
   - 候选集合未下降。

3. **exact_verify 仍是主要 CPU 项**
   - 但已与 GPU 阶段部分重叠。

下一步最值得做：

- 把 triangle enumeration 改成有界流式生产，直接喂给 GPU producer；
- 或实现更强的 triple 级保守候选筛选，直接降低 6.6 亿候选。

本轮没有启动 8 小时长跑。
