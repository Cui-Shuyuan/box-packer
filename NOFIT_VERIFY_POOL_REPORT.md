# SETI 持久化 verify worker pool 报告

日期：2026-11-29

## 结论

实现了持久化 verify worker pool：

- 每个主线程只创建一次 worker threads；
- 后续 triple-angle 和 pair-angle verify 复用；
- 保留原有 jthread 路径作为 A/B 对照；
- 默认启用 pool，设置 `NOFIT_DISABLE_VERIFY_POOL=1` 可回退。

单 layout A/B 显示收益在噪声内，但没有回归；pool 的主要价值是在真实搜索中跨大量 cavity/angle verify 调用复用线程。

## 实现

新增 `VerifyWorkerPool`：

- 固定 worker 数：`min(24, hardware_concurrency)`；
- 每个 worker 在 condition_variable 上等待；
- 每次 verify 提交同一 worker task；
- 使用 generation counter 唤醒指定数量的 worker；
- active worker 全部完成后主线程返回；
- 支持 early `possible_found` 退出；
- pool 生命周期跟随主线程，线程只创建一次。

verify 逻辑仍使用：

- 原子 work queue 动态分配角度；
- 每 worker 独立 Budget copy；
- 与 jthread 路径完全相同的 at_angle / exact_verify。

## A/B 结果

同一输入/checkpoint，各跑 2 次：

| 模式 | run | wall_ms | exact_verify_ms | root_parse_ms |
|---|---:|---:|---:|---:|
| pool | 1 | 2,174.1 | 263.3 | 94.4 |
| jthread | 1 | 2,151.1 | 283.1 | 99.0 |
| pool | 2 | 2,158.2 | 358.7 | 89.5 |
| jthread | 2 | 2,177.7 | 273.2 | 100.6 |

中位 wall：

```text
pool ≈ 2,166 ms
jthread ≈ 2,164 ms
```

单 layout 基本持平，线程创建开销在当前 2 ms 级验证工作中不是主导项。

A/B 目录：

- pool 1: `runs/seti-nofit-verifypool-ab-20261129-230107-pool`
- jthread 1: `runs/seti-nofit-verifypool-ab-20261129-230117-jthread`
- pool 2: `runs/seti-nofit-verifypool-ab-20261129-230126-pool`
- jthread 2: `runs/seti-nofit-verifypool-ab-20261129-230136-jthread`

## 完整门禁

pool 默认配置单 sample：

```text
outcome = excluded
wall_ms = 2,192.2
exact_verify_ms = 273.4
root_parse_ms = 102.3
angles_checked = 124,830
verify_worker_pool = true
```

结果目录：

- `runs/seti-nofit-verifypool-full-20261129-230055/result.json`
- `runs/seti-nofit-verifypool-full-20261129-230055/debug.log`

## 4 个 captured samples

pool 跨 4 个 case 复用成功：

| case | outcome | wall_ms | exact_verify_ms |
|---:|---|---:|---:|
| 1 | excluded | 2,454.0 | 336.6 |
| 2 | excluded | 2,103.8 | 353.1 |
| 3 | excluded | 2,128.3 | 294.0 |
| 4 | excluded | 2,536.6 | 341.1 |

结果目录：

- `runs/seti-nofit-verifypool-4samples-20261129-230155/result.json`

## 预算 smoke

500 ms 预算：

```text
outcome = unresolved
wall_ms = 542.6
```

结果目录：

- `runs/seti-nofit-verifypool-budget-20261129-230215/result.json`

## 正确性验证

- 4 samples 全部 excluded；
- positive/negative cavity fixture 通过；
- 500 ms 预算 smoke 返回 unresolved；
- `cavity-packer.exe --selftest`：28/28 通过；
- 自定义回归 4 项通过；
- verify pool 路径与 jthread 路径的候选数、root records、angles checked 完全一致。

## 判断

持久化 pool 本身没有带来可测的单 layout 加速，因为当前每 layout 只有少量 verify 调用，线程创建成本很小。

保留默认启用的理由：

- 无性能回归；
- 跨多次 verify 调用复用线程；
- 对真实搜索中大量 cavity 查询更合理；
- 提供 `NOFIT_DISABLE_VERIFY_POOL=1` 可回退。

下一步主要剩余项：

1. root parse / angle merge / seen 的串行成本；
2. per-arrangement 初始化和 cavity localization 固定成本；
3. exact_verify 的局部 solids 进一步 z-slab 预筛。
