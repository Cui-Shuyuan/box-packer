# NOFIT exact cavity source-prescreen v2：复用 center-free domain 的双进程 A/B 报告

日期：2026-11-30

## 结论摘要

本轮把 source-solid pre-screen 从 free-space / support-line generation 之后前移到：

```text
check():
    excludes_core(..., &center_free_cells, &center_free_complete)
    -> any_yaw(..., center_free_available ? &center_free_cells : nullptr)

any_yaw():
    at_angle(0)                       // 完整 solids，行为不变
    -> source pre-screen              // 仅 bbox 判断，不再做 cavity erosion
    -> free_space(room, 完整 solids)
    -> wall lines + 过滤后的 obstacle support-line generation
    -> screening / backend / critical_events
    -> at_angle(angle, 完整 solids)
```

本轮关键结果：

- `source_prescreen_checks = 375`
- `source_prescreen_used = 375`
- `source_prescreen_fallback = 0`
- `source_solids_before = 663,330`
- `source_solids_after = 51,384`
- `source_solids_skipped = 611,946`
- `skipped_ratio = 0.922536`
- `support_line_generation_ms`：58,681.7701 -> 3,676.9078，下降 93.73%
- `exact_check_worker_seconds`：570.5156 -> 439.2520，下降 23.01%
- 但 `unique_states / worker-second` 为 46.4288 -> 46.1202（-0.66%），
  `face_equation_checks / worker-second` 为 139,188.16 -> 140,070.49（+0.63%）。

因此：

1. source pre-screen 本轮真正被 used，A/B 达到有效性必要条件；
2. obstacle support-line generation 阶段出现明确、直接的大幅工作量下降；
3. exact check aggregate worker time 也下降，但 exact call 数同时下降 20.3%，
   搜索路径发生分叉，不能把全部下降简单归因于同一单点优化；
4. 没有观察到可确认的搜索吞吐提升：expanded states 略升、unique states 略降，
   unique states/worker-second 略降，face equation checks/worker-second 略升；
5. 不建议仅凭本轮把 `--cavity-source-prescreen` 改为默认开启，继续保持默认关闭，
   继续用小范围 A/B 验证搜索吞吐。

## excludes_core() 的 center-free cells 复用

### 当前 excludes_core 几何

`excludes_core(solids, room, radius, budget)` 使用 moving 的 inscribed radius：

1. `guard = 4 * cavity_filter::margin`；
2. room 收缩为 `room.padded(guard - radius)`；
3. 构造 inscribed octagon；
4. 对每个 solid 调用 `minkowski(solid, reflected_octagon, guard)`；
5. 用 `subtract(domain, forbidden, ...)` 从 room domain 中减去 forbidden 区域；
6. 如果 domain 为空，则 core exclusion 成功，原逻辑直接跳过该 z projection。

该 domain 正是 moving inscribed center 的保守可行超集。source pre-screen 需要的
就是它，不再重新执行 octagon inflation、free-space erosion 或
`prepare_cavity_localization()`。

### 新增输出接口

`excludes_core()` 增加默认参数：

```cpp
static bool excludes_core(
    const Pieces& solids,
    cavity_filter::Window room,
    double radius,
    Budget& budget,
    Pieces* center_free_cells = nullptr,
    bool* center_free_complete = nullptr);
```

约定：

- `center_free_cells == nullptr` 时严格执行旧路径：仍使用 128 cell cap，忽略
  subtract failure 并保留 old larger domain；不产生额外 domain 复制；
- 请求输出时，只有全部 subtract 成功、budget 未过期、没有 cell-limit 截断、
  且 domain 非空，才填充 cells 并设置 `center_free_complete=true`；
- 任一 subtract 返回 false、budget 过期或 cell 超限时，
  `center_free_complete=false`，不发布任何 partial cells；
- domain 为空时继续走原有 core exclusion，不进入 source pre-screen；
- source pre-screen 关闭时，`check()` 传入 `nullptr`，不复制、不移动 center cells。

### 为什么 partial domain 不能用于 pre-screen

pre-screen 的安全性依赖 center domain 是合法 inscribed center 的**保守超集**。
`subtract()` 在 cell cap 达到上限时会返回 false 并保留旧 domain；该旧 domain
可能已经丢失了部分可行区域，不再是超集。若拿它做“solid bbox 不相交就跳过”，
可能错误删除一个实际可接触的 solid 的 support lines，进而改变 exact proof。
因此 partial domain 必须标记 unavailable，并 fallback 到完整 solids。

请求输出时，本轮把 center-domain 的 subtract cap 提高到 4096；这只是允许生成
完整 domain。若仍发生截断，依然不发布结果且 fallback，绝不会把 4096 上限当成
正确性条件。

## source solid keep mask 公式

在 `any_yaw()` 中、`at_angle(0)` 返回 excluded 之后：

1. `moving_inscribed_disk(moving)` 得到 `center_local` 和 `radius`；
2. `center_radius = max_distance(center_local, moving 的所有顶点)`；
3. 将 `center_free_cells` 转成 AABB；
4. 对每个 solid：
   ```text
   expanded = AABB(solid) 向外扩展 center_radius
   keep[si] = exists cell: intersects(expanded, AABB(cell))
   ```
5. 统计 `solids_before/after/skipped`；
6. 仅当以下全部满足才 used：
   - `radius > 0`；
   - center_free_cells 非空且完整；
   - budget 未过期；
   - `0 < solids_after < solids_before`；
   - 没有异常或几何 fallback。

相交测试复用 localization 模块既有的 `AxisBox` 和 `1e-9` tolerance。
source pre-screen 不读写 localization cache。

## any_yaw 中的新顺序和过滤边界

新顺序：

```text
1. at_angle(theta=0) 使用完整 solids；possible/unresolved 直接返回
2. source pre-screen：读取 check 传入的 center_free_cells
3. free_space(room, 完整 solids)
4. 生成 wall lines（无条件）
5. obstacle support-line generation：仅 keep[si]=true 的 solid
6. screen_support_lines()
7. backend（收到完整 solids）
8. critical_events()
9. at_angle(angle) 使用完整 solids
```

过滤边界：

- 只影响 obstacle support-line generation；
- `moving_points` 照常构建；
- `solid_points` 和 edge feature candidate 只对 keep solid 构建；
- wall/unknown/no-feature line 逻辑不变；
- backend、critical_events、最终 exact at_angle 仍接收完整 solids；
- fallback 时 `source_keep` 为空，等价于全部 solid 允许。

## 新增/更新的 metrics

CLI 没有新增默认开启行为；继续使用已有：

```text
--cavity-source-prescreen
```

默认 false。`result.json` 的 `cavity_metrics.source_prescreen` 新增或填充：

```text
enabled
checks
used
fallback
center_domain_available
center_domain_incomplete_cell_limit
center_domain_incomplete_budget
center_cells_total
center_cells_min
center_cells_mean
center_cells_max
solids_before
solids_after
solids_skipped
skipped_ratio
source_prescreen_ms
support_line_generation_ms
prescreen_before_free_space
fallback_reasons:
  disabled
  no_center_domain
  budget_expired
  radius_invalid
  no_reduction
  all_solids_skipped
  exception_or_failure
```

所有 Budget 计数由每线程 proof 独立累计，最终在
`record_exact_outcome_metric()` 的 `cavity_diag_mutex` 保护区聚合，保持线程安全。
`source_prescreen_ms` 和 `support_line_generation_ms` 仍只在 `--cavity-metrics`
下读取时钟。

## 正确性回归

`tests/face-cavity-source-prescreen.cpp` 已扩展并全部通过：

- CLI 默认关闭、显式 opt-in 可解析；
- source prescreen 关闭时 production counters 全为 0；
- 同一 positive/negative fixture 在开关两侧语义一致；
- 远离 center-free domain 的 buried solid 被跳过；
- 可接触 solid 保留；
- wall lines 逐字段 bit-exact 保留；
- exact backend 收到完整 solids，完整 solids 的 `at_angle(0)` 仍为 excluded；
- incomplete center domain 不发布 partial cells；
- 缺 center domain、budget expired、all solids skipped、no reduction 全部 fallback，
  且 fallback reason 可区分；
- expired exact proof 保持 unresolved，不变成 excluded；
- pre-screen 不读写 localization cache，不产生 partial/unresolved cache proof。

本机全量 matrix：

```text
runs/nofit-test-matrix-20261130-074612/
```

结果：`passed=21, failed=0`，覆盖：

- build-main；
- build-compact-gpu；
- build-gate-options / backend / localization-cache / production-localization /
  source-prescreen / nofit-filter；
- gate-options-regression；
- backend-regression；
- localization-cache-regression；
- production-localization-regression；
- source-prescreen-regression；
- nofit-filter-regression；
- selftest；
- full-debug-1、4samples、cache-off-4samples、warm-probe-1、config-smoke-1、
  budget-smoke-500。

## 双进程 A/B

运行脚本：

```text
tools/run_cavity_source_prescreen_ab.ps1
```

结果目录：

```text
runs/seti-cavity-source-prescreen-v2-ab-20261130-075511/
```

公共参数：

```text
--face-tiling
--input runs/seti-scad-direct-20261128-221805/full/input.json
--resume runs/seti-cavity-source-prescreen-ab-20261130-035651/control/checkpoint.bin
--time 300
--threads 8
--cavity-constraints
--local-rect-cover
--largest-remaining-cavity-exact-prune
--cavity-proof-ms 150
--debug-profile
--cavity-metrics
--checkpoint-every-sec 300
```

- control：不加 `--cavity-source-prescreen`
- treatment：只额外加 `--cavity-source-prescreen`
- 两边都不加 `--cavity-line-localization`

并发启动记录：

```text
control   pid=10288  start=2026-11-30T07:55:11.8235570+08:00
treatment pid=23904  start=2026-11-30T07:55:11.8318170+08:00
```

完成记录：

```text
control_exit_code=0
treatment_exit_code=0
control_result_exists=true
treatment_result_exists=true
control_stderr_empty=true
treatment_stderr_empty=true
```

### 完整关键对比

| 指标 | control | treatment | delta / ratio |
|---|---:|---:|---:|
| status | time_limit_reached | time_limit_reached | — |
| max_placed | 43 | 43 | 0 |
| solutions | 0 | 0 | 0 |
| expanded_states | 24,776 | 24,931 | +155 (+0.63%) |
| unique_states | 111,429 | 110,688 | -741 (-0.67%) |
| face_equation_checks | 334,050,991 | 336,167,765 | +2,116,774 (+0.63%) |
| exact_check_calls | 3,827 | 3,049 | -778 (-20.33%) |
| exact_check_excluded | 1,696 | 734 | -962 (-56.72%) |
| exact_check_possible | 0 | 0 | 0 |
| exact_check_unresolved | 2,131 | 2,315 | +184 (+8.63%) |
| exact_check_timeouts | 2,131 | 2,315 | +184 (+8.63%) |
| exact_check_worker_seconds | 570.5155995 | 439.2519518 | -131.2636477 (-23.01%) |
| source_prescreen_enabled | false | true | — |
| source_prescreen_checks | 0 | 375 | +375 |
| source_prescreen_used | 0 | 375 | +375 |
| source_prescreen_fallback | 0 | 0 | 0 |
| source_center_domain_available | 0 | 375 | +375 |
| source_center_domain_incomplete_cell_limit | 0 | 0 | 0 |
| source_center_domain_incomplete_budget | 0 | 1,505 | +1,505 |
| source_center_cells_total | 0 | 7,388 | +7,388 |
| source_center_cells_min/mean/max | 0/0/0 | 12/19.7013/20 | — |
| source_solids_before | 0 | 663,330 | +663,330 |
| source_solids_after | 0 | 51,384 | +51,384 |
| source_solids_skipped | 0 | 611,946 | +611,946 |
| skipped_ratio | 0 | 0.922536 | +0.922536 |
| source_prescreen_ms | 0 | 84.3373 | +84.3373 |
| prescreen_before_free_space | 0 | 375 | +375 |
| fallback reasons（全部） | 0 | 0 | 0 |
| support_line_generation_ms | 58,681.7701 | 3,676.9078 | -55,004.8623 (-93.73%) |
| support_lines_before | 0 | 0 | 0 |
| support_lines_after | 0 | 0 | 0 |
| support_localization_checks | 0 | 0 | 0 |
| support_localization_used | 0 | 0 | 0 |
| exact_zero_angle_ms | 121.9591 | 76.7502 | -45.2089 |
| exact_free_space_ms | 41,069.1112 | 21,786.8649 | -19,282.2463 |
| core_exclusion_ms | 409,566.1055 | 365,493.1191 | -44,072.9864 |
| z_projection_setup_ms | 49,623.3520 | 39,380.9763 | -10,242.3757 |
| critical_events_ms | 0 | 0 | 0 |
| at_angle_verification_ms | 0 | 0 | 0 |
| worker_seconds_total | 2,399.9957086 | 2,399.9898637 | -0.0058449 |
| unique states / worker-second | 46.4288330 | 46.1201948 | -0.3086382 (-0.66%) |
| face equation checks / worker-second | 139,188.1618 | 140,070.4937 | +882.3319 (+0.63%) |

## 结果解释

### source pre-screen 确实 used

treatment 中 375 次到达 source pre-screen，全部 used，没有 fallback。每 yaw 平均：

```text
solids_before = 663,330 / 375 = 1,768.88
solids_after  =  51,384 / 375 =   137.02
solids_skipped= 611,946 / 375 = 1,631.86
center cells  =   7,388 / 375 =    19.70
```

也就是说，实际进入 obstacle support-line generation 的 source solid 数量约为
原来的 7.75%。

`source_prescreen_ms=84.3373` 总计，平均约 0.225 ms/call；由于不再运行
cavity erosion，这个阶段只剩 moving inscribed disk / center radius / cell AABB /
solid bbox 判定。

`source_center_domain_incomplete_budget=1,505` 表示另外有 1,505 次
`excludes_core()` 在请求输出时因 150 ms proof budget 到期没能完成完整 domain。
这些调用没有发布 partial domain；它们没有进入 `source_prescreen_checks` 的
375 次 used/fallback 口径，因为其中大部分在到达 source pre-screen 前已经由
at-zero、core exclusion 或预算路径结束。cell-limit incomplete 为 0。

### support-line generation 时间明确下降

累计 worker 阶段的 `support_line_generation_ms` 从 58,681.7701 ms 降到
3,676.9078 ms，下降 93.73%。同时 active solids 的平均数在两侧都是约 1,769，
所以这不是因为 active-solid 集合本身变小；treatment 是在同一批 active solids 上
用 keep mask 跳过了 92.25% 的 source solid 后生成 obstacle candidates。

注意：`support_lines_before/after` 两侧仍为 0，说明本 300 秒 run 中多数 proof
仍然在 support-line screening 之前被 150 ms budget 截断，没有留下可比较的
最终 line 数。因此本轮**不能**声称 support line 数量下降；能直接确认的是
obstacle support-line generation 的工作时间大幅下降。

### exact worker time

`exact_check_worker_seconds` 从 570.52 降到 439.25（-23.01%）。但这是 aggregate：

```text
control:   570.5156 / 3,827 = 149.08 ms/check
treatment: 439.2520 / 3,049 = 144.06 ms/check
```

per-call 均值约 -3.36%。exact call 总数下降、excluded 数下降、unresolved/timeouts
上升，搜索路径明显分叉。因此 exact worker seconds 的下降不能完全归因于
source pre-screen；只有 support-line generation 的阶段下降是直接由 keep mask
解释的。exact at_angle 仍然使用完整 solids，Minkowski/critical-angle 数学未变。

### 搜索吞吐

本轮没有观察到可确认的搜索吞吐收益：

- expanded_states +0.63%；
- unique_states -0.67%；
- unique states / worker-second -0.66%；
- face equation checks / worker-second +0.63%。

所以不能写“搜索加速”。合理的结论是：source pre-screen 现在确实可用，
并在 support-line generation 上产生了直接工作量和时间收益；但是否能转化为
更多 unique states 或更深搜索，需要更多实例/重复 A/B。

## 验收项核对

| 验收项 | 结果 |
|---|---|
| `--cavity-source-prescreen` 默认关闭 | PASS（回归 + control `enabled=false`） |
| 使用 excludes_core 完整 center-free domain，不再额外 erosion | PASS |
| pre-screen 位于 at_angle(0) 后、free_space/support generation 前 | PASS（`prescreen_before_free_space=375`） |
| 只过滤 support-line generation | PASS（backend/full at_angle 回归） |
| wall/unknown/no-feature lines 不变 | PASS（wall line bit-exact 回归） |
| partial domain/budget/exception/no reduction/all skipped fallback | PASS |
| 不产生 false excluded，预算到期仍 unresolved | PASS（回归；expired exact 保持 unresolved） |
| 新 metrics 写入 result.json 且线程安全 | PASS |
| 全量 CI、selftest、regression | PASS（21/21） |
| 双进程 A/B 并行完成，exit code 0 | PASS |
| used>0 | PASS（375） |
| 若 used=0 不宣称收益 | N/A（used>0） |
| 若 support-line/worker time 未下降不强行归因 | support generation 明确下降；吞吐未提升，未强行归因 |
| 不启动 8 小时长跑 | PASS（300 秒 A/B） |

## 是否建议默认开启

本轮仍建议保持 `--cavity-source-prescreen` 默认关闭：

- support-line generation 阶段收益明确；
- 但 unique-state 吞吐没有提升，搜索路径和时间分配已经发生变化；
- 当前 300 秒 A/B 只有一组并发结果，不应据此改变默认生产行为；
- exact proof 正确性通过回归和“完整 solids 进入 exact 路径”保障，但默认开启
  还需要更多实例、重复运行和更明确的吞吐证据。

建议下一步：

1. 继续默认关闭，用至少 2–3 组不同 checkpoint/输入做重复 A/B，重点看
   `unique_states/worker-second` 和 `max_placed` 是否稳定上升；
2. 增加 `support_line_generation_attempted` / `reached_screening` 诊断，区分
   “line 数下降”和“预算在 screening 前耗尽”；
3. 若搜索吞吐仍无提升，可尝试把 source keep mask 也用于提前缩小 free-space
   的 obstacle 输入，但必须保持 free-space 保守性证明并单独做 A/B；
4. 对 center-domain incomplete 的 1,505 次 budget 到期做单独分析，评估是否
   应在 exact proof 内部为 source domain 预留预算；不得取消 150 ms per-check cap；
5. 保持 no-fit critical-angle / Minkowski / GPU kernel 数学不变。

## 修改 / 新增文件

修改：

- `src/face_cavity_nofit.hpp`
  - `excludes_core()` 增加可选 `center_free_cells` / `center_free_complete` 输出；
  - 请求输出时使用完整成功且无截断的 center domain，部分结果不发布；
  - source pre-screen 前移到 at_angle(0) 后、free_space 前；
  - any_yaw 增加 `precomputed_center_free_cells` 参数；
  - support-line generation 按 keep mask 跳过 source solid；
  - 新增 center-domain / fallback reason / prescreen-before-free-space metrics。
- `src/face_localization.hpp`
  - source pre-screen 唯一实现改为消费 excludes_core 的 center-free cells；
  - 删除内部 `prepare_cavity_localization()` / cavity erosion 调用；
  - keep mask 只基于 moving inscribed disk、center_radius 和 AABB 判定；
  - fallback reason 计数和 no-cache 行为保持。
- `src/face_tiling.hpp`
  - diagnostics 聚合新增 source center-domain / fallback reason 字段；
  - `result.json` 的 `cavity_metrics.source_prescreen` 输出新增细分指标。
- `tests/face-cavity-source-prescreen.cpp`
  - 重写/扩展 center-domain 复用、fallback reason、wall bit-exact、
    full-solid exact/backend、incomplete domain、budget unresolved、no-cache 回归。
- `tools/run_cavity_source_prescreen_ab.ps1`
  - v2 输出目录命名；
  - 使用上一轮 source-prescreen control checkpoint，并按文档顺序 fallback。
- `tools/summarize_cavity_source_prescreen_ab.py`
  - 输出 center-domain、fallback reason、prescreen-before-free-space 和完整
    phase timing 对比。

新增：

- `NOFIT_CAVITY_SOURCE_PRESCREEN_V2_AB_REPORT.md`

未新增 CLI 开关；已有 `--cavity-source-prescreen` 保持默认 false。未修改
`src/main.cpp` 的 CLI 语义，未在 `src/` 引入 `getenv`。

## 路径汇总

A/B：

```text
runs/seti-cavity-source-prescreen-v2-ab-20261130-075511/
runs/seti-cavity-source-prescreen-v2-ab-20261130-075511/launch.json
runs/seti-cavity-source-prescreen-v2-ab-20261130-075511/completion.json
runs/seti-cavity-source-prescreen-v2-ab-20261130-075511/summary.json
runs/seti-cavity-source-prescreen-v2-ab-20261130-075511/control/result.json
runs/seti-cavity-source-prescreen-v2-ab-20261130-075511/control/checkpoint.bin
runs/seti-cavity-source-prescreen-v2-ab-20261130-075511/control/stdout.log
runs/seti-cavity-source-prescreen-v2-ab-20261130-075511/control/stderr.log
runs/seti-cavity-source-prescreen-v2-ab-20261130-075511/treatment/result.json
runs/seti-cavity-source-prescreen-v2-ab-20261130-075511/treatment/checkpoint.bin
runs/seti-cavity-source-prescreen-v2-ab-20261130-075511/treatment/stdout.log
runs/seti-cavity-source-prescreen-v2-ab-20261130-075511/treatment/stderr.log
```

全量 CI matrix：

```text
runs/nofit-test-matrix-20261130-074612/
runs/nofit-test-matrix-20261130-074612/matrix-summary.json
```

报告：

```text
NOFIT_CAVITY_SOURCE_PRESCREEN_V2_AB_REPORT.md
```
