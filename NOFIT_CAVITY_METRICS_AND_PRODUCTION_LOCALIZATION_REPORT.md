# NOFIT exact cavity 指标与生产 localization 接入报告

日期：2026-11-30

## 结论

本轮按顺序完成三步：

1. 为生产 exact cavity prune 增加显式 opt-in 诊断指标、timeout audit、近似
   duplicate-query 统计、subtree proxy、support-line/localization 统计和阶段计时；
2. 在 `cavity_nofit::any_yaw()` 的 support-line screening 之后、backend 和
   `critical_events()` 之前，接入已有的 conservative support-line localization；
   新开关 `--cavity-line-localization` 默认关闭；
3. 用同一二进制、同一 input、同一 checkpoint、同样 300 秒搜索预算和 8 threads，
   并发启动 control/treatment 两个进程完成 A/B。

最终判断：

- 指标字段完整存在，旧字段全部保留；
- 默认不开启 `--cavity-metrics` / `--cavity-proof-audit` /
  `--cavity-line-localization`；
- production localization 回归通过；
- 本 A/B 的 treatment **没有实际执行到 localization 过滤**：production 的
  150 ms exact proof 在 support-line generation/free-space 阶段就用完预算，
  `support_localization_checks=0`、`support_localization_used=0`；
- 因而没有观察到 support line、critical-events 或 at-angle verification 的下降。
  A/B 计数差异在调度噪声范围内，不能宣称加速；
- `--cavity-line-localization` 保持默认关闭。未来若要得到收益，需要把保守过滤
  提前到 support-line generation 的昂贵部分之前，或降低大 active-solid 集合下的
  前期成本；本轮没有改变既定接入点。

## 新增 CLI

```text
--cavity-metrics
--cavity-proof-audit N
--cavity-line-localization
```

语义：

- `--cavity-metrics`：开启基础 exact cavity 诊断和阶段计时；
- `--cavity-proof-audit N`：最多对 N 个 unresolved exact check 使用独立 Budget
  重跑 2x / 10x `--cavity-proof-ms` proof；默认 0；
- `--cavity-line-localization`：在 exact prune 的 CPU any-yaw 路径上启用已有
  inscribed-cavity support-line filtering；默认关闭；
- 三者都要求 `--face-tiling --largest-remaining-cavity-exact-prune`。

没有通过环境变量控制生产路径。`src/` 下仍无 `getenv`。

## 指标定义与 JSON 字段

`result.json` 新增顶层 `cavity_metrics`，同时为了兼容既有诊断结构，也在
`largest_remaining_cavity_prune.cavity_metrics` 内输出同一份对象。原有
`largest_remaining_cavity_prune` 字段未删除、未重命名。

结构：

```json
{
  "cavity_metrics": {
    "enabled": true,
    "exact_outcomes": {
      "exact_check_calls": 343,
      "exact_check_excluded": 124,
      "exact_check_possible": 0,
      "exact_check_unresolved": 219,
      "exact_check_timeouts": 219,
      "exact_check_deadline_exceeded": 219,
      "exact_check_incomplete_due_to_cell_limit": 0,
      "exact_check_worker_seconds": 53.635569
    },
    "exact_duration_ms_histogram": {
      "lt_5_ms": 1,
      "5_to_20_ms": 0,
      "20_to_50_ms": 1,
      "50_to_100_ms": 119,
      "100_to_149_ms": 5,
      "149_to_200_ms": 74,
      "200_to_500_ms": 143,
      "500_to_1000_ms": 0,
      "ge_1000_ms": 0
    },
    "timeout_audit": {},
    "duplicate_queries": {},
    "subtree_proxy": {},
    "support_lines": {},
    "phase_timing_ms": {}
  }
}
```

### exact outcomes

- `exact_check_calls`：进入生产 exact cavity proof 的次数；
- `exact_check_excluded`：proof 返回 excluded 并实际触发 prune 的次数；
- `exact_check_possible`：proof 返回 possible 的次数；
- `exact_check_unresolved`：proof 未完成/预算到期的次数；
- `exact_check_timeouts`：unresolved 且 proof deadline 已到期；
- `exact_check_deadline_exceeded`：结束时 proof deadline 已到期（不要求结果一定是 unresolved，正常实践中多数为 unresolved）；
- `exact_check_incomplete_due_to_cell_limit`：at_angle 的 convex-cell 上限
  （`subtract` 的 cell cap 或 8192 local domain 上限）导致 unresolved；
- `exact_check_worker_seconds`：沿用已有的 exact proof 累计 worker 时间。

计时直方图使用以下分桶：`<5`、`[5,20)`、`[20,50)`、`[50,100)`、
`[100,149)`、`[149,200)`、`[200,500)`、`[500,1000)`、`>=1000` ms。
只有 `--cavity-metrics` 开启时才累计。

### timeout audit

`timeout_audit` 字段：

- `enabled`、`audit_limit`、`budget_multipliers=[2,10]`；
- `scope="sampled_unresolved_exact_checks"`、`backend="null"`；
- `audit_sampled`；
- `completed_2x/completed_10x`（outcome 不是 unresolved）；
- `excluded_2x/excluded_10x`；
- `possible_2x/possible_10x`；
- `still_unresolved_2x/still_unresolved_10x`；
- `audit_worker_seconds`、`audit_worker_seconds_2x`、
  `audit_worker_seconds_10x`；
- `skipped_nonpositive_budget`。

实现约束：

- 仅在 `--cavity-proof-audit N > 0` 且主 proof 为 unresolved 时采样；
- 用 atomic claim 限制全局最多 N 个样本；
- 每次分别创建 2x、10x 的独立 `Budget`；
- 相同 outer/moving/active solids/height/obstacles/floor-only/radius；
- audit Budget 的 `backend=nullptr`，`stop=nullptr`，`checkpoint_requested=nullptr`；
- audit Budget 显式关闭 localization cache，只做几何过滤，不读写生产 cache；
- audit 结果只写入诊断对象，不增加主 `cavity_exact_*` 计数，不改变主 proof
  的 deadline，也不影响主 cache。

本轮 smoke（N=2）：

```text
audit_sampled=2
still_unresolved_2x=2
still_unresolved_10x=2
excluded_2x=0, excluded_10x=0
possible_2x=0, possible_10x=0
audit_worker_seconds=3.6014587
  (2x: 0.6005156, 10x: 3.0009431)
```

这只能说明该 smoke 中抽到的 2 个 timeout 在 2x/10x 下仍未完成，不能代表全部
timeout 的潜在收益。样本数受 CLI 限制，且 audit 是额外的诊断工作，默认 0。

### duplicate query rate

字段：

- `exact_query_total`；
- `exact_query_unique_approx`；
- `exact_query_duplicates_approx`；
- `exact_duplicate_rate`；
- `duplicate_stats_policy="hash_approx_capped"`；
- `duplicate_stats_capacity=262144`；
- `duplicate_stats_observed_queries`；
- `duplicate_stats_capped`；
- `participates_in_correctness=false`；
- `approximation_note`。

方法：对每次 exact cavity query，用 canonical layout key 的 hash 与 part type
混合得到 uint64 诊断键，在 mutex 保护的 `unordered_set` 中做近似去重。容量满后
停止新增 unique 统计并置 `duplicate_stats_capped=true`；此时
`exact_query_total` 仍增长，但 unique/duplicate/rate 只覆盖
`duplicate_stats_observed_queries`。hash collision 可能把不同状态误算成同一个，
因此该指标只在 JSON 中明确标注为近似诊断，不参与正确性判断。

metrics smoke：

```text
exact_query_total=343
exact_query_unique_approx=224
exact_query_duplicates_approx=119
exact_duplicate_rate=0.346938775510204
duplicate_stats_capped=false
```

### subtree proxy

字段：

- `cavity_pruned_states`；
- `pruned_at_depth_histogram`；
- `pruned_remaining_part_count_histogram`；
- `pruned_total_remaining_quantity`；
- `average_prior_size_at_prune`；
- `proxy_semantics`。

定义：每次 exact proof 返回 excluded 时，记录当前 parent state 的 placed count、
remaining inventory 和 remaining quantity。它是“被 exact prune 的父状态代理”，
不是 counterfactual search 后真实的被剪枝后代节点数。JSON 中明确写明这是
state-level proxy，不冒充子树节点数。

metrics smoke 中这一代理得到：

```text
cavity_pruned_states=124
average_prior_size_at_prune=38.5967741935484
pruned_total_remaining_quantity=2158
pruned_at_depth_histogram: 30_to_39=90, 40_to_49=34
```

### support lines / localization

字段：

- `support_lines_before_localization`；
- `support_lines_after_localization`；
- `support_localization_checks`；
- `support_localization_used`；
- `support_localization_fallback`；
- `support_lines_min/mean/max`；
- `active_solids_count_histogram`；
- `active_solids_count_min/mean/max`；
- `yaw_projection_checks`；
- `support_localization_ms`。

统计位置在 `any_yaw()`：`screen_support_lines()` 之后记录 before；若
`Budget.line_localization_enabled`，调用 production wrapper；最后记录 after 和
min/mean/max。active solids 分布与 yaw projection 次数也只在
`--cavity-metrics` 下累计。

本轮 metrics smoke 的 exact proof 大多在 150 ms 内停在 at-zero/free-space/
support-generation 阶段，因此 support-localization 样本为 0；这本身就是诊断
结果，说明此难例中 localization 接入点太靠后。

### phase timing

字段：

- `exact_zero_angle_ms`；
- `exact_free_space_ms`；
- `support_line_generation_ms`；
- `critical_events_ms`；
- `at_angle_verification_ms`；
- `core_exclusion_ms`；
- `z_projection_setup_ms`（可选，已输出）。

实现使用 `ScopedBudgetTimer`，只在 `Budget.metrics_enabled` 时读取时钟；预算在
任一阶段到期时，RAII 仍会把已完成的阶段时间累加回 Budget。该计时不改变任何
判定顺序和提前返回语义。

metrics smoke 中（worker 累计，不是 wall）：

```text
exact_zero_angle_ms=21.6088
exact_free_space_ms=26691.0365
support_line_generation_ms=11245.3102
critical_events_ms=0
at_angle_verification_ms=0
core_exclusion_ms=13480.1754
z_projection_setup_ms=1592.1876
```

## 生产 localization 接入

### 接入点

`cavity_nofit::any_yaw()` 当前顺序：

```text
at_angle(theta=0)
-> free_space()
-> support-line generation
-> screen_support_lines()
-> [new] production localization (only Budget.line_localization_enabled)
-> backend (if present)
-> critical_events()
-> at_angle verification
```

`localize_support_lines_for_exact_prune()` 只在 `used=true` 时用 localized lines
替换原 lines；以下情况全部 fallback 到原完整 screened lines：

- localization preparation 不完整；
- eroded free space 为空；
- localized size < 3；
- localized size 没有减少；
- budget 已过期；
- solid/moving/line 为空；
- 任何不影响正确性的内部不可用路径。

backend 和 critical events 仍使用最终 lines，因此未来 CPU/GPU backend 都能看到
同一保守过滤结果。gate 没有设置 production `line_localization_enabled`，默认
gate 行为不变。

### include / 前置声明

`src/face_localization.hpp` 在 `face_tiling.hpp` 末尾 include，晚于
`any_yaw()` 定义，因此：

- 在 `face_cavity_nofit.hpp` 的 `Line`/`Budget` 定义之后、`any_yaw()` 之前前置
  声明：

```cpp
namespace cavity_nofit {
bool localize_support_lines_for_exact_prune(
    vector<Line>& lines,const Pieces& solids,const Pieces& moving,
    cavity_filter::Window room,Budget& budget);
}
```

- 在 `face_localization.hpp` 末尾只定义一次该 wrappers，内部调用
  `face_tiling::localization::localize_support_lines_by_inscribed_cavity()`；
- 没有复制八边形、erosion、center bbox 或 line filtering 几何逻辑；
  gate 与 production 共用同一套 localization 实现和 cache key/equality。

### Budget / Model 传播

`Budget` 新增：

```cpp
bool line_localization_enabled=false;
bool line_localization_cache_enabled=true;
size_t line_localization_calls=0,line_localization_used=0,line_localization_fallback=0;
bool metrics_enabled=false;
size_t support_lines_before=0,support_lines_after=0;
...
double support_localization_ms=0;
double exact_zero_angle_ms=0,exact_free_space_ms=0,support_line_generation_ms=0;
double critical_events_ms=0,at_angle_verification_ms=0,core_exclusion_ms=0,z_projection_setup_ms=0;
mutable bool exact_cell_limit_exceeded=false;
```

`Model` 新增：

```cpp
bool cavity_metrics=false;
bool cavity_line_localization=false;
size_t cavity_proof_audit=0;
```

`face_tiling::run()` 从 `CliOptions` 设置这些字段；`has_geometric_cavity_room()`
构造 proof Budget 时设置：

```cpp
budget.metrics_enabled=model.cavity_metrics;
budget.line_localization_enabled=model.cavity_line_localization;
budget.line_localization_cache_enabled=true;
```

## 正确性论证

line localization 的过滤条件：

- `wall` 线永远保留；
- `unknown` 线永远保留；
- 没有 source feature 的线永远保留；
- 其余 obstacle 线只在其 source feature bbox 与 conservative eroded center
  cells 可能相交时保留；
- source bbox 使用与 gate 相同的 `center_radius` 扩张和 1e-9 AxisBox tolerance；
- localization 只在 successful、非空、且有有效缩减时启用；
- 失败、空、无缩减、预算到期一律 fallback 到原完整线集。

因此删除的线满足：source feature bbox 与 moving part 的 inscribed-center
可行 cavity 区域按保守规则不相交。任何 valid exact pose 的 inscribed center
都在该 eroded free-space 超集内，其 support contact 不可能来自被删除的线。
过滤只会缩小 critical-event 候选集，不会把“存在接触”改成“不存在”，也不改变
`at_angle`、`critical_events`、`triple_equation` 的数学。unresolved/timeout 仍
按原逻辑保持 unresolved，不会因 localization 缓存或任何统计变成 excluded。

## 新增生产回归

新增 `tests/face-cavity-production-localization.cpp`，覆盖：

1. 关闭 `--cavity-line-localization` 时 positive/negative fixture 与旧路径一致；
2. 开启后同一 fixture 的 possible/excluded 语义一致；
3. localization used 时 wall lines 全部保留，impossible far source lines 被过滤；
4. fallback 时完整 line 集 bit-exact 不变；
5. `Budget.line_localization_enabled=false` 完全绕过 wrapper，计数为 0；
6. expired/unresolved exact proof 仍为 unresolved，不会被改成 excluded；
7. cold/warm 两级 cache 只改变 hit 计数，不改变 localized line 集或 proof 输入；
   关闭 cache 的结果与 cold 结果 exact 相同。

运行输出：

```text
PASS: possible/excluded semantics identical with localization off/on; disabled path bypassed
PASS: used localization preserves all wall lines and removes impossible source features
PASS: fallback keeps the complete line set; disabled switch bypasses localization
PASS: expired/unresolved exact proof remains unresolved
PASS: exact-key cache changes hits only, never the localized proof input
PASS: production cavity line-localization regression complete
```

## 测试结果

### 1. 主程序构建

```bash
powershell.exe -NoProfile -ExecutionPolicy Bypass -File ./build.ps1 -Fast
```

结果：PASS。

### 2. compact GPU gate 编译

```bash
/mnt/d/msys64/ucrt64/bin/g++.exe -std=c++20 -O3 -DNDEBUG -pthread -static \
  -march=native -flto -o .build-tmp/face-nofit-layout-compact.exe \
  tests/face-cavity-gpu.cpp -ld3d11 -ld3dcompiler -ldxgi
```

结果：PASS。

### 3. 全量本地 CI 矩阵

```bash
python3 tools/run_nofit_test_matrix.py --mode all
```

结果目录：`runs/nofit-test-matrix-20261130-030028/`

全部 PASS：

- build-main；
- build-compact-gpu；
- build-gate-options / backend / localization-cache / production-localization / nofit-filter；
- gate-options-regression；
- backend-regression；
- localization-cache-regression；
- production-localization-regression；
- nofit-filter-regression；
- selftest（28 tests, failures=0）；
- full-debug-1、4samples、cache-off-4samples、warm-probe-1、config-smoke-1、
  budget-smoke-500。

full debug gate 稳定值保持：

```text
outcome=excluded
arrangements_entered=3
triples_generated=7,373,340
gpu_root_records_returned=225,625
angles_checked_against_polygon=124,830
support_lines_after_filter=19,824
cavity_localized_support_lines=1,080
local_verification_solids=102
cavity_eroded_cells=91
localization_cache_hits/misses/bypasses=0/3/0
localization_cache_entries/bytes=6/3,401,216
```

说明：500 ms budget smoke 是 wall-clock 截断实验，本轮机器在 500 ms 内进入了
3 个 arrangement，而旧 baseline 是 2 个。`tools/compare_nofit_gate_results.py`
原有的 unresolved-budget 进度忽略列表没有覆盖依赖已完成 arrangement 数量的
setup/cache 字段，导致一次误报。已扩展该列表，只对双方都是 unresolved-budget
的 run 忽略这些进度字段；outcome、options、cache 内部一致性和 exact outcome
仍被检查。之后全量矩阵通过。

### 4. metrics smoke

路径：`runs/seti-cavity-metrics-smoke-20261130-030441/result.json`

命令使用同一 input/checkpoint、10 秒、8 threads、150 ms cavity proof、
`--cavity-metrics --cavity-proof-audit 2`。

结果：

- process exit 0；
- stderr 为空；
- `cavity_metrics.enabled=true`；
- exact outcome 计数分区一致：
  `exact_check_calls == excluded + possible + unresolved`；
- duration histogram 字段存在；
- timeout audit 字段存在且 sampled=2；
- duplicate/subtree/support/phase timing 字段存在；
- 旧 `cavity_exact_*` 字段仍存在。

同一 checkpoint 的 metrics-off smoke：
`runs/seti-cavity-metrics-off-smoke-20261130-030454/result.json`

结果：`cavity_metrics.enabled=false`、`timeout_audit.enabled=false`、
`exact_check_calls=0`、histogram 全零；旧 `cavity_exact_checks` 等字段仍正常增长。
说明诊断确实默认关闭。

## 并发 A/B

### 运行方式

脚本：`tools/run_cavity_localization_ab.ps1`

结果目录：

```text
runs/seti-cavity-localization-ab-20261130-025020/
  launch.json
  completion.json
  summary.json
  control/{stdout.log,stderr.log,result.json,checkpoint.bin}
  treatment/{stdout.log,stderr.log,result.json,checkpoint.bin}
```

同一二进制：`bin/cavity-packer.exe`

共同参数：

```text
--face-tiling
--input runs/seti-scad-direct-20261128-221805/full/input.json
--resume runs/seti-postrefactor-debug-30min-20261130-012039/checkpoint.bin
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

control 不加 `--cavity-line-localization`；treatment 加该开关。

`launch.json` 中两个 PID 在同一秒启动：

```text
control pid=26328, start_local=2026-11-30T02:50:20.6929048+08:00
treatment pid=2936, start_local=2026-11-30T02:50:20.7009030+08:00
```

`completion.json`：

```text
control_exit_code=0
treatment_exit_code=0
control_result_exists=true
treatment_result_exists=true
```

### A/B 关键对比

| 指标 | control | treatment | delta / ratio |
|---|---:|---:|---:|
| status | time_limit_reached | time_limit_reached | — |
| max_placed | 43 | 43 | 0 |
| solutions | 0 | 0 | 0 |
| expanded_states | 21,078 | 21,093 | +15 / +0.071% |
| unique_states | 105,358 | 105,386 | +28 / +0.027% |
| face_equation_checks | 263,289,752 | 262,938,312 | -351,440 / -0.134% |
| exact_check_calls | 2,738 | 2,764 | +26 / +0.950% |
| exact_check_excluded | 559 | 571 | +12 / +2.147% |
| exact_check_unresolved | 2,179 | 2,193 | +14 / +0.642% |
| exact_check_timeouts | 2,179 | 2,193 | +14 / +0.642% |
| exact_check_worker_seconds | 521.0480769 | 524.4482571 | +3.400 / +0.653% |
| cavity_pruned_states | 559 | 571 | +12 |
| support_lines_before | 0 | 0 | 0 |
| support_lines_after | 0 | 0 | 0 |
| support_localization_used | 0 | 0 | 0 |
| support_localization_fallback | 0 | 0 | 0 |
| critical_events_ms | 0 | 0 | 0 |
| at_angle_verification_ms | 0 | 0 | 0 |
| worker_seconds_total | 2,399.977121 | 2,400.0013062 | +0.024 / +0.001% |
| unique states / worker-second | 43.8996 | 43.9108 | +0.011 / +0.026% |
| face equation checks / worker-second | 109,705.1 | 109,557.6 | -147.5 / -0.134% |

### 诚实结论

- treatment **没有实际使用 localization**：
  `support_localization_checks=0`、`support_localization_used=0`。
- `any_yaw()` 在大 active-solid 集合上先做 at-zero、free-space 和 support-line
  generation；150 ms proof budget 在这些阶段已经耗尽，因此还没有走到 screening
  后的 localization 接入点。
- 因此 A/B 中 support line、critical events、at-angle verification 没有下降；
  face equation/worker-second 的变化是并发调度和搜索路径分叉造成的噪声，
  不是 localization 收益。
- 该结果不得写成加速。`--cavity-line-localization` 保持默认关闭。
- 两个进程 exit 0、stderr 为空、结果文件存在；exact outcome 计数分区均一致。
- 生产 localization 回归另外验证了 possible/excluded 语义一致、wall 保留、
  fallback 完整、unresolved 不被误报为 excluded、cache 只影响性能。

## 修改 / 新增文件

修改：

- `src/face_cavity_nofit.hpp`
  - Budget 增加 localization/metrics/phase/cell-limit 字段和 RAII timer；
  - any_yaw 接入 production localization 与 support-line/阶段指标；
  - check 增加 core-exclusion / z-projection setup 计时；
  - at_angle 记录 cell-limit unresolved。
- `src/face_localization.hpp`
  - 增加唯一的 production wrapper
    `localize_support_lines_for_exact_prune()`。
- `src/face_tiling.hpp`
  - Model 增加 cavity metrics/localization/audit 配置；
  - exact proof 抽成可复用 lambda，并增加 outcome/histogram/audit/duplicate/proxy
    统计；
  - 输出 `cavity_metrics` JSON。
- `src/main.cpp`
  - 新增三个 CLI 开关、校验和 help。
- `tools/run_nofit_test_matrix.py`
  - 加入 production-localization 编译和运行。
- `tools/compare_nofit_gate_results.py`
  - 补充 unresolved-budget 模式下依赖 arrangement 进度的字段，避免 500 ms smoke
    因机器速度不同的误报。
- `tools/run_cavity_localization_ab.ps1`
  - 新增并发 A/B 启动、PID/start/arguments/completion 记录。
- `tools/summarize_cavity_localization_ab.py`
  - 新增 A/B 摘要和稳定计数对比。

新增：

- `tests/face-cavity-production-localization.cpp`
- `NOFIT_CAVITY_METRICS_AND_PRODUCTION_LOCALIZATION_REPORT.md`

未修改：

- exact critical-angle 数学；
- Minkowski/no-fit 证明逻辑；
- GPU kernel/shader/readback；
- cache collision-safe key/equality 语义；
- gate 的默认行为。

## 后续建议

1. 当前 localization 接入点在 support-line generation 之后。对 active solids
   达到 1,000+ 且 150 ms proof 预算的实例，前期 free-space/generation 已经耗尽
   预算，过滤没有机会执行。下一步应先做低成本的“localization pre-screen”：
   从 solid bbox / eroded center bbox 先限制 source solids 或 source feature
   集合，再接原有完整 line generation；必须保持同样的保守证明。
2. 对 `support_lines_before/after` 为零的情况增加显式 `not_reached_due_to_budget`
   原因计数，减少“零值”歧义。
3. timeout audit 的 N 只适合小规模诊断；建议在独立离线脚本中用较大 N，并在
   audit 外层再加总 wall time cap。
4. duplicate 统计当前使用 uint64 hash；如需研究搜索重复率，可升级为有界
   canonical exact-key set，但这会增加内存，不应默认开启。
5. 保持 `--cavity-line-localization` 默认关闭，直到有实例实际走到过滤点并展示
   support-line 下降且 worker-second 吞吐不下降。
