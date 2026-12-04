# NOFIT exact cavity support-line source prescreen A/B 报告

日期：2026-11-30

## 结论

本轮新增了显式 opt-in 的保守 source-solid pre-screen：

```text
--cavity-source-prescreen
```

默认关闭。开启后，`any_yaw()` 在完成 `at_angle(theta=0)`、free-space 和
moving/budget 设置之后、生成 obstacle support lines 之前，计算 obstacle solid
keep mask；只有 mask 为 true 的 solid 参与 obstacle support-line generation。
final exact `at_angle()` 和 `critical_events()` 仍使用完整 solids。

关键 A/B 结果：

- 两个进程并发启动，PID `26304` / `18380`，启动时间相差约 9.4 ms；
- 两个进程 exit code 均为 0，stderr 为空，result.json 均存在；
- treatment `source_prescreen_checks=720`；
- treatment `source_prescreen_used=0`；
- treatment `source_prescreen_fallback=720`；
- treatment `source_solids_before == source_solids_after == 1,273,651`；
- treatment `source_solids_skipped=0`；
- 两侧 `support_lines_before/after=0`；
- 两侧 `critical_events_ms=0`、`at_angle_verification_ms=0`。

因此本轮仍未证明 source pre-screen 有实际收益。720 次调用全部 fallback，累计
`source_prescreen_ms` 只有 `0.5118 ms`，平均约 `0.00071 ms/check`，说明调用
到达 pre-screen 时 150 ms exact proof budget 已经耗尽，pre-screen 在入口即
返回 fallback。source-solid 过滤没有实际执行，support-line 数量也没有下降。

`--cavity-source-prescreen` 应继续保持默认关闭，不能把本轮 A/B 的并发调度和
搜索路径分叉噪声写成加速。

## Source-solid pre-screen 几何依据

已有 localization preparation 提供：

- moving inscribed disk center / radius；
- `center_radius`：moving 上任意点到 inscribed center 的最大距离；
- conservative eroded free-space cells；
- 每个 eroded cell 的 AABB。

对于 obstacle solid `S`：

1. 合法姿态下，moving inscribed center 必须位于 eroded center domain；
2. moving 上任意点距离该 center 不超过 `center_radius`；
3. 如果 `AABB(S)` 向外扩展 `center_radius` 后，与所有 eroded cell AABB 都不
   相交，则 `S` 不可能与 moving 在任意合法姿态下接触；
4. 该 solid 的 support lines 不可能参与合法接触或合法 critical event，因此在
   support-line generation 阶段跳过它是保守的。

keep mask 判定公式：

```text
expanded_solid_AABB = AABB(S) expanded by center_radius on all four sides
keep[si] = exists cell in eroded_free_cells:
               intersects(expanded_solid_AABB, AABB(cell))
```

相交测试复用 localization 模块既有的 `AxisBox` 和 `1e-9` tolerance：

```cpp
localization_axis_boxes_intersect(expanded, cell_box)
```

没有复制八边形膨胀、free-space erosion、center bbox 或 line filtering 几何逻辑。
实现直接调用：

```cpp
face_tiling::localization::prepare_cavity_localization(...)
```

并使用其 `cell_boxes`、`center_radius`、`inscribed_radius` 和 complete 状态。

## 为什么只过滤 support-line generation

过滤结果只影响 obstacle support-line generation 的输入；不是碰撞证明的一部分：

- 被跳过的 solid 只在“生成哪些 obstacle support lines”时被忽略；
- `at_angle()` 仍接收原始完整 `solids`；
- `critical_events()` 之后产生的所有 critical angles 仍由完整 solids 做 exact
  collision verification；
- wall lines 在 mask 之前生成，完全不受影响；
- unknown / no-feature line 的语义不经过 source-solid screen 改变；
- pre-screen 不修改 `moving`、`room`、`outer`，不改变 Minkowski/critical-angle
  数学，也不改变 cache key/equality。

这样即使 pre-screen 的保守判定以后被发现过宽或过窄，也不能削弱 exact
collision proof；最坏情况只是少生成了一些本可以生成、但实际不可能参与合法接触
的 support lines。若 pre-screen 失败或不安全，fallback 到完整 solids。

## Fallback 条件

以下情况全部 fallback 到完整 obstacle solid 集，`used=false`、`keep` 全 true：

- `Budget.source_prescreen_enabled=false`；
- solids 为空或 moving 为空；
- `inscribed_radius <= 0`；
- `prepare_cavity_localization()` 不 complete；
- eroded cells 为空或 cell AABB 为空；
- 调用前或计算中 budget 已过期；
- keep mask 没有有效缩减（`solids_after >= solids_before`）；
- keep mask 移除了全部 obstacle solids（`solids_after == 0`）；
- preparation / allocation 等内部异常。

fallback 只增加 `source_prescreen_fallback`，绝不增加
`source_prescreen_used`。expired/unresolved exact proof 仍保持 unresolved，
不会被 pre-screen 或 fallback 变成 excluded。

## 接入顺序

`any_yaw()` 当前顺序：

```text
at_angle(theta=0)                         // complete solids
free_space(room, complete solids)         // complete solids
moving_contact_diameter / spatial circle
source-solid pre-screen                   // [new], keep mask only
support-line generation:
    wall lines                            // always generated
    obstacle lines                        // only keep[si] == true sources
screen_support_lines(lines, budget)
[optional --cavity-line-localization]      // independent, default off
backend
critical_events(...)                       // line candidates
at_angle(angle, complete solids)           // complete solids
```

两个 feature 独立，互不隐式启用：

- `--cavity-source-prescreen` 不开启 line localization；
- `--cavity-line-localization` 不开启 source pre-screen；
- 本轮 A/B 两侧都未加 `--cavity-line-localization`。

## 新增 CLI 和 metrics

CLI：

```text
--cavity-source-prescreen
```

默认 false。要求：

```text
--face-tiling --largest-remaining-cavity-exact-prune
```

`Budget` 新增字段：

```cpp
bool source_prescreen_enabled=false;
size_t source_prescreen_calls=0;
size_t source_prescreen_used=0;
size_t source_prescreen_fallback=0;
size_t source_solids_before=0;
size_t source_solids_after=0;
size_t source_solids_skipped=0;
double source_prescreen_ms=0;
```

`result.json` 的 `cavity_metrics.source_prescreen` 输出：

```json
{
  "enabled": true,
  "checks": 720,
  "used": 0,
  "fallback": 720,
  "solids_before": 1273651,
  "solids_after": 1273651,
  "solids_skipped": 0,
  "support_line_generation_ms": 89811.8296,
  "source_prescreen_ms": 0.5118,
  "skipped_ratio": 0.0
}
```

同时保留并输出：

- `support_lines_before_localization` / `support_lines_after_localization`；
- `support_localization_checks/used/fallback`；
- `exact_check_calls/excluded/possible/unresolved/timeouts`；
- `exact_check_worker_seconds`；
- `expanded_states`、`unique_states`、`face_equation_checks`；
- `critical_events_ms`、`at_angle_verification_ms`；
- `phase_timing_ms.source_prescreen_ms` 和
  `phase_timing_ms.support_line_generation_ms`。

计时分开的原因：

- `source_prescreen_ms` 只覆盖 pre-screen 调用；
- `support_line_generation_ms` 只覆盖 wall/obstacle support-line generation
  stage（pre-screen 结束后才启动 generation timer）；
- 两者都只在 `--cavity-metrics` 开启时读时钟；
- Budget 是每线程/每次 exact proof 独立的，最终在
  `record_exact_outcome_metric()` 的 mutex 保护区聚合到 Model diagnostics。

## 正确性回归

新增：

```text
tests/face-cavity-source-prescreen.cpp
```

覆盖：

1. `--cavity-source-prescreen` 默认关闭、显式开关可解析；
2. 关闭时 production counters 全部为 0，原 negative/positive fixture 语义不变；
3. 开启后 possible/excluded 语义不变；
4. 可接触 solid 保留；被大 solid 完全包住、无法进入 eroded free-space 的 solid
   被跳过；
5. wall support lines 与关闭路径逐字段 bit-exact 相同；
6. exact validation backend 收到完整 solids，完整 solids 的 `at_angle()` 仍为
   excluded；
7. budget 过期、空/无有效缩减均 fallback 且 keep 全 true；
8. expired exact proof 保持 unresolved，不变成 excluded；
9. pre-screen 不读取、不写 localization cache，不产生 partial/unresolved cache
   证明输入。

测试输出：

```text
PASS: --cavity-source-prescreen is explicit opt-in and default-off
PASS: disabled behavior unchanged; excluded/possible semantics preserved
PASS: far/buried solid skipped; possible-contact solid and walls retained; exact uses full solids
PASS: expired/no-reduction fallbacks, unresolved preservation and no partial cache proof
PASS: cavity source-solid pre-screen regression complete
```

全量 matrix：

```bash
python3 tools/run_nofit_test_matrix.py --mode all
```

结果目录：

```text
runs/nofit-test-matrix-20261130-035253/
```

结果：`passed=21, failed=0`，包括：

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
runs/seti-cavity-source-prescreen-ab-20261130-035651/
```

公共参数：

```text
--face-tiling
--input runs/seti-scad-direct-20261128-221805/full/input.json
--resume runs/seti-cavity-localization-ab-20261130-025020/control/checkpoint.bin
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

control 不加新开关；treatment 只额外加：

```text
--cavity-source-prescreen
```

两边都不加：

```text
--cavity-line-localization
```

并发启动记录：

```text
control   pid=26304  start=2026-11-30T03:56:51.1250659+08:00
treatment pid=18380  start=2026-11-30T03:56:51.1344977+08:00
```

completion：

```text
control_exit_code=0
treatment_exit_code=0
control_result_exists=true
treatment_result_exists=true
control_stderr_empty=true
treatment_stderr_empty=true
```

### 完整关键对比表

| 指标 | control | treatment | delta |
|---|---:|---:|---:|
| status | time_limit_reached | time_limit_reached | — |
| max_placed | 43 | 43 | 0 |
| solutions | 0 | 0 | 0 |
| expanded_states | 22,899 | 22,927 | +28 |
| unique_states | 108,083 | 108,016 | -67 |
| face_equation_checks | 298,580,603 | 298,345,972 | -234,631 |
| exact_check_calls | 3,727 | 3,657 | -70 |
| exact_check_excluded | 1,205 | 1,110 | -95 |
| exact_check_possible | 0 | 0 | 0 |
| exact_check_unresolved | 2,522 | 2,547 | +25 |
| exact_check_timeouts | 2,522 | 2,547 | +25 |
| exact_check_worker_seconds | 604.9552662 | 595.3254956 | -9.6297706 |
| source_prescreen_enabled | false | true | — |
| source_prescreen_checks | 0 | 720 | +720 |
| source_prescreen_used | 0 | 0 | 0 |
| source_prescreen_fallback | 0 | 720 | +720 |
| source_solids_before | 0 | 1,273,651 | +1,273,651 |
| source_solids_after | 0 | 1,273,651 | +1,273,651 |
| source_solids_skipped | 0 | 0 | 0 |
| source_prescreen_ms | 0 | 0.5118 | +0.5118 |
| support_line_generation_ms | 91,015.0547 | 89,811.8296 | -1,203.2251 |
| support_lines_before | 0 | 0 | 0 |
| support_lines_after | 0 | 0 | 0 |
| support_localization_checks | 0 | 0 | 0 |
| support_localization_used | 0 | 0 | 0 |
| support_localization_fallback | 0 | 0 | 0 |
| critical_events_ms | 0 | 0 | 0 |
| at_angle_verification_ms | 0 | 0 | 0 |
| worker_seconds_total | 2,399.9927634 | 2,399.9837210 | -0.0090424 |
| unique states / worker-second | 45.0347 | 45.0070 | -0.0277 |
| face equation checks / worker-second | 124,408.96 | 124,311.66 | -97.29 |

### source solids / support line / 阶段耗时解释

- pre-screen 共调用 720 次；
- `source_solids_before = source_solids_after = 1,273,651`，平均每次约 1,769
  个 obstacle solids；
- `source_solids_skipped=0`，没有任何 solid 被实际跳过；
- `support_lines_before/after=0`，两个进程都没有走到 support-line screening 后
  的线数记录点；
- `source_prescreen_ms=0.5118 ms / 720 calls ≈ 0.00071 ms/call`，说明 pre-screen
  入口处 budget 已过期，preparation 并未真正开始；
- `support_line_generation_ms` 仍累计约 89.8–91.0 s，但它包含 wall-line
  generation；budget 已过期后仍进入 wall-line 生成，然后 obstacle loop 在第一次
  budget 检查处返回 unresolved。该累计值不代表实际生成了 obstacle support lines；
- `critical_events_ms=0`、`at_angle_verification_ms=0`，没有任何 exact arrangement
  完成到后端验证阶段。

## 是否观察到 worker-second 收益

没有可信的 worker-second 收益。

treatment 的 `exact_check_worker_seconds` 从 `604.96` 降到 `595.33`（-1.59%），
但：

- `source_prescreen_used=0`；
- `source_solids_skipped=0`；
- `support_lines_before/after=0`；
- `critical_events_ms=0`；
- `at_angle_verification_ms=0`；
- 搜索路径分叉，expanded/exact call 数量不同；
- 并发调度本身产生波动。

因此这个下降不能归因于 source pre-screen。唯一可归因的事实是：pre-screen 在
720 次进入时全部 fallback，没有实际过滤 source solids。

## 为什么仍然没有收益

pre-screen 的位置已经比上一轮的 line localization 更早：

```text
上一轮: at_angle(0) -> free_space -> support generation -> screening -> localization
本轮:   at_angle(0) -> free_space -> [source prescreen] -> support generation
```

但它仍在 `at_angle(0)` 和 `free_space(room, solids)` 之后。150 ms budget 在
free-space / core / z-projection setup 阶段已经耗尽：

- control/treatment 的累计 `exact_free_space_ms` 分别约 60.5 s / 60.1 s；
- 累计 `core_exclusion_ms` 约 387.5 s / 380.4 s，`z_projection_setup_ms`
  约 52.9 s / 52.2 s；
- treatment 的 pre-screen 平均 0.00071 ms/check；
- pre-screen 入口即 fallback；
- 之后 wall generation 仍会消耗一些时间，但 obstacle support-line generation
  没有有效执行。

所以本轮结论与上一轮一致：当前 150 ms exact proof 在 source prescreen 之前就
耗尽，source-solid pre-screen 接入点仍不可达。仅将这个 pre-screen 放在
support-line generation 前还不够；若未来要获得收益，需要把更便宜的保守预筛放到
free-space 之前，或者重新设计 exact proof 的阶段预算分配/early-out，使
successful source screen 有机会真正运行。

## 是否改为默认开启

否。建议保持：

```text
--cavity-source-prescreen 默认关闭
```

理由：

- treatment `used=0`，过滤从未实际应用；
- 没有证明 support-line 数量下降；
- 没有可重复的 worker-second 收益；
- A/B 的局部 worker 时间下降可由搜索路径分叉和并发调度噪声解释；
- 默认关闭不会改变现有行为，且符合“无收益不开启”的验收要求。

只有在后续 A/B 中满足以下条件，才应重新评估是否默认开启：

```text
source_prescreen_used > 0
source_solids_after < source_solids_before
support_line_generation_ms 有可重复下降
exact_check_worker_seconds 有可重复下降
unique states / worker-second 不下降
回归确认无 false excluded
```

## 修改 / 新增文件

修改：

- `src/face_cavity_nofit.hpp`
  - `Budget` 增加 source pre-screen 计量字段；
  - 前置声明 `SourceSolidScreenResult` 和
    `screen_source_solids_for_exact_prune()`；
  - `any_yaw()` 在 obstacle support-line generation 前计算 keep mask；
  - wall lines 保持无条件生成；obstacle loop 只处理 keep mask 为 true 的 solid；
  - exact `at_angle()` / `critical_events()` 继续使用完整 solids。
- `src/face_localization.hpp`
  - 唯一实现 `screen_source_solids_for_exact_prune()`；
  - 复用 `prepare_cavity_localization()`，不复制 localization 几何逻辑；
  - fallback、异常、过期、空结果、无缩减、keep 全空全部保留完整 solids；
  - 不读写 localization cache。
- `src/face_tiling.hpp`
  - Model 增加 `cavity_source_prescreen`；
  - diagnostics 聚合 source pre-screen counts/timing；
  - `result.json` 输出 `cavity_metrics.source_prescreen` 和 phase timing。
- `src/main.cpp`
  - 新增 `--cavity-source-prescreen`，默认 false；
  - 参数校验和 help 文本。
- `tools/run_nofit_test_matrix.py`
  - 编译并运行新的 source-prescreen regression。
- `tools/run_cavity_source_prescreen_ab.ps1`
  - 新增并发 control/treatment A/B 启动脚本；
  - 记录 PID、启动时间、参数、exit code、stdout/stderr/result 路径。
- `tools/summarize_cavity_source_prescreen_ab.py`
  - 新增 source-prescreen A/B 摘要和 verification 字段。

新增：

- `tests/face-cavity-source-prescreen.cpp`
- `NOFIT_CAVITY_SOURCE_PRESCREEN_AB_REPORT.md`

## 路径汇总

A/B：

```text
runs/seti-cavity-source-prescreen-ab-20261130-035651/
runs/seti-cavity-source-prescreen-ab-20261130-035651/launch.json
runs/seti-cavity-source-prescreen-ab-20261130-035651/completion.json
runs/seti-cavity-source-prescreen-ab-20261130-035651/summary.json
runs/seti-cavity-source-prescreen-ab-20261130-035651/control/result.json
runs/seti-cavity-source-prescreen-ab-20261130-035651/treatment/result.json
runs/seti-cavity-source-prescreen-ab-20261130-035651/control/stdout.log
runs/seti-cavity-source-prescreen-ab-20261130-035651/control/stderr.log
runs/seti-cavity-source-prescreen-ab-20261130-035651/treatment/stdout.log
runs/seti-cavity-source-prescreen-ab-20261130-035651/treatment/stderr.log
```

全量 CI matrix：

```text
runs/nofit-test-matrix-20261130-035253/
runs/nofit-test-matrix-20261130-035253/matrix-summary.json
```

报告：

```text
NOFIT_CAVITY_SOURCE_PRESCREEN_AB_REPORT.md
```
