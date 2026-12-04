# 空盒动态最难件优先：1 小时 + 逐组拒绝原因报告

## 结论

- 运行 3600 秒；
- **best_partial 仍为 46 / 56**；
- 没有找到完整方案；
- 1 小时里候选尝试、回溯、type probe 都显著增加，但没有出现 47 件状态；
- 诊断显示：深度 46 的当前候选生成空间里，实际通过 fit 的候选为 0；
- fit 拒绝原因全部是 **exact polygon collision**；
- `no_horizontal_contact`、`insufficient_support`、高度/边界 fit 拒绝在 finished-zero 诊断里都是 0；
- 关闭矩形 cavity filter 后，剩余类型的接触方程数量大幅增加，但候选数仍为 0，说明 cavity filter 不是唯一或主要原因。

运行目录：

```text
runs/hardest-first-real-1h-diag-20261201-205248/
```

复现命令：

```bash
./bin/cavity-packer.exe \
  --input runs/seti-scad-direct-20261128-221805/full/input.json \
  --output runs/hardest-first-real-1h-diag-20261201-205248 \
  --face-tiling \
  --hardest-first \
  --hardest-first-seconds 3600 \
  --hardest-first-top-k 4 \
  --hardest-first-probe-candidates 8 \
  --hardest-first-batch 8 \
  --hardest-first-probe-seconds 1.0 \
  --hardest-first-max-trials-per-frame 32
```

## 10 分钟 vs 1 小时

| 指标 | 10 分钟 | 1 小时 |
|---|---:|---:|
| best_partial | 46 | 46 |
| selections | 118 | 615 |
| type_probes | 1633 | 6623 |
| candidate_trials | 117 | 614 |
| backtracks | 71 | 568 |
| frame_trial_caps_hit | 2 | 17 |
| zero_type_evals | 757 | 4841 |
| probe_wall_sec | 599.5 | 3595.7 |
| candidate_continuation_wall_sec | 0.46 | 4.12 |

解释：

- 多给约 6 倍时间，搜索做了约 5~8 倍的候选/回溯工作；
- 但没有出现 47；
- 当前问题不是“候选还没试够”那么简单，而是新进入的深度 46 状态几乎都落在同一类候选生成失败上。

## 深度分布

最终：

```text
max_depth = 46
depth45:
  selections=18
  candidate_trials=551
  candidate_batches=51
  zero_states=147
  backtracks=17

depth46:
  selections=551
  candidate_trials=0
  type_probes=5506
  zero_states=4490
  backtracks=550
  incomplete_states=550
```

含义：

- 深度 45 有大量候选被尝试；
- 它们能生成 46 件布局；
- 但每个深度 46 状态继续选题时都没有可接受下一件；
- 1 小时主要是在深度 45/46 之间反复试不同候选。

## 剩余件

最佳 46 件布局仍缺少：

```text
gold-B27 x1
gold-B28 x1
gold-B29 x1
gold-B30 x1
inner-B26 x1
jupiter-B8 x1
mars-B14 x1
mesh-58-conditional x1
planet-B6 x1
starting-player-B25 x1
```

## 深度 46 拒绝原因统计

注意：这些是当前候选生成器实际走到的分支计数，不是全局空间统计。

```text
yaws_considered                  18,957,458
anchor_matches_built            263,522,721
anchor_matches_screen_rejected   18,371,764
contact_pairs_considered         29,339,977
contact_pairs_yaw_filtered       15,749,057
contact_pairs_parallel            7,574,073
contact_pairs_origin_solve_failed 2,298,131
contact_pairs_screen_rejected      2,115,029
yaws_cavity_domain_empty           9,488,589
yaws_no_feasible_origin            8,137,291
yaws_translation_bounds_zero       1,329,309

poses_attempted                     828,802
poses_origin_outside_bbox           340,080
poses_cavity_rejected               138,751
poses_fit_rejected                  197,431
fit_rejected_collision              197,431
candidates_accepted                       0
```

关键 fit 结果：

```text
fit_rejected_collision              197,431
fit_rejected_no_horizontal_contact        0
fit_rejected_insufficient_support         0
fit_rejected_bounds                       0
fit_rejected_height                       0
```

所以在这一小时的 finished-zero 状态里：

1. 候选确实被大量构造过；
2. 其中 82.9 万次进入 pose attempt；
3. 进入 `fits()` 的候选全部被 exact polygon collision 拒绝；
4. 没有候选因为水平支撑不足被拒绝；
5. 没有候选成功通过 fit。

这说明：

- 当前三点接触生成器在这些拥挤状态下主要卡在侧面接触方程求解和精确碰撞；
- 不是“水平支撑没算出来”；
- 也不是单纯 probe 时间不够；
- 剩余薄板需要的候选类别很可能根本没有被当前 `two-side-contact + support` 家族构造出来。

## 剩余类型的 probe 状态

```text
gold-B27              probes=589  zero_finished=588  incomplete=1
gold-B28              probes=589  zero_finished=589  incomplete=0
gold-B29              probes=591  zero_finished=588  incomplete=3
gold-B30              probes=589  zero_finished=589  incomplete=0
inner-B26             probes=591  zero_finished=509  incomplete=82
jupiter-B8            probes=605  zero_finished=10   incomplete=595
mars-B14              probes=592  zero_finished=202  incomplete=390
mesh-58-conditional   probes=605  zero_finished=571  incomplete=0  with_candidates=34
planet-B6             probes=613  zero_finished=606  incomplete=7
starting-player-B25   probes=589  zero_finished=589  incomplete=0
```

解释：

- gold、starting、planet 等大多数是完整枚举零候选，继续加 probe 时间不会直接产生候选；
- jupiter/mars 有不少 incomplete probe，说明这两个类型仍有“枚举不完整”的贡献；
- mesh-58 有时能产生截断正候选，但最终没有推进到 47；
- 即便把这几个 incomplete 类型继续枚举，仍会面对其他类型的 finished_zero。

## 46 件前缀的对照探测

使用：

```text
hardest_first_best_poses.json
```

对 6 个剩余类型各做 5 秒 probe，比较当前配置和关闭 `rectangular_cavity_filter`：

| 类型 | 当前配置 candidate | 关闭 cavity filter candidate | 关闭后 match_count 示例 |
|---|---:|---:|---:|
| planet-B6 | 0 | 0 | 255,768 |
| gold-B27 | 0 | 0 | 262,248 |
| starting-player-B25 | 0 | 0 | 161,582 |
| mesh-58-conditional | 0 | 0 | 1,568,080 |
| jupiter-B8 | 0 | 0 | 173,946 |
| mars-B14 | 0 | 0 | 245,126 |

解释：

- 关闭 cavity filter 后接触方程数量大幅增加；
- 但 accepted candidate 仍为 0；
- 所以 `yaws_cavity_domain_empty` 很高，是候选被大量过滤的症状之一，但不是唯一根因；
- 即使绕开矩形 cavity 过滤，当前候选家族仍然做不出能通过 exact collision 的位姿。

## 下一步建议

### 优先级 1：增加 2 接触 / 逼近第三面候选

当前输入是 `min_contact_faces=3` + `nominal_three_contacts=true`。  
剩余薄板可能是“一个侧壁/已放件侧壁 + 多顶面支撑 + 逼近第三面”的候选，当前生成器只系统寻找两个不平行侧面接触。

建议：

- 为 finished-zero 状态增加 relaxed candidate fallback；
- 允许一个明确侧面接触 + 一个近接触面 + 水平支撑；
- 候选仍用现有精确多边形和 `fits()` 最终验证；
- 不把 relaxed 候选作为最终合法性放宽，只作为搜索候选。

### 优先级 2：增加 1 侧接触 + 多支撑候选

虽然当前 fit 统计里 support 拒绝为 0，但这是因为生成器根本没尝试“无两侧接触”的 pose。  
需要让它先构造这种局部凹腔位姿，再由 exact fit 判断。

### 优先级 3：jupiter/mars 的 incomplete probe

单独增加但不应作为唯一方案。  
可在候选生成器补齐后，对 jupiter/mars 给更大 probe 预算。

## 不建议

- 不建议再直接跑 4 小时同一配置：1 小时已经做了 5~8 倍工作，best 没变。
- 不建议继续调整静态难度权重。
- 不建议把 cavity filter 一关了之：对照实验证明关掉后仍 0 accepted。
- 不建议先做 exact cavity proof。

## 新增诊断输出

`hardest_first_result.json` 新增：

- `type_probe_stats[*].placement_diagnostics`
  - `totals`
  - `by_form`
- `zero_rejections_by_depth_type`
  - 按深度、类型累计所有 finished-zero probe 的原因；
  - 不受 512 条 `zero_event_samples` 样本上限影响。
- `configuration.candidate_rejection_diagnostics=true`

诊断计数器不参与任何候选接受、剪枝或搜索决策。
