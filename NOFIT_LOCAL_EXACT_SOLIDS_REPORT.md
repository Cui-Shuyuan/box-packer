# SETI exact_verify 局部 solids/BVH 优化报告

日期：2026-11-29

## 结论

按 cavity localization 得到的 eroded center domain，把 exact_verify 从“每个 arrangement 的 270 个 solids”缩减到局部 solids，并限制 q 验证域。

完整真实难例（单 sample）：

```text
outcome = excluded
wall_ms = 2,266.3
exact_verify_ms = 314.0
triples_submitted_to_gpu = 7,373,340
gpu_root_records_returned = 225,625
angles_checked_against_polygon = 124,830
cavity_localized_support_lines = 1,080
local_verification_solids = 102
```

结果目录：

- `runs/seti-nofit-local-solids-full-20261129-224941/result.json`
- `runs/seti-nofit-local-solids-full-20261129-224941/debug.log`

## 局部验证 solids

localization helper 现在额外返回：

- moving inscribed center: `center_local`
- moving points max radius: `center_radius`
- eroded free cells 的 bbox: `center_bbox`

只有满足下面条件的 solid 才进入 exact_verify：

```text
solid bbox 与 center_bbox expanded by center_radius 相交
```

安全性：

- 任何合法摆放的 inscribed center 必须位于 eroded center domain；
- 因而在 center_bbox 内；
- moving 任意点距 center 不超过 center_radius；
- 若 solid bbox 距 center_bbox 超过 center_radius，则不可能与 moving part 碰撞。

因此忽略这些远处 solids 不会漏掉碰撞，也不会造成 false excluded。

各 arrangement 的 local solids 数：

| arrangement | 全局 solids | local verification solids |
|---:|---:|---:|
| 1 | 270 | **63** |
| 2 | 270 | **62** |
| 3 | 270 | **102** |

## q 验证域限制

`at_angle` 新增可选参数：

```cpp
const Bounds* center_domain_bbox,
Vec2 center_local
```

对角度 theta：

```text
c_world = q + R(theta) * center_local
c_world must lie in center_domain_bbox
```

因此 q 域被裁剪为：

```text
q in center_domain_bbox - R(theta) * center_local
```

再加少量 guard padding，确保接触边界不会被浮点误裁。

原始 room / moving outer bbox 约束仍然保留，所以 q 域始终是合法 placement 的超集。

## 重建局部 BVH

对局部 verification solids 重新建立：

- `prepared_solid_bounds`
- `SolidBoxIndex`
- `PreparedExactGeometry`
- moving piece 的 prepared Minkowski planes

不再使用全局 270 solids 的索引和 support 数据。

## 性能

相比本地化后的上一版：

| 指标 | 上一版 | 本轮 |
|---|---:|---:|
| exact_verify_ms | 430.5 | **314.0** |
| verification solids | 270 | **63 / 62 / 102** |
| wall_ms | 约 2.25–3.38 s | 约 2.27 s |

本轮 exact_verify 阶段约降低 **27%**。完整 wall 已经进入线程同步/小批量固定开销主导区间，因此端到端提升小于单阶段提升。

## 4 个 captured samples

全部返回 `excluded`：

| case | outcome | wall_ms |
|---:|---|---:|
| 1 | excluded | 2,232.0 |
| 2 | excluded | 2,314.8 |
| 3 | excluded | 2,265.2 |
| 4 | excluded | 2,190.0 |

结果目录：

- `runs/seti-nofit-local-solids-4samples-20261129-225003/result.json`

## 正确性验证

- Positive cavity fixture（6×6 plug 在 6×6 孔中）继续通过；
- Negative fixture（6.1×6 plug）继续 excluded；
- 500 ms 预算 smoke：`unresolved`；
- `build.ps1 -Fast` 成功；
- `cavity-packer.exe --selftest`：28/28 通过；
- 自定义回归 4 项通过；
- 候选数、GPU root records、angles checked 与局部化上一版完全一致。

预算 smoke 结果：

- `runs/seti-nofit-local-solids-budget-20261129-225026/result.json`

## 剩余瓶颈

当前 wall 约 2.2–2.3 s：

| 项目 | 约耗时 |
|---|---:|
| exact_verify | 314 ms |
| pipeline 同步/等待 | 213 ms |
| GPU readback | 174 ms |
| 候选枚举等待 | 143 ms |
| GPU kernel | 119 ms |
| root_parse | 105 ms |

下一步可以：

1. 为单 batch 局部化场景增加同步 fast path，去掉 producer/consumer queue 固定开销；
2. 持久化 verify worker 线程池；
3. 对局部 solids 进一步做 z/slab 级预筛；
4. 继续降低 7.37M 局部 triple 候选。

本轮没有启动 8 小时长跑。
