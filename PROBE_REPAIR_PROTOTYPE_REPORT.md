# 局部布局探针 / 单邻件修复原型报告

## 目标

不再把“证明无解”放在搜索热路径，而是实现一个人工设计过程的最小闭环：

1. 读取当前部分布局作为固定 seed；
2. 指定一个未放配件；
3. 在固定 seed 上直接尝试生成候选位姿；
4. 如果没有候选，释放 1 个已有配件后重试；
5. 若目标能够放入，再尝试把释放的配件重新放回；
6. 输出新的局部布局、变更信息和 OpenSCAD 预览。

本原型只做启发式局部尝试，不声称全局完备或不可行证明。所有接受布局仍由现有精确碰撞/边界模型生成。

## 新增程序能力

新增 CLI：

- `--probe-seed FILE`
- `--probe-type ID`
- `--probe-seconds N`
- `--probe-release N`

模式：

- `--probe-seed ...`：对 seed 中缺失类型做直接候选尝试；
- `--probe-seed ... --probe-release 1`：单邻件释放+重插修复；
- `--probe-seed ... --probe-release 2`：双邻件释放扫描；
- `--probe-type ID`：只针对指定缺失配件；
- `--probe-seconds N`：每次局部候选生成的预算。

输出：

- `probe_result.json`
- `probe_repair_result.json`
- `probe_preview.scad`（修复成功时）
- `repaired_poses.json`（人工从结果生成，可继续作为下一次 probe seed）

## 结果 1：固定 seed 直接放置

初始 seed：`runs/seti-scad-direct-20261128-221805/full/poses.json`，43/56 件。

对全部 13 个缺失类型直接做候选生成：

- 全部 `candidate_count = 0`。

说明：当前 43 件 seed 是一个局部死胡同，单纯把剩余件塞进固定空腔不够，必须调整已有配件。

结果目录：

`runs/probe-seed-all-20261201-014951/`

## 结果 2：释放一个邻件后修复成功

目标：`alien-B15`

固定 seed 直接放不下；释放 `outer-ring-B12` 后：

- 目标 `alien-B15` 得到 1 个候选；
- 被释放的 `outer-ring-B12` 被成功重新放回；
- 得到 44/56 件的局部合法布局。

输出：

- `runs/probe-repair-alien-B15-20261201-020833/probe_repair_result.json`
- `runs/probe-repair-alien-B15-20261201-020833/probe_preview.scad`
- `runs/probe-repair-alien-B15-20261201-020833/repaired_poses.json`

随后以 44 件布局为新 seed，继续尝试缺失类型。对另一个 `alien-B15` 做单邻件修复：

- 释放 `outer-ring-B11`；
- 目标 `alien-B15` 得到 1 个候选；
- `outer-ring-B11` 成功重插；
- 得到 45/56 件的局部合法布局。

输出：

- `runs/probe-iter2-20261201-020901/repaired_poses.json`

该 seed 已通过 probe 模式重新载入验证，没有几何/碰撞/数量错误。

## 结果 3：当前单邻件搜索的上限

以 45 件布局为 seed，对剩余 11 个缺失类型继续做单邻件释放扫描：

- 全部未找到“目标放入 + 邻件重插”的完整修复。

对 `mesh-46-main-3` 从 43 件 seed 做了完整双邻件扫描：

- 903 个 pair；
- 部分 pair 能让目标出现候选；
- 但被释放的两个配件无法在该目标布局下全部重插。

对 `gold-B27` 从 45 件 seed 做了完整双邻件扫描：

- 990 个 pair；
- 目标没有出现候选。

结果目录：

- `runs/probe-iter3-20261201-021014/`
- `runs/probe-iter3-pair-gold-20261201-021158/`

结论：单邻件修复已经不是完全死路，但剩余缺口需要更大的邻域，例如：

- 释放 2~4 个互相靠近的配件；
- 按局部空腔/距离选邻域，而不是全组合扫描；
- 允许多步修复和随机重启；
- 对 45 件 seed 做迭代式贪心补全。

## 当前结论

本原型首次让程序执行了“找一个附近配件挪一挪”的人工过程：

- 不是证明；
- 直接在 seed 上试；
- 失败后释放邻件；
- 成功则把邻件放回；
- 得到真实、精确验证的局部修复。

目前从 43/56 推进到 45/56。下一步应把手工调用变成自动迭代，并把邻域选择从“全遍历单件/双件”升级为基于局部空间距离和空腔的 k 邻域修复。
