# 10 分钟候选位姿回溯实验报告

## 实验目标

从当前 45/56 件 seed 出发，尝试把缺失的 `mesh-46-main-3` 加入布局，并通过已有配件的候选位姿回溯完成局部重排。

不使用候选数量上限。每次局部搜索给 `--backtrack-seconds` 预算，候选生成使用持久化游标，按批续生成。

## 总耗时

- 双邻件扫描：约 114.2 s，300 个盒子 pair
- 三邻件扫描：约 480.7 s，1189 个盒子 triple
- 合计：约 594.8 s
- 没有启动 exact proof。

## 结果

### 双邻件

- attempts：300
- found：0
- timed_out attempts：14
- candidate trials 总数：418
- best partial 分布：43 件 253，44 件 32，45 件 15

没有找到完整修复。

目录：

`runs/backtrack-10m-pairs-20261201-025745/`

### 三邻件

- attempts：1189
- found：0
- timed_out attempts：218
- candidate trials 总数：2089
- best partial 分布：42 件 971，44 件 170，45 件 48

没有找到完整修复。

目录：

`runs/backtrack-10m-triples-20261201-030030/`

## 解释

- 双邻件 300 个组合全部扫描完。
- 三邻件 2300 个组合中扫描了 1189 个，被 480 秒预算截断；剩余 triple 没有再跑。
- 所有尝试中，目标 `mesh-46-main-3` 都没有得到完整的“目标放入 + 所有释放件重插”结果。
- `best_partial_parts=45` 不代表从 45 件提升到 45 件以上；它表示固定基座加目标/部分释放件后的中间状态，仍有释放件没有重插完成。
- 很多尝试的 candidate trials 很小，说明主要限制是目标件/释放件候选生成本身，而不是回溯循环执行不够。

## 结论

10 分钟内的 1489 个局部释放组合没有把 45/56 件 seed 推进到 46 件。

这不是回溯搜索崩溃，也不是 exact proof 卡死：

- 程序正常执行；
- 候选生成和回溯都有实际计数；
- 没有产生错误布局；
- 只是当前目标 `mesh-46-main-3` + 只释放 2~3 个盒子这个邻域内，没有找到完整修复。

下一步应该：

1. 换更小的缺失目标先尝试；
2. 释放对象不只限制盒子，也包含大板件/环；
3. 自动选择局部邻域，而不是全局遍历盒子组合；
4. 对目标 `mesh-46-main-3` 尝试更大的释放集合或换一个 seed。

## 产物

- 双邻件控制器：`runs/backtrack-10m-pairs-20261201-025745/controller.py`
- 双邻件汇总：`runs/backtrack-10m-pairs-20261201-025745/summary.json`
- 三邻件控制器：`runs/backtrack-10m-triples-20261201-030030/controller.py`
- 三邻件汇总：`runs/backtrack-10m-triples-20261201-030030/summary.json`
