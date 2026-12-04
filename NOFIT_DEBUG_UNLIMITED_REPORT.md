# SETI no-fit 门禁 debug 长跑实测

日期：2026-11-29

## 修改

已去掉门禁的 2 秒硬限制并增加 debug 模式：

```text
face-cavity-gpu --nofit-layout-gate <shader> <problem> <checkpoint> \
  [milliseconds] [debug] [case_limit]
```

- `milliseconds=0`：不设单布局时间上限。
- `debug`：只跑 GPU 精确路径，跳过 CPU 对照；输出阶段级耗时和计数到 stderr。
- `case_limit`：限制处理的样本数；本次为 1。
- debug 日志包含：候选线统计、包围盒配对候选、配对可行图、三角枚举、GPU 批处理进度、根过滤、轮廓验证、pair-event 阶段。

编译：

```powershell
D:\msys64\ucrt64\bin\g++.exe -std=c++20 -O3 -DNDEBUG -pthread -static \
  -march=native -flto -o .build-tmp\face-nofit-layout-debug.exe \
  tests\face-cavity-gpu.cpp -ld3d11 -ld3dcompiler -ldxgi
```

本次命令：

```text
.build-tmp/face-nofit-layout-debug.exe --nofit-layout-gate \
  tests/face-nofit-roots-gpu.hlsl \
  runs/seti-scad-direct-20261128-221805/full/input.json \
  runs/seti-cavity-time-budget-ab-20261129-035946/ms-15000/checkpoint.bin \
  0 debug 1
```

完整 debug 日志：

- `runs/seti-nofit-debug-unlimited-full-20261129-121818/debug.log`

## 实测结果

本次进程运行约 **28 分钟后手动停止**，因为已经确认单个 layout 内存在多个 arrangement，且每个 arrangement 都要 20 分钟以上。

### 第一个 arrangement

| 指标 | 结果 |
|---|---:|
| 支持线 | 6,640 |
| 自由空间单元 | 812 |
| 候选构建总耗时 | 24.10 s |
| 配对可行边 | 1,217,603 |
| 三角候选总数 | **250,190,547** |
| 三角候选构建 + 拷贝 | 24.56 s |
| GPU 求根/精确验证阶段 | 约 1,308.5 s |
| 三角提交数 | 250,190,547 |
| 盒外根排除 | 99,579,304 |
| 自由空间外根排除 | 168,194,375 |
| 轮廓验证角度数 | 1,396,852 |
| pair-event 候选角 | 1,252,210 |
| pair-event 阶段耗时 | 5.61 s |
| pair 角验证 | 约 6.7 s |
| **arrangement 总计** | **1,344,912 ms ≈ 22.42 min** |
| arrangement 结论 | **excluded（1）** |

关键日志：

```text
triple-build complete candidates=250190547 total_elapsed=24101.9 ms
triple verify loop finished batches=7636 submitted=250190547 angles_checked=1113754
pair-event stage done roots=1252210 elapsed=1338191.1 ms
arrangement done result=1 lines=6640 angles_checked=1396852 elapsed=1344912.4 ms
```

这说明：**单个 arrangement 的精确排除本身要 22.4 分钟**。不是求根慢；瓶颈是 2.5 亿个三角候选的 GPU 批处理、根解包和约 140 万次真实轮廓验证。

### 第二个 arrangement

第一个 arrangement 排除后，同一 layout 马上开始第二个 arrangement：

| 指标 | 结果 |
|---|---:|
| 支持线 | 6,608 |
| 自由空间单元 | 1,094 |
| 候选构建耗时 | 30.91 s |
| 三角候选总数 | **245,538,256** |
| 停止时已提交三角 | 37,224,448 |
| 停止时该 arrangement 已耗时 | 340.7 s |
| 停止时累计轮廓验证角 | 1,729,025 |

按该阶段实际吞吐约 **10.9 万三角/秒** 外推，第二个 arrangement 还需要约 **31–32 分钟**；第二个 arrangement 完成时，单 layout 至少约 **55–60 分钟**。而该 layout 是否还有更多 arrangement 尚未观测完。

## 结论

1. 2 秒门禁确实严重早停：实际单个 arrangement 需要约 **22.4 分钟**，单个 layout 至少需要 **约 1 小时**量级。
2. 当前候选规模仍然不可接受：一个 arrangement 约 2.45–2.50 亿个三角候选，需要 1,300 秒以上 GPU 路径处理。
3. 精确路径仍然正确工作：第一个 arrangement 在 22.4 分钟后得到 `excluded`，不是超时未判定。
4. 现在启动 8 小时长跑仍不划算：仅完成一个 layout 的多个 arrangement 就可能消耗约 1 小时；8 小时可能只能完成少量布局判定，无法支撑搜索深度提升。
5. 下一轮优化重点应是把三角候选从“亿级”降一到两个数量级，优先按自由空间局部单元/角域分组流式处理，而不是继续加大 GPU 批量或单纯延长预算。
