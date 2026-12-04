# SETI no-fit compact GPU roots 实测报告

日期：2026-11-29

## 结论

实现了 compact GPU root output，保留 exact prune，完整 layout 正确判定为：

```text
outcome = excluded
arrangements = 3
```

本轮完整运行耗时：

```text
274.81 s ≈ 4.58 min
```

结果目录：

- `runs/seti-nofit-compact-final-full-20261129-152441/result.json`
- `runs/seti-nofit-compact-final-full-20261129-152441/debug.log`

## 实现

### 1. Compact root record

旧路径每个三角槽固定回传 72 字节，即使根数为 0；CPU 要遍历全部 6.6 亿槽。

新路径新增 shader：

- `tests/face-nofit-roots-compact-gpu.hlsl`

每个真实根追加为 24 字节记录：

```text
uint32 flags;
uint32 i;
uint32 j;
uint32 k;
double angle;
```

- GPU 使用 `InterlockedAdd` 写入全局紧凑 buffer；
- CPU 只读取实际存在的根记录；
- 数值不确定的三角只追加一条 `flags=1` 记录，由 CPU 重新调用 `triple_equation` 和 `add_events`；
- 确定性根直接追加 angle，不再逐 lane 扫描固定输出行。

最终：

```text
triples_submitted_to_gpu = 659,715,085
gpu_root_records_returned = 10,527,853
```

约为原始三角槽数量的 **1.6%**。

### 2. 批次增大到 16,384 jobs

compact 路径把 GPU 批大小从 4,096 jobs 提高到 16,384 jobs，减少：

- 每批 counter 读回；
- 每批 staging map；
- 每批 CPU/GPU 同步；
- 每批线程创建。

### 3. D3D 紧凑输出资源复用

缓存：

- compact output buffer；
- compact staging；
- compact counter + counter staging；
- UAV；
- timestamp queries。

## 耗时对比

| 版本 | 完整 layout |
|---|---:|
| 第二轮 | 283.95 s |
| 第三轮 A | 285.82 s |
| 第三轮 B | 317.63 s |
| 本轮 compact | **274.81 s** |

三个 arrangement：

| arrangement | 支持线 | 三角候选 | 耗时 |
|---:|---:|---:|---:|
| 1 | 6,640 | 216,057,342 | 78.08 s |
| 2 | 6,608 | 222,075,742 | 94.48 s |
| 3 | 6,576 | 221,582,001 | 101.32 s |
| 合计 | — | 659,715,085 | **274.81 s** |

## 本轮的稳定收益

| 指标 | 第二轮 | 本轮 |
|---|---:|---:|
| root_parse | 30.25 s | **17.94 s** |
| gpu_readback | 未拆出，第三轮约 33–41 s | **17.96 s** |
| GPU root records | 6.6 亿槽 | **10.53M 条** |

root_parse 下降约 41%，GPU readback 也明显下降。

## 当前瓶颈

本轮完整结果：

```text
exact_verify_ms  = 127,090.7
root_parse_ms    =  17,942.7
gpu_readback_ms  =  17,961.3
gpu_kernel_ms    =  16,457.2
gpu_submit_ms    =   1,602.1
angles_checked   = 4,497,045
```

现在最大头已经非常明确：

1. **exact_verify：127 秒，占约 46%**
2. **候选构建/三角枚举：约 80 秒，占约 29%**
3. GPU kernel：16.5 秒
4. root parse：18 秒
5. readback：18 秒

继续优化 root 输出已经收益有限，下一轮必须打 exact verification 和候选规模。

## 正确性与验证

- 完整 layout 返回 `excluded`；
- `build.ps1 -Fast` 成功；
- `cavity-packer.exe --selftest` 28/28 通过；
- 快速线对事件穷举对照通过；
- 孔洞、凹轮廓、斜放、相切、分裂空腔回归通过。

## 下一轮建议

1. **exact_verify 的 BVH / 自由空间域限制**
   - 当前 4.50M 次真实轮廓检查，127 秒；
   - 目标先降到 60–80 秒。

2. **按自由空间单元局部枚举候选**
   - 当前仍有 6.6 亿候选三角和约 80 秒候选构建；
   - 目标候选下降 2–5 倍。

3. **多 dispatch 一次读回**
   - 目前 compact 路径仍然每个 16,384-job 批读一次 counter 和 output；
   - 可以连续提交多个 dispatch 后再统一 readback，进一步降低 18 秒 readback。
