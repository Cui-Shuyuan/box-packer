# SETI no-fit debug 门禁优化第三轮

日期：2026-11-29

## 本轮做了什么

### 1. GPU 侧外轮廓点过滤

上一轮只把移动件内部代表点放到 GPU 位图里过滤。这一轮把：

- 移动件外轮廓点；
- 盒子边界；
- 自由空间保守占用位图；

都打包进 GPU shader。每个根除了检查代表点，还会检查外轮廓点是否可能落在盒子/自由空间内。不合格根不再回传 CPU。

效果非常明显：

| CPU 根拒绝计数 | 第二轮 | 第三轮 |
|---|---:|---:|
| center free-space | 84,073,752 | 1,361,380 |
| 外轮廓 free-space | 18,205,054 | 476,716 |
| 盒外 | 15,821,753 | 148,966 |

也就是 CPU 侧根拒绝数量下降了两个数量级。

### 2. D3D11 批处理资源复用

GPU 批次不再每批重新创建：

- output buffer；
- staging buffer；
- UAV；
- timestamp query。

改为复用最大容量缓存资源，减少每批 D3D 对象创建开销。

### 3. 精确阶段计时拆分

新增并输出：

```text
root_parse_ms
exact_verify_ms
gpu_submit_ms
gpu_readback_ms
```

### 4. solid bounds 复用

`at_angle()` 可以在调用方预计算一次 solid 包围盒，避免每个临界角都重新计算所有 solid 的 bounds。small local shape 测试和完整门禁都已通过。

## 完整 layout 结果

同一个难例、同一检查点、24 线程、完整跑完：

```text
outcome = excluded
arrangements = 3
triples_submitted_to_gpu = 659,715,085
angles_checked_against_polygon = 3,880,488
```

本轮实际完整运行耗时：

- 运行 A：285.82 s
  - `runs/seti-nofit-round3-full-20261129-142944/result.json`
- 运行 B：317.63 s
  - `runs/seti-nofit-round3b-full-20261129-143848/result.json`
- 第二轮基线：283.95 s
  - `runs/seti-nofit-opt2-full-20261129-135643/result.json`

**结论：第三轮没有带来稳定的端到端提速，总耗时目前在 284–318 秒之间波动。**

原因不是外轮廓过滤无效，而是它打到的不是剩余最大瓶颈。

## 当前耗时构成（第三轮运行 B）

| 阶段 | 耗时 |
|---|---:|
| root_parse | 35.4 s |
| exact_verify | **122.7 s** |
| GPU kernel | 20.8 s |
| GPU submit | 2.5 s |
| GPU readback | **41.1 s** |
| 候选构建/其他 | 其余约 95 s |

关键事实：

- CPU 根拒绝已经基本被 GPU 过滤干掉了；
- `root_parse` 仍然有 35 秒，因为 CPU 还要遍历全部 6.6 亿三角的输出槽；
- 真正最大头已经是 `exact_verify`，约 123 秒；
- GPU readback 也达到 41 秒，因为当前输出格式是每三角固定 72 字节，即使没有根也要读回；
- 候选构建仍有约 80 秒。

## 所以下一轮不能继续只堆候选过滤

现在最值得做的是这三项：

### 1. compact GPU root output

当前每个三角候选固定写回 72 字节，即使根数量为 0。

改成 GPU 端 compact 追加：

- 只回传实际存在的根；
- 根记录包含 triple 索引、angle、uncertain 标记；
- CPU 不再遍历 6.6 亿个输出槽。

预期：

- `root_parse_ms` 和 `gpu_readback_ms` 同时大幅下降；
- 整体有机会再省 30–60 秒。

### 2. exact_verify 的几何 BVH/局部自由空间域

当前 exact_verify 是 123 秒，是最大头。

下一步应：

- 预计算 solid BVH；
- 每个角度只检查可能相交的 solid；
- 利用预计算自由空间域限制 at_angle 的起始 q 区域；
- 用更细的局部 Minkowski bbox 过滤。

目标：exact_verify 降到 40–60 秒。

### 3. 按自由空间单元局部枚举候选

当前 6.6 亿三角候选仍然太多。应把候选生成从全局 graph triangle 改成：

```text
每个自由空间单元 -> 局部支持线集合 -> 局部配对图 -> 局部三角
```

目标：候选数下降 2–5 倍。

## 验证

- 完整 layout 正确返回 `excluded`；
- 快速线对事件穷举对照通过；
- 孔洞、凹轮廓、斜放、相切、分裂空腔回归通过；
- `build.ps1 -Fast` 成功；
- `cavity-packer.exe --selftest` 28/28 通过。

## 判断

第三轮把根过滤搬到了 GPU，方向正确，但**总时间没有稳定改善**，因为剩余瓶颈转移到了：

1. 固定格式 root 回传；
2. 123 秒精确轮廓验证；
3. 80 秒候选构建。

下一轮必须做 compact root output + exact verification BVH，而不是继续优化 root 拒绝率。
