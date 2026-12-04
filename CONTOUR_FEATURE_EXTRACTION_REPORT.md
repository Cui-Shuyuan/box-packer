# 轮廓特征解析原型报告

日期：2026-12-03

## 1. 目标

把板件的离散 polygon 轮廓离线解析成：

- 直线段；
- 圆弧段；
- 完整圆；
- 无法稳定归类的局部 polyline。

第一阶段只做离线分析，不替换求解器中的精确碰撞几何。

原始 `outer` / `holes` 仍然是碰撞、边界、支撑面积检查的唯一精确来源；解析出的 features 只用于后续候选位姿生成。

## 2. 工具

```text
tools/extract_contour_features.py
```

用法：

```bash
python3 tools/extract_contour_features.py \
  --input runs/takeover-ab-20261202/anchors_all/input.json \
  --output runs/contour-feature-sweep/v3_features_tol_0.10.json \
  --tolerance 0.10 \
  --min-arc-sweep-deg 2
```

输出 schema：

```text
seti-contour-features/v1
```

每个 ring 输出：

- raw vertices / raw edges；
- line/arc/circle/polyline 特征；
- 每个特征的最大拟合误差；
- 整体压缩率。

## 3. 算法

1. 清理重复点和闭合重复点；
2. 对整环先尝试完整圆拟合；
3. 圆拟合失败后，在最尖的角点处切开；
4. 对开放折线递归拟合：
   - 直线最小二乘；
   - 圆/圆弧最小二乘（Kasa）；
   - 若误差超过容差，在最大残差点继续二分；
5. 拟合误差不只看原始顶点，还对每条原始边做内部采样。  
   这是必要的：矩形四个角都落在同一个外接圆上，只看顶点会错误地把矩形识别成圆。
6. 圆弧记录圆心、半径、起止角、扫角和方向。

## 4. 容差扫描结果

输入：

```text
runs/takeover-ab-20261202/anchors_all/input.json
```

全部 polygon_extrusion 板件合计原始边数：

```text
7333
```

| tolerance | features | lines | arcs | circles | polylines | compression | max_error |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.05 mm | 2292 | 2013 | 257 | 2 | 20 | 3.20x | 0.0499 |
| 0.10 mm | 2015 | 1859 | 134 | 2 | 20 | 3.64x | 0.0996 |
| 0.20 mm | 1791 | 1702 | 67 | 2 | 20 | 4.09x | 0.1997 |
| 0.50 mm | 1389 | 1342 | 29 | 5 | 13 | 5.28x | 0.4922 |

当前建议分析容差：**0.10 mm**。

## 5. 典型零件的压缩结果（0.10 mm）

| 零件 | 原始边数 | 解析后 features |
|---|---:|---:|
| technology-board | 305 | 100 |
| planet-board | 909 | 163 |
| solar-system-jupiter-saturn | 871 + 173 + 73 | 267 + 124 + 49 |
| solar-system-mars | 511 + 108 | 129 + 77 |
| rune-decipher-board | 395 + 408 + 124 | 154 + 253 + 88 |
| starting-player-marker | 360 | 1 circle |
| solar-system-inner | 338 + 103 | 194 + 70 |
| gold-scoring-tiles | 322 | 166 |
| sun | 48 | 1 circle |
| group-player-boards | 4 | 4 lines |
| group-alien-boards | 471 | 85 |
| group-outer-ring-quarters | 1806 + 4 | 86 + 4 |

几个重要验证：

- `starting-player-marker` 和 `sun` 被正确识别为整圆；
- 矩形 `group-player-boards` 被正确识别为 4 条直线，没有再被误判为圆；
- `group-outer-ring-quarters` 从 1806 边压缩到 86 个 features，收益很大。

## 6. 但很多 features 很短

当前 0.10 mm 解析结果里，很多直线/圆弧长度小于 1 mm。它们可能是：

- 细小齿形；
- 装饰细节；
- 圆弧拟合在连接处的微段；
- 布尔运算产生的短边。

如果所有 features 都作为候选接触锚面，数量仍然可能很大。

按 feature 长度过滤后的“潜在候选锚面数”：

| 最小 feature 长度 | 全部板件候选锚面数 |
|---:|---:|
| 0 mm（不过滤） | 2015 |
| ≥1 mm | 906 |
| ≥2 mm | 445 |
| ≥3 mm | 247 |
| ≥5 mm | 102 |

这说明下一步不能把“所有解析特征”都当候选锚面。更合理的策略是：

- 长特征：用于主要侧向接触；
- 短特征：只在局部凹槽、阻碍、贴边时按需启用；
- 极小特征：只参与精确碰撞，不进入全局候选锚面列表。

## 7. 当前实现结论

已经可以做到：

- 把普通轮廓解析成 line/arc/circle；
- 对整圆识别成 `1 center + 1 radius`；
- 矩形正确保留为 4 条直线；
- 对复杂板件得到 3~10 倍以上的特征压缩；
- 最大拟合误差可控在容差内。

但还没有做：

- 将 features 接入 solver 的候选生成；
- 圆弧-墙、圆弧-盒边、圆弧-盒角、圆弧-圆弧接触方程；
- 支撑区域并集判定；
- 多尺度短特征策略；
- 特征链拓扑连续性和最终布局回归。

## 8. 下一步

1. 把 `features` 写入 input JSON；
2. solver 内部保留 raw polygon 用于精确碰撞；
3. 候选生成优先使用长 line/arc features；
4. 对圆/圆弧实现解析接触约束；
5. 短特征只在局部附近作为辅助锚面；
6. 用 SETI 板件做 A/B：比较候选数与搜索深度。

## 9. 产物

```text
tools/extract_contour_features.py
runs/contour-feature-sweep/v3_features_tol_0.10.json
runs/contour-feature-sweep/v3_summary_tol_0.10.json
runs/contour-feature-sweep/v2_features_tol_0.05.json
runs/contour-feature-sweep/v2_features_tol_0.10.json
runs/contour-feature-sweep/v2_features_tol_0.20.json
runs/contour-feature-sweep/v2_features_tol_0.50.json
```

## 10. 候选圆弧过滤（2026-12-03 补充）

并非所有拟合出的 arc 都应作为候选锚面。小倒角/小圆角仍是精确碰撞几何的一部分，但不应进入全局候选生成。

工具新增：

```text
--candidate-arc-min-length-mm 5.0
--candidate-arc-min-radius-mm 1.0
```

输出每个 feature 增加：

```json
"candidate_anchor": true | false
```

SETI tolerance=0.10 结果：

```text
arcs total            = 134
arc candidate anchors = 15
arc exact-only        = 119
```

`candidate_anchor=false` 的 arc 只用于原始 outer/holes 精确碰撞，不参与候选切线/圆心计算。v4 产物：

```text
runs/contour-feature-sweep/v4_features_tol_0.10.json
runs/contour-feature-sweep/v4_summary_tol_0.10.json
```
