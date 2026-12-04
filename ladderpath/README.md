# ladderpath

## 题面（可直接粘贴）

梯子路径（攀爬段 + 高度约束 + 代价权重）。约束：必须把梯子作为特殊代价边并做高度单调校验，路径代价与逐段求和 ≤1e-9；攀爬段必须高度单调不减（逐段可测）；同起点终点必须返回最低代价路径（与暴力一致，≤1e-12）；无梯子时必须绕行或不可达（可测）；1 万节点不超过 700 ms；非法梯子高度与非法代价可区分报错。 工作目录为仓库内的 ladderpath/。 验收：cd ladderpath && python -m pytest tests -q。 实现只允许使用 Python 标准库。

## 运行方式

```bash
cd ladderpath && python -m pytest tests -q
```

初始 15 failed（实现前）。仅使用 Python 标准库。

## 字段

- 所属领域：游戏、图形与多媒体
- 子方向：游戏开发
- 任务类型：Bugfix
- 语言/框架：Python 3, pytest
- 环境可复现等级：无外部依赖
