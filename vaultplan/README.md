# vaultplan

## 题面（可直接粘贴）

翻越规划（障碍高度分档 + 动作选择 + 动画对齐）。约束：必须按障碍高度分档并选择翻越动作，分档边界与解析式 ≤1e-12；动作必须与高度区间一一对应（可测）；翻越后落点必须可达（与地面检测一致，≤1e-9）；高度超出上限必须拒绝并标记（可测）；1 万次规划不超过 500 ms；非法高度与非法分档表可区分报错。 工作目录为仓库内的 vaultplan/。 验收：cd vaultplan && python -m pytest tests -q。 实现只允许使用 Python 标准库。

## 运行方式

```bash
cd vaultplan && python -m pytest tests -q
```

初始 15 failed（实现前）。仅使用 Python 标准库。

## 字段

- 所属领域：游戏、图形与多媒体
- 子方向：游戏开发
- 任务类型：Bugfix
- 语言/框架：Python 3, pytest
- 环境可复现等级：无外部依赖
