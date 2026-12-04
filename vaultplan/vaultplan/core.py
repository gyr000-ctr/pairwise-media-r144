"""vaultplan 核心 API（初始未实现，仅标准库）。"""


class VaultPlan:
    def __init__(self, bands):
        """构造"""
        raise NotImplementedError

    def plan(self, h, ground):
        """规划"""
        raise NotImplementedError

    def action(self, h):
        """动作"""
        raise NotImplementedError
