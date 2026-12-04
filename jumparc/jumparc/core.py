"""jumparc 核心 API（初始未实现，仅标准库）。"""


class JumpArc:
    def __init__(self, g):
        """构造"""
        raise NotImplementedError

    def arc(self, p, v, n):
        """采样"""
        raise NotImplementedError

    def reach(self, p, v, target):
        """可达"""
        raise NotImplementedError
