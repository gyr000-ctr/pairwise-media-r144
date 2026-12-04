"""navlink 核心 API（初始未实现，仅标准库）。"""


class NavLink:
    def __init__(self,):
        """构造"""
        raise NotImplementedError

    def link(self, a, b, cost):
        """连边"""
        raise NotImplementedError

    def path(self, s, t):
        """最短路"""
        raise NotImplementedError
