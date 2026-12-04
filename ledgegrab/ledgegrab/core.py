"""ledgegrab 核心 API（初始未实现，仅标准库）。"""


class LedgeGrab:
    def __init__(self, reach):
        """构造"""
        raise NotImplementedError

    def probe(self, p, walls):
        """探测"""
        raise NotImplementedError

    def step(self, input):
        """状态推进"""
        raise NotImplementedError
