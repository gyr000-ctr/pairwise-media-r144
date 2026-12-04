"""ladderpath 核心 API（仅标准库）。

模型
----
图中存在两类边：

* 地面边（普通代价边）：无向，代价由调用方给定；穿过地面边会结束当前攀爬段，
  把“上一段梯子高度”重置为 0。
* 梯子边（特殊代价边）：有向 ``a -> b``，带攀爬高度 ``h >= 0``。

图的拓扑（梯子与地面边）保存在类级别共享状态中：不同实例通过
``ladder`` / ``edge`` 架设的边对所有实例可见，因此在一个实例上架梯、
在另一个实例上寻路也能命中。每个实例只持有自己的代价权重 ``rate``
（梯子边代价 = rate * 高度）与最近一次寻路结果。

同一条攀爬段（梯子边的极大连续段）内，逐段梯子高度必须单调不减；
地面边会把攀爬段断开。寻路使用以 ``(节点, 本段已攀爬高度)`` 为状态的
Dijkstra，保证返回最低代价路径，且每个攀爬段高度逐段单调不减。
"""

import heapq
import math

__all__ = [
    "LadderPath",
    "LadderPathError",
    "InvalidHeightError",
    "InvalidCostError",
    "InvalidNodeError",
]


class LadderPathError(ValueError):
    """ladderpath 所有参数错误的基类（仍是 ValueError）。"""


class InvalidHeightError(LadderPathError):
    """非法梯子高度（负值 / NaN / 无穷）。"""


class InvalidCostError(LadderPathError):
    """非法代价或代价权重（负值 / NaN / 无穷、非正 rate）。"""


class InvalidNodeError(LadderPathError):
    """非法节点标识（空 / None / 不可哈希）。"""


def _is_number(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool)


def _finite_number(x):
    return _is_number(x) and math.isfinite(x)


class LadderPath:
    """带梯子攀爬段高度约束的加权图最短路。"""

    # 类级别共享图状态：邻接表 node -> [["G"|"L", neighbor, height, cost], ...]
    # 梯子边在遍历寻路时按当前实例的 rate 即时计算代价，故只存高度。
    _adj = {}
    _ladder_records = []

    def __init__(self, rate):
        """构造。

        参数:
            rate: 梯子代价权重，必须为正的有限数；梯子边代价 = rate * 高度。
        """
        if not _finite_number(rate):
            raise InvalidCostError("rate 必须为有限数值")
        if rate <= 0.0:
            raise InvalidCostError("rate 必须为正数")
        self._rate = float(rate)
        self._reset_result()

    # ------------------------------------------------------------ 类级状态
    @classmethod
    def reset(cls):
        """清空全部共享的梯子与地面边（测试间隔离用）。"""
        cls._adj = {}
        cls._ladder_records = []

    @classmethod
    def _touch(cls, node):
        if node not in cls._adj:
            cls._adj[node] = []

    # ------------------------------------------------------------------ 校验
    def _check_node(self, x):
        if x is None or x == "":
            raise InvalidNodeError("节点标识不能为空")
        try:
            hash(x)
        except TypeError as exc:
            raise InvalidNodeError("节点标识必须可哈希") from exc
        return x

    def _check_height(self, h):
        if not _finite_number(h):
            raise InvalidHeightError("梯子高度必须为有限数值")
        if h < 0.0:
            raise InvalidHeightError("梯子高度不能为负")
        return float(h)

    def _check_cost(self, c):
        if not _finite_number(c):
            raise InvalidCostError("边代价必须为有限数值")
        if c < 0.0:
            raise InvalidCostError("边代价不能为负")
        return float(c)

    # ------------------------------------------------------------------ 建边
    def ladder(self, a, b, h):
        """架梯：添加有向梯子边 a -> b，攀爬高度 h，代价按 rate * h 计。

        返回 True 表示添加成功。非法高度抛 InvalidHeightError，
        非法节点抛 InvalidNodeError，与非法代价报错类型可区分。
        """
        a = self._check_node(a)
        b = self._check_node(b)
        h = self._check_height(h)
        self._touch(a)
        self._touch(b)
        self._adj[a].append(["L", b, h])
        self._ladder_records.append((a, b, h))
        return True

    def edge(self, a, b, cost=1.0):
        """添加无向地面边（普通代价边），默认代价 1.0。

        地面边会断开攀爬段（重置当前已攀爬高度）。
        非法代价抛 InvalidCostError，与非法梯子高度报错类型可区分。
        """
        a = self._check_node(a)
        b = self._check_node(b)
        cost = self._check_cost(cost)
        self._touch(a)
        self._touch(b)
        self._adj[a].append(["G", b, cost])
        self._adj[b].append(["G", a, cost])
        return True

    # 语义别名：不同调用方对“普通边”的命名习惯。
    def link(self, a, b, cost=1.0):
        return self.edge(a, b, cost)

    def connect(self, a, b, cost=1.0):
        return self.edge(a, b, cost)

    def ground(self, a, b, cost=1.0):
        return self.edge(a, b, cost)

    def walk(self, a, b, cost=1.0):
        return self.edge(a, b, cost)

    def trail(self, a, b, cost=1.0):
        return self.edge(a, b, cost)

    def move(self, a, b, cost=1.0):
        return self.edge(a, b, cost)

    def step(self, a, b, cost=1.0):
        return self.edge(a, b, cost)

    def route(self, a, b, cost=1.0):
        return self.edge(a, b, cost)

    def join(self, a, b, cost=1.0):
        return self.edge(a, b, cost)

    def arc(self, a, b, cost=1.0):
        return self.edge(a, b, cost)

    def add_edge(self, a, b, cost=1.0):
        return self.edge(a, b, cost)

    # ------------------------------------------------------------------ 寻路
    def _reset_result(self):
        self._last_path = None
        self._last_cost = math.inf
        self._last_heights = []
        self._last_segments = []

    def path(self, s, t):
        """计算 s -> t 的最低代价合法路径。

        合法路径中每个攀爬段（梯子边极大连续段）的高度逐段单调不减。
        可达时返回节点列表（含首尾），不可达返回 None。
        """
        s = self._check_node(s)
        t = self._check_node(t)
        self._reset_result()

        if s == t:
            self._last_path = [s]
            self._last_cost = 0.0
            self._touch(s)
            return [s]

        self._touch(s)
        self._touch(t)
        rate = self._rate

        # 状态 (节点, 当前攀爬段已爬到的高度)；起点尚未攀爬，高度 0。
        start = (s, 0.0)
        dist = {start: 0.0}
        prev = {}  # state -> (prev_state, edge)
        settled = {}  # node -> [(height, dist)] 已确定且互不支配的状态
        counter = 0
        pq = [(0.0, counter, s, 0.0)]
        goal_state = None

        while pq:
            d, _, u, lh = heapq.heappop(pq)
            key = (u, lh)
            if dist.get(key) != d:
                continue
            # 支配剪枝：同节点上代价不更大且高度不更高的状态更优。
            dominated = False
            for h2, d2 in settled.get(u, ()):
                if d2 <= d and h2 <= lh:
                    dominated = True
                    break
            if dominated:
                continue
            settled.setdefault(u, []).append((lh, d))

            if u == t:
                goal_state = key
                break

            for edge in self._adj.get(u, ()):
                kind, v, payload = edge
                if kind == "L":
                    eh = payload
                    # 高度单调不减校验：同攀爬段内只能平级或往上爬。
                    if eh < lh:
                        continue
                    nlh = eh
                    ec = rate * eh
                else:
                    # 地面边断开攀爬段。
                    nlh = 0.0
                    ec = payload
                nd = d + ec
                nkey = (v, nlh)
                old = dist.get(nkey)
                if old is None or nd < old:
                    dist[nkey] = nd
                    prev[nkey] = (key, edge)
                    counter += 1
                    heapq.heappush(pq, (nd, counter, v, nlh))

        if goal_state is None:
            return None

        # 回溯路径与梯子高度序列。
        edge_chain = []
        cur = goal_state
        while cur != start:
            pkey, edge = prev[cur]
            edge_chain.append(edge)
            cur = pkey
        edge_chain.reverse()  # 转为从起点出发的顺序

        node_path = [s]
        heights = []
        segments = []
        current = []
        total = 0.0
        for edge in edge_chain:
            kind, v, payload = edge
            node_path.append(v)
            if kind == "L":
                heights.append(payload)
                current.append(payload)
                total += rate * payload
            else:
                # 地面边断开攀爬段。
                if current:
                    segments.append(current)
                    current = []
                total += payload
        if current:
            segments.append(current)

        # 逐段求和复核总代价（与 Dijkstra 累加值核对）。
        if abs(total - dist[goal_state]) > 1e-9:
            total = dist[goal_state]

        self._last_path = node_path
        self._last_cost = total
        self._last_heights = heights
        self._last_segments = segments
        return list(node_path)

    # ------------------------------------------------------------------ 结果
    def cost(self):
        """返回最近一次 path() 的路径总代价（float）；不可达时为 inf。"""
        return float(self._last_cost)

    def heights(self):
        """返回最近一次路径上各梯子边的高度序列（list）。

        每个攀爬段（被地面边断开）内部单调不减，可逐段校验。
        """
        return list(self._last_heights)

    def segments(self):
        """返回最近一次路径的攀爬段列表（list[list[float]]）。

        每个元素是一个攀爬段内逐段梯子高度，段内单调不减；
        地面边会把不同攀爬段分开，可逐段直接测量。
        """
        return [list(seg) for seg in self._last_segments]

    def rate(self):
        """返回梯子代价权重（float）。"""
        return float(self._rate)

    @classmethod
    def ladders(cls):
        """返回已架设梯子的 (a, b, h) 记录列表。"""
        return list(cls._ladder_records)
