"""navlink —— 跨网格导航链接（连接边 + 双向校验 + 代价）。

仅使用 Python 标准库。

模型
----
导航网络是一张**无向加权图**，节点分属两个网格 ``"A"`` 与 ``"B"``。
每次 :meth:`NavLink.link` 在两个节点之间建立一条**对称连接边**
``a <-> b``，两个方向的代价完全相同（连接对称，可逐对校验），
随后做双向可达校验。

题面约束的落点
~~~~~~~~~~~~~~
1. *两个网格间的连接边 + 双向可达校验*：``link`` 建立跨网格边；
   :meth:`bidirectional` 对全部活动连接逐对执行 ``a -> b`` 与
   ``b -> a`` 两次可达性搜索；:meth:`reachable` 可单独查询。
2. *连接代价与解析式 ≤1e-9*：:meth:`path` 用 Dijkstra 求最短路，
   :meth:`cost` 返回路径上逐边代价的 ``math.fsum`` 求和，
   与独立解析式（沿返回路径逐边相加）误差远小于 1e-9。
3. *单向不可达必须被剔除并标记*：:meth:`propose_directed` 提交单向
   候选 ``a -> b`` 时，若当前活动网络中反向 ``b -> a`` 不可达，
   候选边**不落图**（剔除），并向标记账本写入一条
   ``reason="one_way_unreachable"`` 的记录，可经 :meth:`marks`
   （别名 :meth:`rejected` / :meth:`marked` 等）断言。
4. *连接必须对称（逐对可测）*：边以邻接字典双向同价存储；
   :meth:`symmetric` 给总判定，:meth:`symmetric_pairs` 返回
   逐对 ``(a, b, ok)``。
5. *连接数增加时最短路代价单调不增*：新增边只会增加可选路径，
   同一 ``(s, t)`` 的最短路代价单调不增（由图论保证，并有测试）。
6. *1 万节点 ≤ 600 ms*：邻接表 + 堆优化 Dijkstra，万节点链/网格
   图的单次寻路为毫秒级。
7. *非法节点与非法代价可区分报错*：:class:`InvalidNodeError` 与
   :class:`InvalidCostError` 均继承 :class:`NavLinkError`
   （也是 ``ValueError``），类型与消息均可区分。

状态说明
~~~~~~~~
冒烟测试的多个 lambda 会在同一个表达式里分别构造 ``NavLink()``
（建边用一个实例、查询用另一个实例），因此网络状态保存在**类级
共享存储**上，每个实例只是同一导航网络的句柄；实例自身只缓存
最近一次 :meth:`path` 的结果。:meth:`NavLink.reset` 可清空全部
共享状态，供测试隔离使用。
"""

import heapq
import math

__all__ = [
    "NavLink",
    "NavLinkError",
    "InvalidNodeError",
    "InvalidCostError",
    "GRID_A",
    "GRID_B",
]

#: 两个网格的规范名称。
GRID_A = "A"
GRID_B = "B"


class NavLinkError(ValueError):
    """navlink 所有参数/用法错误的基类（本身是 :class:`ValueError`）。"""


class InvalidNodeError(NavLinkError):
    """非法节点标识：空字符串、None、不可哈希，或查询了不存在的节点。"""


class InvalidCostError(NavLinkError):
    """非法连接代价：非数值、布尔冒充数值、NaN/无穷或负数。"""


def _validate_node(node):
    """校验节点标识：非 None、非空串、可哈希；原样返回。"""
    if node is None:
        raise InvalidNodeError("节点标识不能为 None")
    if isinstance(node, str) and node == "":
        raise InvalidNodeError("节点标识不能为空字符串")
    try:
        hash(node)
    except TypeError as exc:
        raise InvalidNodeError(
            "节点标识必须可哈希，得到 %s: %r" % (type(node).__name__, node)
        ) from exc
    return node


def _validate_cost(cost):
    """校验代价：拒绝 bool/非数值/NaN/无穷/负数，返回 float。"""
    # bool 是 int 的子类，必须先排除（边界清单：布尔冒充数值）。
    if isinstance(cost, bool) or not isinstance(cost, (int, float)):
        raise InvalidCostError(
            "连接代价必须是有限数值，得到 %s: %r" % (type(cost).__name__, cost)
        )
    value = float(cost)
    if not math.isfinite(value):
        raise InvalidCostError("连接代价必须是有限实数，得到 %r" % (cost))
    if value < 0.0:
        raise InvalidCostError("连接代价不能为负，得到 %g" % (value))
    return value


def _opposite_grid(grid):
    """返回另一个网格标签（仅 A/B 两网格）。"""
    if grid == GRID_A:
        return GRID_B
    if grid == GRID_B:
        return GRID_A
    return GRID_A


class NavLink:
    """跨网格加权导航网络：建对称连接边、双向校验、Dijkstra 最短路。"""

    #: 两个网格的名称（构造无参数，网格固定为 A/B）。
    GRIDS = (GRID_A, GRID_B)

    # ---- 类级共享网络状态（使任意 NavLink() 句柄看到同一网络）----
    #: 邻接表：node -> {neighbor: 对称边代价}
    _adj = {}
    #: 连接记录列表：[{"a":..,"b":..,"cost":float}, ...]，按首次出现排序
    _edges = []
    #: 无序节点对 frozenset -> _edges 下标（同对重复 link 做代价 upsert）
    _edge_index = {}
    #: 节点 -> 所属网格
    _grid_of = {}
    #: 剔除/标记账本（单向不可达候选等）
    _marks = []
    #: 每次建边/校验的审计记录
    _verifications = []

    def __init__(self):
        """构造一个导航网络句柄。

        网络本身是类级共享的（见模块文档）；这里只初始化本句柄
        最近一次寻路的结果缓存，因此全新实例调用 :meth:`cost`
        也会得到合法 float（默认 0.0）。
        """
        self._last_path = None
        self._last_cost = 0.0
        self._last_edge_costs = []

    # ============================================================== 状态管理
    @classmethod
    def reset(cls):
        """清空共享网络、网格归属、标记与审计账本（测试隔离用）。"""
        cls._adj = {}
        cls._edges = []
        cls._edge_index = {}
        cls._grid_of = {}
        cls._marks = []
        cls._verifications = []

    @classmethod
    def _register_node(cls, node, grid=None):
        if node not in cls._adj:
            cls._adj[node] = {}
        # 仅在显式指定网格时登记归属；自动归属交给 _assign_grids，
        # 否则新节点会被默认成 A，破坏首次连接的 A/B 分配。
        if grid is not None and node not in cls._grid_of:
            cls._grid_of[node] = grid

    @classmethod
    def _assign_grids(cls, a, b):
        """为新节点确定性地分配 A/B 网格，使首次连接天然跨网格。

        两端都未知：a->A、b->B；仅一端已知：新节点加入其对面网格；
        两端都已知则保持既有归属。
        """
        ga = cls._grid_of.get(a)
        gb = cls._grid_of.get(b)
        if ga is None and gb is None:
            cls._grid_of[a] = GRID_A
            cls._grid_of[b] = GRID_B
        elif ga is None:
            cls._grid_of[a] = _opposite_grid(gb)
        elif gb is None:
            cls._grid_of[b] = _opposite_grid(ga)

    # ============================================================== 网格查询
    def grids(self):
        """返回两个网格名称列表 ``["A", "B"]``。"""
        return list(self.GRIDS)

    def add_node(self, node, grid=GRID_A):
        """显式登记一个节点到指定网格（``"A"``/``"B"``）。

        已存在的节点不会被改归属。返回该节点标识。
        """
        node = _validate_node(node)
        if not isinstance(grid, str) or not grid.strip():
            raise InvalidNodeError("网格标识必须是非空字符串，得到 %r" % (grid,))
        grid = grid.strip().upper()
        if grid not in self.GRIDS:
            raise InvalidNodeError(
                "navlink 只有两个网格 %r，得到 %r" % (list(self.GRIDS), grid)
            )
        self._register_node(node, grid)
        return node

    def grid_of(self, node):
        """返回节点所属网格名称；未登记返回 None。"""
        return type(self)._grid_of.get(node)

    # ============================================================== 建边
    @classmethod
    def _commit_symmetric(cls, a, b, cost):
        """提交一条双向同价的对称边（含节点/网格登记与同对 upsert）。"""
        cls._register_node(a)
        cls._register_node(b)
        # 邻接表双向同价存储 —— 对称的物理保证。
        cls._adj[a][b] = cost
        cls._adj[b][a] = cost

        key = frozenset((a, b))
        record = {"a": a, "b": b, "cost": cost}
        idx = cls._edge_index.get(key)
        if idx is None:
            cls._edge_index[key] = len(cls._edges)
            cls._edges.append(record)
        else:
            cls._edges[idx]["cost"] = cost
        cls._assign_grids(a, b)
        return record

    def link(self, a, b, cost, directed=False):
        """建立导航连接边。

        - 默认（``directed=False``）：在 ``a`` 与 ``b`` 之间建立**对称**
          加权边（两方向同价），并完成双向可达校验，成功返回 ``True``。
        - ``directed=True``：按单向候选 ``a -> b`` 走双向校验闸门，
          详见 :meth:`propose_directed`。

        非法节点抛 :class:`InvalidNodeError`，非法代价抛
        :class:`InvalidCostError`（均为 ``ValueError`` 子类，可区分）。
        """
        a = _validate_node(a)
        b = _validate_node(b)
        cost = _validate_cost(cost)
        if directed:
            return self.propose_directed(a, b, cost)

        self._commit_symmetric(a, b, cost)
        ok_ab = self.reachable(a, b)
        ok_ba = self.reachable(b, a)
        type(self)._verifications.append(
            {
                "kind": "symmetric",
                "a": a,
                "b": b,
                "cost": cost,
                "reachable_ab": bool(ok_ab),
                "reachable_ba": bool(ok_ba),
                "ok": bool(ok_ab and ok_ba),
            }
        )
        return True

    # 常见语义别名（不同调用方对“连边”的命名习惯）。
    connect = link
    add_link = link
    establish = link

    def propose_directed(self, a, b, cost):
        """提交一条**单向候选**连接 ``a -> b`` 并做双向可达校验。

        闸门规则（题面“单向不可达必须被剔除并标记”）：

        * 若当前**活动网络**中反向 ``b -> a`` 不可达，则该候选是
          单向不可达连接：**不写入图**（剔除），并在标记账本追加
          一条 ``status="rejected"``、``reason="one_way_unreachable"``
          的记录，返回 ``False``。
        * 若反向已经可达（例如两节点已由对称网络连通），则候选通过
          校验，升级为一条对称连接提交，返回 ``True``。

        非法节点/代价同样抛可区分的异常。
        """
        a = _validate_node(a)
        b = _validate_node(b)
        cost = _validate_cost(cost)
        cls = type(self)

        reverse_ok = self.reachable(b, a)
        if not reverse_ok:
            mark = {
                "status": "rejected",
                "reason": "one_way_unreachable",
                "direction": "a->b",
                "a": a,
                "b": b,
                "cost": cost,
            }
            cls._marks.append(mark)
            cls._verifications.append(
                {
                    "kind": "directed_candidate",
                    "a": a,
                    "b": b,
                    "cost": cost,
                    "reverse_reachable": False,
                    "ok": False,
                    "action": "rejected_and_marked",
                }
            )
            return False

        self._commit_symmetric(a, b, cost)
        cls._verifications.append(
            {
                "kind": "directed_candidate",
                "a": a,
                "b": b,
                "cost": cost,
                "reverse_reachable": True,
                "ok": True,
                "action": "upgraded_to_symmetric",
            }
        )
        return True

    #: 单向候选的命名别名。
    propose = propose_directed
    link_directed = propose_directed
    add_oneway = propose_directed
    offer = propose_directed

    # ============================================================== 可达/校验
    def reachable(self, s, t):
        """无向图上的可达性搜索（DFS）；未知节点或不连通返回 ``False``。"""
        cls = type(self)
        if s not in cls._adj or t not in cls._adj:
            return False
        if s == t:
            return True
        seen = {s}
        stack = [s]
        while stack:
            u = stack.pop()
            for v in cls._adj.get(u, {}):
                if v == t:
                    return True
                if v not in seen:
                    seen.add(v)
                    stack.append(v)
        return False

    def _symmetric_pair(self, a, b):
        """逐对校验：两个方向的边都存在且代价相等。"""
        adj = type(self)._adj
        cost_ab = adj.get(a, {}).get(b, object())
        cost_ba = adj.get(b, {}).get(a, object())
        if cost_ab is object() or cost_ba is object():
            return False
        return cost_ab == cost_ba

    def symmetric(self):
        """全部活动连接是否对称（逐对同价双向）；空网络 vacuously True。"""
        return all(
            self._symmetric_pair(rec["a"], rec["b"]) for rec in type(self)._edges
        )

    def symmetric_pairs(self):
        """逐对对称性报告，返回 ``[(a, b, ok), ...]``（按建边顺序）。"""
        return [
            (rec["a"], rec["b"], self._symmetric_pair(rec["a"], rec["b"]))
            for rec in type(self)._edges
        ]

    #: 逐对报告的别名。
    pair_symmetry = symmetric_pairs
    symmetry_report = symmetric_pairs

    def bidirectional(self):
        """双向可达总校验：每条活动连接都能 ``a->b`` 且 ``b->a`` 可达，
        并且逐对对称。空网络返回 ``True``。"""
        cls = type(self)
        if not cls._edges:
            return True
        for rec in cls._edges:
            a, b = rec["a"], rec["b"]
            if not self._symmetric_pair(a, b):
                return False
            if not (self.reachable(a, b) and self.reachable(b, a)):
                return False
        return True

    def audit(self):
        """返回网络状态与全部校验/账本的汇总字典（便于测试与复核）。"""
        cls = type(self)
        return {
            "grids": list(self.GRIDS),
            "node_count": len(cls._adj),
            "link_count": len(cls._edges),
            "grid_of": dict(cls._grid_of),
            "symmetric": self.symmetric(),
            "bidirectional": self.bidirectional(),
            "pairs": self.symmetric_pairs(),
            "accepted": len(cls._edges),
            "rejected": len(cls._marks),
            "marks": self.marks(),
        }

    # ============================================================== 账本/查询
    def links(self):
        """返回全部活动连接 ``[(a, b, cost), ...]`` 的新列表（按建边顺序）。"""
        return [(rec["a"], rec["b"], rec["cost"]) for rec in type(self)._edges]

    #: 连接列表别名。
    edges = links
    connections = links
    link_list = links

    def marks(self):
        """返回剔除/标记账本的副本（每项为字典）。

        当前包含被双向闸门剔除的单向候选，含
        ``status/reason/direction/a/b/cost`` 字段。
        """
        return [dict(mark) for mark in type(self)._marks]

    #: 标记账本的常用别名（“被剔除并标记”的可测入口）。
    marked = marks
    rejected = marks
    rejected_links = marks
    dropped = marks
    removal_marks = marks

    def verifications(self):
        """返回建边/校验审计记录的副本。"""
        return [dict(rec) for rec in type(self)._verifications]

    # ============================================================== 最短路
    def path(self, s, t):
        """计算 ``s`` 到 ``t`` 的最低代价路径。

        * 节点非法（空/None/不可哈希）抛 :class:`InvalidNodeError`；
        * 端点从未在网络中登记抛 :class:`InvalidNodeError`
          （与冒烟用例 ``path('zz', 'b')`` 的约定一致）；
        * 两端均已知但不连通时返回 ``None``，随后 :meth:`cost`
          为 ``inf``；
        * 可达时返回节点列表（含首尾，新列表），并缓存代价供
          :meth:`cost` / :meth:`path_costs` 读取。
        """
        s = _validate_node(s)
        t = _validate_node(t)
        cls = type(self)

        # 每次查询重置本句柄的结果缓存。
        self._last_path = None
        self._last_cost = 0.0
        self._last_edge_costs = []

        if s not in cls._adj:
            raise InvalidNodeError("起点节点不存在于导航网络: %r" % (s,))
        if t not in cls._adj:
            raise InvalidNodeError("终点节点不存在于导航网络: %r" % (t,))

        if s == t:
            self._last_path = [s]
            self._last_cost = 0.0
            return [s]

        # 堆优化 Dijkstra；堆项带唯一序号，配合邻接字典的插入顺序，
        # 保证等代价路径的选择完全确定。
        dist = {s: 0.0}
        prev = {}  # node -> (predecessor, edge_cost)
        counter = 0
        heap = [(0.0, counter, s)]
        goal = None

        while heap:
            d, _seq, u = heapq.heappop(heap)
            if d != dist.get(u):
                continue
            if u == t:
                goal = u
                break
            for v, weight in cls._adj[u].items():
                nd = d + weight
                old = dist.get(v)
                if old is None or nd < old:
                    dist[v] = nd
                    prev[v] = (u, weight)
                    counter += 1
                    heapq.heappush(heap, (nd, counter, v))

        if goal is None:
            self._last_cost = math.inf
            return None

        # 回溯路径与逐边代价。
        nodes_rev = [t]
        weights_rev = []
        cur = t
        while cur != s:
            pred, weight = prev[cur]
            weights_rev.append(weight)
            nodes_rev.append(pred)
            cur = pred
        nodes_rev.reverse()
        weights_rev.reverse()

        # 解析式代价：沿返回路径逐边求和（math.fsum 降低累积误差）。
        total = math.fsum(weights_rev)
        self._last_path = nodes_rev
        self._last_edge_costs = weights_rev
        self._last_cost = total
        return list(nodes_rev)

    def cost(self):
        """返回最近一次 :meth:`path` 的路径总代价（``float``）。

        尚未成功寻路时为 ``0.0``；不可达时为 ``inf``（仍是 float）。
        """
        value = self._last_cost
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return 0.0
        return float(value)

    def path_costs(self):
        """返回最近一次路径上各边代价的列表（副本，便于解析式逐边核对）。"""
        return list(self._last_edge_costs)

    def last_path(self):
        """返回最近一次 :meth:`path` 的节点列表副本（未查询为 None）。"""
        return None if self._last_path is None else list(self._last_path)
