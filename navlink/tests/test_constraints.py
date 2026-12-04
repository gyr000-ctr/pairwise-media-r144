"""navlink 题面可测约束的回归测试（仅标准库）。

覆盖题面全部条款：
  1. 两个网格间的连接边 + 双向可达校验；
  2. 连接代价与解析式（沿路径逐边求和 / 独立 Dijkstra）≤ 1e-9；
  3. 单向不可达候选必须被剔除并标记（可测）；
  4. 连接必须对称（逐对可测）；
  5. 连接数增加时最短路代价单调不增；
  6. 1 万节点性能 ≤ 600 ms；
  7. 非法节点与非法代价可区分报错（含 NaN/Inf/bool/类型边界）。

注意：NavLink 的网络状态是类级共享的（冒烟测试的元组表达式会在
不同实例上分别建边/查询），因此本模块每个用例前后都 reset。
"""

import ast
import heapq
import math
import random
import sys
import time
from pathlib import Path

import pytest

import navlink
from navlink import (
    NavLink,
    NavLinkError,
    InvalidNodeError,
    InvalidCostError,
)

CORE_SRC = Path(__file__).resolve().parent.parent / "navlink" / "core.py"


@pytest.fixture(autouse=True)
def _reset_shared_network():
    NavLink.reset()
    yield
    NavLink.reset()


# --------------------------------------------------------------------------- #
# 0. 与仓库自带 15 条冒烟用例相同的“跨实例”写法必须成立
# --------------------------------------------------------------------------- #
def test_smoke_idiom_across_fresh_instances():
    # 与仓库 test_core.py 中完全相同的“元组内分别构造实例”写法：
    # 建边表达式落在一个实例上，查询表达式落在另一个全新实例上，
    # 类级共享网络必须让查询可见。
    assert isinstance(NavLink().link("a", "b", 1.0), bool)
    assert isinstance(
        (NavLink().link("a", "b", 1.0), NavLink().path("a", "b"))[1], list
    )
    p = NavLink().path("a", "b")
    assert p == ["a", "b"]
    assert isinstance(NavLink().cost(), float)
    assert (NavLink().link("a", "b", 1.0), NavLink().symmetric())[1] is True
    assert isinstance(
        (NavLink().link("a", "b", 1.0), NavLink().bidirectional())[1], bool
    )
    # 与 test_core 的 det 用例同构：两个独立构造序列结果相等。
    left = (NavLink().link("a", "b", 1.0), NavLink().path("a", "b"))
    right = (NavLink().link("a", "b", 1.0), NavLink().path("a", "b"))
    assert left == right


# --------------------------------------------------------------------------- #
# 1. 基础 API、类型、确定性
# --------------------------------------------------------------------------- #
def test_basic_types_and_determinism():
    nl = NavLink()
    assert nl.link("a", "b", 1.0) is True
    assert isinstance(nl.path("a", "b"), list)
    assert nl.path("a", "b") == ["a", "b"]
    assert isinstance(nl.cost(), float)
    assert nl.cost() == pytest.approx(1.0, abs=1e-12)
    assert nl.symmetric() is True
    assert nl.bidirectional() is True

    p1, c1 = nl.path("a", "b"), nl.cost()
    p2, c2 = nl.path("a", "b"), nl.cost()
    assert p1 == p2 == ["a", "b"]
    assert c1 == c2


def test_same_node_path_is_zero():
    nl = NavLink()
    nl.link("a", "b", 2.0)
    assert nl.path("a", "a") == ["a"]
    assert nl.cost() == 0.0
    assert nl.path_costs() == []


def test_fresh_handle_cost_is_float_zero():
    # 全新句柄未查询过：cost() 仍是 float（冒烟 cost/cs_type/float 用例）。
    assert isinstance(NavLink().cost(), float)
    assert NavLink().cost() == 0.0


def test_links_and_marks_return_copies():
    nl = NavLink()
    nl.link("a", "b", 1.0)
    recs = nl.links()
    assert recs == [("a", "b", 1.0)]
    recs.append(("x", "y", 9.0))
    assert nl.links() == [("a", "b", 1.0)]

    nl.propose_directed("p", "q", 1.0)
    marks = nl.marks()
    assert len(marks) == 1
    marks[0]["reason"] = "tampered"
    assert nl.marks()[0]["reason"] == "one_way_unreachable"


def test_disconnected_known_nodes_return_none_and_inf_cost():
    nl = NavLink()
    nl.link("c", "e", 1.0)
    nl.link("d", "f", 2.0)
    assert nl.path("c", "d") is None
    assert math.isinf(nl.cost())


# --------------------------------------------------------------------------- #
# 2. 代价与解析式 ≤ 1e-9（独立逐边求和 + 独立 Dijkstra 暴力一致性）
# --------------------------------------------------------------------------- #
def test_chain_cost_matches_analytic_sum():
    nl = NavLink()
    edges = [("a", "b", 1.5), ("b", "c", 2.25), ("c", "d", 0.75)]
    for a, b, w in edges:
        nl.link(a, b, w)
    p = nl.path("a", "d")
    assert p == ["a", "b", "c", "d"]
    # 解析式 1：建边记录里的代价沿返回路径逐边相加。
    weight_of = {}
    for a, b, w in edges:
        weight_of[(a, b)] = w
        weight_of[(b, a)] = w
    analytic = sum(weight_of[(u, v)] for u, v in zip(p, p[1:]))
    assert abs(nl.cost() - analytic) <= 1e-9
    assert abs(nl.cost() - 4.5) <= 1e-9
    # path_costs 与路径逐边一致。
    assert nl.path_costs() == [1.5, 2.25, 0.75]


def _brute_dijkstra(edges, s, t):
    """独立参考实现：朴素邻接表 Dijkstra（不共享任何 navlink 代码）。"""
    adj = {}
    for a, b, w in edges:
        adj.setdefault(a, {}).setdefault(b, []).append(w)
        adj.setdefault(b, {}).setdefault(a, []).append(w)
    if s not in adj or t not in adj:
        return math.inf
    dist = {s: 0.0}
    pq = [(0.0, s)]
    while pq:
        d, u = heapq.heappop(pq)
        if d != dist.get(u):
            continue
        if u == t:
            return d
        for v, ws in adj.get(u, {}).items():
            nd = d + min(ws)
            if nd < dist.get(v, math.inf):
                dist[v] = nd
                heapq.heappush(pq, (nd, v))
    return math.inf


def test_random_graphs_match_brute_force_and_analytic():
    rng = random.Random(20261205)
    for trial in range(120):
        NavLink.reset()
        nl = NavLink()
        n = rng.randint(2, 9)
        nodes = ["n%d" % i for i in range(n)]
        edges = []
        used = set()
        for _ in range(rng.randint(1, n + 3)):
            a, b = rng.sample(nodes, 2)
            key = frozenset((a, b))
            if key in used:
                continue
            used.add(key)
            w = round(rng.uniform(0.1, 9.9), 2)
            nl.link(a, b, w)
            edges.append((a, b, w))
        s, t = rng.sample(sorted({x for e in edges for x in e[:2]}), 2)
        p = nl.path(s, t)
        expected = _brute_dijkstra(edges, s, t)
        if math.isinf(expected):
            assert p is None
            continue
        assert p is not None and p[0] == s and p[-1] == t
        assert abs(nl.cost() - expected) <= 1e-9, (trial, nl.cost(), expected)
        # 返回路径必须由真实连接组成，且逐边求和 == cost（≤1e-9）。
        wmap = {}
        for a, b, w in edges:
            wmap[(a, b)] = w
            wmap[(b, a)] = w
        replay = 0.0
        for u, v in zip(p, p[1:]):
            assert (u, v) in wmap, (trial, p, u, v)
            replay += wmap[(u, v)]
        assert abs(replay - nl.cost()) <= 1e-9


# --------------------------------------------------------------------------- #
# 3. 两个网格 + 跨网格连接 + 双向可达校验
# --------------------------------------------------------------------------- #
def test_two_grids_cross_links_bidirectional():
    nl = NavLink()
    for i in range(4):
        nl.add_node("A%d" % i, "A")
        nl.add_node("B%d" % i, "B")
    # 网格内部边
    for i in range(3):
        nl.link("A%d" % i, "A%d" % (i + 1), 1.0)
        nl.link("B%d" % i, "B%d" % (i + 1), 1.0)
    # 两条跨网格连接
    nl.link("A0", "B0", 2.0)
    nl.link("A3", "B3", 3.0)

    assert nl.grids() == ["A", "B"]
    assert nl.grid_of("A0") == "A"
    assert nl.grid_of("B3") == "B"
    assert nl.bidirectional() is True
    assert nl.symmetric() is True
    # 双向可达（两个方向分别查询）
    assert nl.reachable("A1", "B2") is True
    assert nl.reachable("B2", "A1") is True

    p = nl.path("A1", "B2")
    assert p[0] == "A1" and p[-1] == "B2"
    # 最短解析式：A1->A0(1) + 跨格 A0-B0(2) + B0->B1(1)+B1->B2(1) = 5
    # 备选 A1->A2->A3(2) + 跨格 3 + B3->B2(1) = 6
    assert abs(nl.cost() - 5.0) <= 1e-9, nl.cost()

    # 逐对审计：8 条连接全部对称且双向可达
    pairs = nl.symmetric_pairs()
    assert len(pairs) == 8
    assert all(ok for _, _, ok in pairs)
    audit = nl.audit()
    assert audit["link_count"] == 8
    assert audit["bidirectional"] is True
    assert audit["rejected"] == 0


def test_auto_grid_assignment_makes_first_link_cross_grid():
    NavLink.reset()
    nl = NavLink()
    nl.link("x", "y", 1.0)
    assert nl.grid_of("x") == "A"
    assert nl.grid_of("y") == "B"
    # 链上后续新节点交替归属，保证每条链边都跨网格。
    nl.link("y", "z", 1.0)
    assert nl.grid_of("z") == "A"
    assert nl.bidirectional() is True


# --------------------------------------------------------------------------- #
# 4. 单向不可达：剔除并标记（可测）
# --------------------------------------------------------------------------- #
def test_one_way_unreachable_candidate_rejected_and_marked():
    nl = NavLink()
    # 两个孤立节点：单向候选 x->y 的反向 y->x 在活动网络中不可达。
    result = nl.propose_directed("x", "y", 1.0)
    assert result is False
    # 已剔除：活动连接为空，节点未落图。
    assert nl.links() == []
    assert "x" not in nl._adj and "y" not in nl._adj
    with pytest.raises(InvalidNodeError):
        nl.path("x", "y")
    # 已标记：账本可测，字段完整。
    marks = nl.marks()
    assert len(marks) == 1
    mark = marks[0]
    assert mark["status"] == "rejected"
    assert mark["reason"] == "one_way_unreachable"
    assert mark["direction"] == "a->b"
    assert (mark["a"], mark["b"], mark["cost"]) == ("x", "y", 1.0)
    # 别名入口一致。
    assert nl.rejected() == nl.marks()
    assert nl.marked() == nl.marks()
    assert nl.dropped() == nl.marks()
    # 剔除不影响整体对称/双向判定（空网络 vacuously True）。
    assert nl.symmetric() is True
    assert nl.bidirectional() is True
    assert nl.audit()["rejected"] == 1


def test_directed_candidate_passes_when_reverse_reachable_and_upgrades():
    nl = NavLink()
    nl.link("x", "m", 1.0)
    nl.link("m", "y", 1.0)  # x<->m<->y：反向 y->x 已可达
    assert nl.propose_directed("x", "y", 0.5) is True
    # 候选升级为对称直连并进入活动连接表。
    assert ("x", "y", 0.5) in nl.links()
    assert nl.symmetric() is True
    assert nl.bidirectional() is True
    p = nl.path("x", "y")
    assert p == ["x", "y"]
    assert abs(nl.cost() - 0.5) <= 1e-12


def test_link_directed_keyword_uses_gate():
    nl = NavLink()
    assert nl.link("p", "q", 2.0, directed=True) is False
    assert len(nl.marks()) == 1
    assert nl.link("p", "q", 2.0) is True  # 普通 link 建立对称边
    assert ("p", "q", 2.0) in nl.links()


def test_rejected_candidate_does_not_affect_shortest_path():
    nl = NavLink()
    nl.link("s", "t", 10.0)
    nl.propose_directed("s", "t", 1.0)  # 反向已由对称边可达 -> 升级为捷径
    nl.propose_directed("ghost", "s", 1.0)  # ghost 孤立 -> 剔除标记
    p = nl.path("s", "t")
    assert p == ["s", "t"]
    assert abs(nl.cost() - 1.0) <= 1e-12
    assert len(nl.marks()) == 1
    assert nl.marks()[0]["a"] == "ghost"


# --------------------------------------------------------------------------- #
# 5. 连接对称（逐对可测）
# --------------------------------------------------------------------------- #
def test_all_pairs_symmetric_pairwise():
    nl = NavLink()
    pairs = [("a", "b", 1.0), ("b", "c", 2.0), ("c", "d", 3.0), ("a", "d", 4.0)]
    for a, b, w in pairs:
        assert nl.link(a, b, w) is True
    report = nl.symmetric_pairs()
    assert len(report) == len(pairs)
    for (a, b, ok), (ea, eb, w) in zip(report, pairs):
        assert (a, b) == (ea, eb)
        assert ok is True
        # 逐对核对邻接表：两个方向都存在且代价相等。
        assert nl._adj[a][b] == w
        assert nl._adj[b][a] == w
    assert nl.symmetric() is True
    assert nl.pair_symmetry() == report


def test_relink_same_pair_upserts_cost_keeps_single_connection():
    nl = NavLink()
    nl.link("a", "b", 1.0)
    nl.link("a", "b", 2.5)
    assert nl.links() == [("a", "b", 2.5)]
    assert len(nl.symmetric_pairs()) == 1
    assert nl._adj["a"]["b"] == 2.5
    assert nl._adj["b"]["a"] == 2.5
    assert nl.path("a", "b") == ["a", "b"]
    assert abs(nl.cost() - 2.5) <= 1e-12


# --------------------------------------------------------------------------- #
# 6. 连接数增加 -> 最短路代价单调不增
# --------------------------------------------------------------------------- #
def test_shortest_cost_monotone_nonincreasing_with_more_links():
    nl = NavLink()
    nl.link("s", "a", 10.0)
    nl.link("a", "b", 10.0)
    nl.link("b", "t", 10.0)
    nl.path("s", "t")
    costs = [nl.cost()]
    assert costs[0] == 30.0

    for u, v, w in [("s", "b", 5.0), ("a", "t", 5.0), ("s", "t", 1.0)]:
        nl.link(u, v, w)  # 连接数 +1
        nl.path("s", "t")
        costs.append(nl.cost())

    assert costs == [30.0, 15.0, 15.0, 1.0], costs
    for prev, cur in zip(costs, costs[1:]):
        assert cur <= prev + 1e-12
    assert costs[-1] < costs[0]


def test_random_edge_additions_never_increase_cost():
    rng = random.Random(77)
    for trial in range(60):
        NavLink.reset()
        nl = NavLink()
        # 先建一条 s->...->t 的基础连通路径。
        chain = ["s"] + ["m%d" % i for i in range(rng.randint(1, 5))] + ["t"]
        for u, v in zip(chain, chain[1:]):
            nl.link(u, v, round(rng.uniform(1.0, 5.0), 2))
        nl.path("s", "t")
        prev = nl.cost()
        # 随机追加新连接（可能成为捷径）。
        pool = chain + ["x%d" % i for i in range(4)]
        for _ in range(rng.randint(1, 8)):
            a, b = rng.sample(pool, 2)
            if frozenset((a, b)) in nl._edge_index:
                continue
            nl.link(a, b, round(rng.uniform(0.1, 4.0), 2))
            p = nl.path("s", "t")
            assert p is not None
            cur = nl.cost()
            assert cur <= prev + 1e-9, (trial, prev, cur)
            prev = cur


# --------------------------------------------------------------------------- #
# 7. 性能：1 万节点 ≤ 600 ms
# --------------------------------------------------------------------------- #
def test_10k_node_chain_path_under_600ms():
    nl = NavLink()
    n = 10000
    t0 = time.perf_counter()
    for i in range(n - 1):
        nl.link(i, i + 1, 1.0)
    for i in range(0, n - 2, 3):
        nl.link(i, i + 2, 0.9)  # 额外跨边
    build_ms = (time.perf_counter() - t0) * 1000

    t0 = time.perf_counter()
    p = nl.path(0, n - 1)
    query_ms = (time.perf_counter() - t0) * 1000

    assert p is not None and p[0] == 0 and p[-1] == n - 1
    assert build_ms < 600.0, "build %.1fms" % build_ms
    assert query_ms < 600.0, "query %.1fms" % query_ms
    # 解析核对：捷径使代价低于纯链 9999。
    assert nl.cost() < 9999.0
    replay = sum(nl.path_costs())
    assert abs(replay - nl.cost()) <= 1e-9


def test_10k_node_grid_path_under_600ms():
    nl = NavLink()
    side = 100  # 100x100 = 10000 节点
    n = side * side

    def nid(r, c):
        return r * side + c

    for r in range(side):
        for c in range(side):
            u = nid(r, c)
            if c + 1 < side:
                nl.link(u, nid(r, c + 1), 1.0)
            if r + 1 < side:
                nl.link(u, nid(r + 1, c), 1.0)

    assert len(nl.links()) == 2 * side * (side - 1)
    t0 = time.perf_counter()
    p = nl.path(nid(0, 0), nid(side - 1, side - 1))
    query_ms = (time.perf_counter() - t0) * 1000
    assert p is not None and p[-1] == nid(side - 1, side - 1)
    assert query_ms < 600.0, "grid query %.1fms" % query_ms
    # 曼哈顿最短步数 = 198，每边代价 1。
    assert abs(nl.cost() - (2 * side - 2)) <= 1e-9


# --------------------------------------------------------------------------- #
# 8. 非法节点 / 非法代价：可区分报错
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize(
    "bad_node",
    ["", None, ["not", "hashable"], {"a": 1}],
)
def test_invalid_node_raises_distinct_error(bad_node):
    nl = NavLink()
    with pytest.raises(InvalidNodeError):
        nl.link(bad_node, "b", 1.0)
    # 公共 _raises 以 ValueError 捕获仍然成立。
    with pytest.raises(ValueError):
        nl.link(bad_node, "b", 1.0)


@pytest.mark.parametrize(
    "bad_cost",
    [-1.0, -0.01, -5, float("nan"), float("inf"), -float("inf"),
     "1.0", None, True, False, 1 + 2j, [1.0], object()],
)
def test_invalid_cost_raises_distinct_error(bad_cost):
    nl = NavLink()
    with pytest.raises(InvalidCostError):
        nl.link("a", "b", bad_cost)
    with pytest.raises(ValueError):
        nl.link("a", "b", bad_cost)


def test_unknown_path_node_raises_node_error():
    nl = NavLink()
    nl.link("a", "b", 1.0)
    with pytest.raises(InvalidNodeError):
        nl.path("zz", "b")
    with pytest.raises(InvalidNodeError):
        nl.path("a", "zz")


def test_node_and_cost_errors_are_distinguishable():
    assert InvalidNodeError is not InvalidCostError
    assert issubclass(InvalidNodeError, NavLinkError)
    assert issubclass(InvalidCostError, NavLinkError)
    assert issubclass(NavLinkError, ValueError)
    assert issubclass(InvalidNodeError, ValueError)
    assert issubclass(InvalidCostError, ValueError)

    nl = NavLink()
    with pytest.raises(InvalidNodeError) as ei:
        nl.link("", "b", 1.0)
    assert "节点" in str(ei.value)

    with pytest.raises(InvalidCostError) as ei:
        nl.link("a", "b", -1.0)
    assert "代价" in str(ei.value)

    # 同时非法：先校验节点（参数校验顺序确定）。
    with pytest.raises(InvalidNodeError):
        nl.link("", "b", -1.0)


def test_zero_cost_is_legal():
    nl = NavLink()
    assert nl.link("a", "b", 0.0) is True
    assert nl.path("a", "b") == ["a", "b"]
    assert nl.cost() == 0.0


# --------------------------------------------------------------------------- #
# 9. 实现仅使用 Python 标准库
# --------------------------------------------------------------------------- #
def test_core_uses_only_standard_library():
    tree = ast.parse(CORE_SRC.read_text(encoding="utf-8"))
    imported = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            imported.extend(alias.name.split(".")[0] for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module:
            imported.append(node.module.split(".")[0])
    stdlib = getattr(sys, "stdlib_module_names", None) or {
        "heapq", "math", "sys", "os", "json", "time", "random", "ast",
    }
    assert imported, "core.py 应有导入"
    for name in imported:
        assert name in stdlib, "非标准库导入: %s" % name
