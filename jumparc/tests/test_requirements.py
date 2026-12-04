"""按题面约束编写的验收测试（仅标准库）。"""

import math
import time

import pytest

import jumparc
from jumparc import JumpArc, JumpSequence, GravityError, VelocityError


G = 9.8
ARC = lambda: JumpArc(G)


# 1. 采样点与解析式一致（≤1e-9），顶点高度与解析式一致 ----------------------

def test_arc_matches_analytic_formula():
    ja = ARC()
    p, v, n = (1.5, -2.0), (3.0, 7.5), 20
    pts = ja.arc(p, v, n)
    assert len(pts) == n
    for i, (x, y) in enumerate(pts):
        t = float(i)
        assert x == pytest.approx(p[0] + v[0] * t, abs=1e-12)
        assert y == pytest.approx(p[1] + v[1] * t - 0.5 * G * t * t, abs=1e-9)


def test_arc_with_dt_matches_analytic_formula():
    ja = ARC()
    p, v = (0.0, 0.0), (2.0, 6.0)
    dt = 0.25
    pts = ja.arc(p, v, 13, dt=dt)
    for i, (x, y) in enumerate(pts):
        t = i * dt
        assert x == pytest.approx(v[0] * t, abs=1e-9)
        assert y == pytest.approx(v[1] * t - 0.5 * G * t * t, abs=1e-9)


def test_apex_matches_analytic_formula():
    ja = ARC()
    vy = 12.3
    assert ja.apex(vy) == pytest.approx(vy * vy / (2.0 * G), abs=1e-12)
    # 向量重载
    assert ja.apex((4.0, vy)) == pytest.approx(vy * vy / (2.0 * G), abs=1e-12)
    # 向下跳时顶点增益为 0
    assert ja.apex(-3.0) == 0.0
    t_apex, point = ja.apex_point((0.0, 0.0), (1.0, vy))
    assert t_apex == pytest.approx(vy / G, abs=1e-12)
    assert point[1] == pytest.approx(vy * vy / (2.0 * G), abs=1e-12)
    assert point[0] == pytest.approx(vy / G, abs=1e-12)


def test_sampled_peak_equals_apex():
    ja = ARC()
    v = (0.5, 9.0)
    pts = ja.arc((0.0, 0.0), v, 2000)
    t_apex = v[1] / G
    h = ja.apex(v[1])
    # 顶点时刻处采样插值
    i0 = int(math.floor(t_apex))
    dense = ja.arc((0.0, 0.0), v, 2, dt=t_apex)
    assert dense[1][1] == pytest.approx(h, abs=1e-12)
    assert max(y for _, y in pts) <= h + 1e-9


# 2. 多段跳 + 段间缓存速度（段数与解析式 ≤1e-12） ---------------------------

def test_multi_segment_velocity_cache():
    ja = ARC()
    seq = ja.sequence((0.0, 0.0), (2.0, 8.0))
    seq.jump((0.0, 0.0), 1.0)
    assert seq.segments == 1
    assert seq.velocity == pytest.approx((2.0, 8.0 - G), abs=1e-12)
    # 第二段起跳速度 = 缓存速度 + 冲量
    seq.jump((0.0, 5.0), 1.0)
    assert seq.segments == 2
    assert seq.velocity == pytest.approx((2.0, 8.0 - G + 5.0 - G), abs=1e-12)
    seq.jump((1.0, 0.0), 0.5)
    assert seq.segments == 3

    # 与分段解析式逐一比对
    px, py, vx, vy, t0 = 0.0, 0.0, 2.0, 8.0, 0.0
    for i in range(3):
        dv = ((0.0, 0.0), (0.0, 5.0), (1.0, 0.0))[i]
        T = (1.0, 1.0, 0.5)[i]
        vx += dv[0]
        vy += dv[1]
        t0 += T
        px += vx * T
        py += vy * T - 0.5 * G * T * T
        vy -= G * T
    assert seq.position[0] == pytest.approx(px, abs=1e-12)
    assert seq.position[1] == pytest.approx(py, abs=1e-12)
    assert seq.velocity[0] == pytest.approx(vx, abs=1e-12)
    assert seq.velocity[1] == pytest.approx(vy, abs=1e-12)
    assert seq.time == pytest.approx(2.5, abs=1e-12)


def test_multi_arc_functional_interface():
    ja = ARC()
    seq = ja.multi_arc((0.0, 0.0), (2.0, 8.0),
                       [((0.0, 0.0), 1.0), ((0.0, 5.0), 1.0), ((1.0, 0.0), 0.5)])
    assert isinstance(seq, JumpSequence)
    assert seq.segments == 3
    assert len(seq.boundaries) == 4


# 3. 空中控制：按输入增量修改速度且能量有界（可测） --------------------------

def test_air_control_increment_and_energy_bound():
    ja = ARC()
    v = (3.0, 4.0)  # E = 12.5
    nv = ja.control(v, (1.0, -2.0))
    assert nv == pytest.approx((4.0, 2.0), abs=1e-12)
    # 入参不被修改
    assert v == (3.0, 4.0)
    assert ja.energy(nv) == pytest.approx(0.5 * (16.0 + 4.0), abs=1e-12)

    # 能量上界：超界后方向不变、长度受限
    capped = ja.control(v, (100.0, 0.0), max_energy=12.5)
    assert ja.energy(capped) == pytest.approx(12.5, abs=1e-9)
    # 方向与未受限增量一致
    raw = (103.0, 4.0)
    assert capped[1] / capped[0] == pytest.approx(raw[1] / raw[0], abs=1e-9)

    # 速率上界
    capped2 = ja.control((0.0, 0.0), (3.0, 4.0), max_speed=2.5)
    assert math.hypot(*capped2) == pytest.approx(2.5, abs=1e-9)

    # 界内时不修改
    assert ja.control(v, (0.1, 0.0), max_energy=100.0) == pytest.approx(
        (3.1, 4.0), abs=1e-12)


def test_sequence_steer_is_bounded():
    ja = ARC()
    seq = ja.sequence((0.0, 0.0), (1.0, 1.0))
    seq.steer((50.0, 50.0), max_speed=5.0)
    assert math.hypot(*seq.velocity) <= 5.0 + 1e-12


# 4. 落点预测与采样一致（≤1e-9） ---------------------------------------------

def test_landing_matches_sampling():
    ja = ARC()
    p, v = (1.0, 2.0), (4.0, 10.0)
    landing = ja.land(p, v)
    t = landing.t
    assert t == pytest.approx(2.0 * v[1] / G, abs=1e-12)
    sampled = ja.arc(p, v, 2, dt=t)
    assert landing.point[0] == pytest.approx(sampled[1][0], abs=1e-9)
    assert landing.point[1] == pytest.approx(sampled[1][1], abs=1e-9)
    assert landing.velocity == pytest.approx((v[0], -v[1]), abs=1e-9)
    # 确实回到起点高度
    assert landing.point[1] == pytest.approx(p[1], abs=1e-9)


def test_landing_on_custom_ground():
    ja = ARC()
    landing = ja.land((0.0, 10.0), (2.0, 3.0), ground=0.0)
    t = landing.t
    assert landing.point[1] == pytest.approx(0.0, abs=1e-9)
    assert landing.point[0] == pytest.approx(2.0 * t, abs=1e-9)
    # 高于顶点的地面不可达
    assert ja.land((0.0, 0.0), (1.0, 1.0), ground=99.0) is None


def test_reach_consistency():
    ja = ARC()
    p, v = (0.0, 0.0), (3.0, 9.0)
    pts = ja.arc(p, v, 10)
    for q in pts:
        assert ja.reach(p, v, q) is True
    assert ja.reach(p, v, (99.0, 0.0)) is False


# 5. 障碍求交：首个交点 + 沿墙滑动（可测） -----------------------------------

def test_hit_first_intersection_with_vertical_wall():
    ja = ARC()
    p, v = (0.0, 0.0), (5.0, 12.0)
    # 竖墙 x = 4，y ∈ [0, 20]
    wall = ((4.0, 0.0), (4.0, 20.0))
    h = ja.intersect(p, v, [wall], 20)
    assert h is not None
    assert h.t == pytest.approx(0.8, abs=1e-12)
    assert h.point[0] == pytest.approx(4.0, abs=1e-12)
    assert h.point[1] == pytest.approx(12.0 * 0.8 - 0.5 * G * 0.64, abs=1e-12)
    assert ja.hit(p, v, [wall], 20) == pytest.approx(0.8, abs=1e-12)


def test_hit_returns_first_wall_only():
    ja = ARC()
    p, v = (0.0, 0.0), (5.0, 12.0)
    walls = [((8.0, 0.0), (8.0, 20.0)), ((4.0, 0.0), (4.0, 20.0))]
    h = ja.intersect(p, v, walls, 20)
    assert h.index == 1
    assert h.t == pytest.approx(0.8, abs=1e-12)


def test_hit_none_when_no_obstacle():
    ja = ARC()
    assert ja.hit((0.0, 0.0), (1.0, 5.0), [], 8) is None
    # 墙在弹道窗口之外
    wall = ((100.0, -50.0), (100.0, 50.0))
    assert ja.hit((0.0, 0.0), (1.0, 1.0), [wall], 4) is None
    # 墙段不覆盖弹道高度
    short = ((4.0, 0.0), (4.0, 0.1))
    assert ja.hit((0.0, 0.0), (5.0, 12.0), [short], 20) is None


def test_hit_agrees_with_sampling_window():
    ja = ARC()
    p, v = (0.0, 0.0), (5.0, 12.0)
    wall = ((4.0, 0.0), (4.0, 20.0))
    t = ja.hit(p, v, [wall], 20)
    q = ja.arc(p, v, 2, dt=t)[1]
    assert q[0] == pytest.approx(4.0, abs=1e-9)


def test_wall_slide_removes_normal_velocity():
    ja = ARC()
    p, v = (0.0, 0.0), (5.0, 12.0)
    wall = ((4.0, 0.0), (4.0, 20.0))
    res = ja.slide(p, v, [wall], 20)
    assert res.contacts == 1
    assert len(res.hits) == 1
    # 命中点
    assert res.hits[0].point[0] == pytest.approx(4.0, abs=1e-12)
    # 滑动后速度的法向（x）分量在碰撞瞬间为 0
    vx, vy = res.velocity
    assert vx == pytest.approx(0.0, abs=1e-9)
    # 最终位置在墙上
    assert res.position[0] == pytest.approx(4.0, abs=1e-9)
    # 沿墙继续下落：终点 y 低于碰撞点
    assert res.position[1] < res.hits[0].point[1]
    # 终点与解析自由落体（仅 y）一致
    t_total = 19.0
    t_hit = 0.8
    expect_y = (12.0 * t_hit - 0.5 * G * t_hit ** 2) + (12.0 - G * t_hit) * (
        t_total - t_hit) - 0.5 * G * (t_total - t_hit) ** 2
    assert res.position[1] == pytest.approx(expect_y, abs=1e-9)


def test_slide_two_walls():
    ja = ARC()
    # 先撞竖墙 x=4，切向（y）下滑；再加一面横墙在 y 低处拦截
    p, v = (0.0, 0.0), (5.0, 12.0)
    walls = [((4.0, 0.0), (4.0, 20.0)),
             ((3.0, -20.0), (5.0, -20.0))]
    res = ja.slide(p, v, walls, 40)
    assert res.contacts == 2
    assert res.hits[0].index == 0
    assert res.hits[1].index == 1


# 6. 错误区分：非法重力 vs 非法初速 ------------------------------------------

def test_invalid_gravity_distinguishable():
    for bad in (0.0, -1.0, float("nan"), float("inf")):
        with pytest.raises(GravityError):
            JumpArc(bad)
    with pytest.raises(GravityError):
        JumpArc("heavy")


def test_invalid_velocity_distinguishable():
    ja = ARC()
    for bad in ((0.0, 0.0), (float("nan"), 1.0), (1.0, float("inf"))):
        with pytest.raises(VelocityError):
            ja.arc((0.0, 0.0), bad, 4)
    with pytest.raises(VelocityError):
        ja.arc((0.0, 0.0), (1.0,), 4)
    # 类型层级仍兼容 ValueError
    with pytest.raises(ValueError):
        ja.arc((0.0, 0.0), (0.0, 0.0), 4)
    with pytest.raises(ValueError):
        JumpArc(0.0)


def test_invalid_count():
    ja = ARC()
    with pytest.raises(ValueError):
        ja.arc((0.0, 0.0), (1.0, 1.0), 0)
    with pytest.raises((TypeError, ValueError)):
        ja.arc((0.0, 0.0), (1.0, 1.0), 2.5)


def test_determinism_and_no_mutation():
    ja = ARC()
    a = ja.arc((0.0, 0.0), (1.0, 1.0), 4)
    b = ja.arc((0.0, 0.0), (1.0, 1.0), 4)
    assert a == b
    assert isinstance(a, list)
    assert isinstance(a[0][0], float)


# 7. 性能：1 万次求解 < 700 ms -----------------------------------------------

def test_ten_thousand_solves_under_700ms():
    ja = ARC()
    p, v, walls = (0.0, 0.0), (5.0, 12.0), [
        ((4.0, 0.0), (4.0, 20.0)),
        ((-3.0, -5.0), (9.0, -5.0)),
    ]
    start = time.perf_counter()
    total = 0.0
    for i in range(10000):
        vv = (5.0 + 0.0001 * (i % 7), 12.0)
        pts = ja.arc(p, vv, 8)
        landing = ja.land(p, vv)
        t = ja.hit(p, vv, walls, 8)
        total += pts[3][1] + landing.point[0] + (t or 0.0)
    elapsed_ms = (time.perf_counter() - start) * 1000.0
    assert total > 0.0  # 防止被优化掉
    assert elapsed_ms < 700.0, "1 万次求解耗时 %.1f ms" % elapsed_ms
