"""jumparc 核心实现（仅标准库）。

提供二维跳跃弧的解析解：
  * 抛物线采样（arc / position_at / velocity_at）
  * 顶点高度（apex / apex_point）
  * 可达判定（reach）
  * 落点预测（land / landing）
  * 多段跳与段间速度缓存（JumpSequence / multi_arc / chain）
  * 空中控制（control / air_control / steer，能量有界）
  * 障碍求交（hit / intersect / collide，首个交点）
  * 沿墙滑动（slide / wall_slide）

所有运动学量均由解析式直接计算，采样点与解析式之间只有浮点舍入误差。
"""

import math
from collections import namedtuple

__all__ = [
    "JumpArc",
    "JumpSequence",
    "Landing",
    "Hit",
    "Slide",
    "GravityError",
    "VelocityError",
]


class GravityError(ValueError):
    """非法重力（非数值、NaN/Inf 或 g <= 0）。"""


class VelocityError(ValueError):
    """非法初速（非二维有限向量或零向量）。"""


# 结果容器 ------------------------------------------------------------------

Landing = namedtuple("Landing", ["t", "point", "velocity"])
Hit = namedtuple("Hit", ["t", "point", "wall", "index", "normal"])
Slide = namedtuple("Slide", ["hits", "points", "position", "velocity", "contacts"])


# 校验辅助 ------------------------------------------------------------------

def _as_float(x, name, exc=ValueError):
    if isinstance(x, bool) or not isinstance(x, (int, float)):
        raise exc("%s 必须是实数" % name)
    f = float(x)
    if not math.isfinite(f):
        raise exc("%s 必须有限（不能为 NaN/Inf）" % name)
    return f


def _vec2(v, name, exc=ValueError, nonzero=False):
    """把输入校验为有限二维浮点向量。"""
    try:
        if isinstance(v, (str, bytes)) or not hasattr(v, "__len__") or len(v) != 2:
            raise ValueError
        x = float(v[0])
        y = float(v[1])
    except (TypeError, IndexError, ValueError):
        raise exc("%s 必须是长度为 2 的实数向量 (x, y)" % name) from None
    if not (math.isfinite(x) and math.isfinite(y)):
        raise exc("%s 的分量必须有限（不能为 NaN/Inf）" % name)
    if nonzero and x == 0.0 and y == 0.0:
        raise VelocityError("初速度不能为零向量")
    return x, y


def _validate_gravity(g):
    if isinstance(g, bool) or not isinstance(g, (int, float)):
        raise GravityError("重力 g 必须是正实数")
    gf = float(g)
    if math.isnan(gf) or math.isinf(gf) or gf <= 0.0:
        raise GravityError("重力 g 必须为有限正数，收到 %r" % g)
    return gf


def _quadratic_roots(a, b, c):
    """求解 a*t^2 + b*t + c = 0 的实根（自动退化到线性/无解）。"""
    scale = max(1.0, abs(b * b), abs(4.0 * a * c))
    if a == 0.0:
        if b == 0.0:
            return []
        return [-c / b]
    disc = b * b - 4.0 * a * c
    if disc < 0.0:
        if disc >= -1e-12 * scale:  # 数值上的重根
            disc = 0.0
        else:
            return []
    s = math.sqrt(max(0.0, disc))
    return [(-b - s) / (2.0 * a), (-b + s) / (2.0 * a)]


# 主类 ----------------------------------------------------------------------

class JumpArc:
    """给定重力加速度 g（沿 -y 方向）的跳跃弧求解器。"""

    def __init__(self, g):
        self.g = _validate_gravity(g)

    # -- 输入校验 -----------------------------------------------------------

    @staticmethod
    def _point(p):
        return _vec2(p, "position")

    @staticmethod
    def _velocity(v):
        return _vec2(v, "velocity", exc=VelocityError, nonzero=True)

    @staticmethod
    def _count(n):
        if isinstance(n, bool) or not isinstance(n, int):
            raise TypeError("采样数 n 必须是正整数")
        if n < 1:
            raise ValueError("采样数 n 必须 >= 1")
        return n

    def _dt(self, dt):
        d = _as_float(dt, "dt")
        if d <= 0.0:
            raise ValueError("dt 必须为正数")
        return d

    # -- 解析运动学 ---------------------------------------------------------

    def position_at(self, p, v, t):
        """t 时刻位置：r(t) = p + v*t + (0, -g)*t^2/2。"""
        px, py = self._point(p)
        vx, vy = self._velocity(v)
        t = _as_float(t, "t")
        if t < 0.0:
            raise ValueError("时间 t 必须 >= 0")
        return (px + vx * t, py + vy * t - 0.5 * self.g * t * t)

    def velocity_at(self, v, t):
        """t 时刻速度：(vx, vy - g*t)。"""
        vx, vy = self._velocity(v)
        t = _as_float(t, "t")
        if t < 0.0:
            raise ValueError("时间 t 必须 >= 0")
        return (vx, vy - self.g * t)

    def arc(self, p, v, n, dt=1.0):
        """按初速 v 与重力采样 n 个点，时间 t_i = i*dt（i = 0..n-1）。"""
        px, py = self._point(p)
        vx, vy = self._velocity(v)
        n = self._count(n)
        dt = self._dt(dt)
        g = self.g
        half_g = 0.5 * g
        pts = []
        for i in range(n):
            t = i * dt
            pts.append((px + vx * t, py + vy * t - half_g * t * t))
        return pts

    # -- 顶点 ---------------------------------------------------------------

    def apex(self, vy):
        """顶点高度增益 h = vy^2 / (2g)；vy <= 0 时顶点就在起点（返回 0）。

        既接受标量 vy，也接受完整速度向量 (vx, vy)。
        """
        try:
            vy = vy[1]
        except (TypeError, IndexError, KeyError):
            pass
        vy = _as_float(vy, "vy")
        if vy <= 0.0:
            return 0.0
        return vy * vy / (2.0 * self.g)

    def apex_time(self, v):
        """到达顶点的时间 t* = vy / g（vy <= 0 时为 0）。"""
        _, vy = self._velocity(v)
        return vy / self.g if vy > 0.0 else 0.0

    def apex_point(self, p, v):
        """返回 (t_apex, (x_apex, y_apex))。"""
        px, py = self._point(p)
        vx, vy = self._velocity(v)
        t = vy / self.g if vy > 0.0 else 0.0
        return t, (px + vx * t, py + vy * t - 0.5 * self.g * t * t)

    # -- 可达判定 -----------------------------------------------------------

    def reach(self, p, v, target, tol=1e-9):
        """目标点是否落在弹道上（t >= 0），容差随量级缩放。"""
        px, py = self._point(p)
        vx, vy = self._velocity(v)
        tx, ty = _vec2(target, "target")
        g = self.g
        eps = tol * max(1.0, abs(px), abs(py), abs(vx), abs(vy),
                        abs(tx), abs(ty), g)

        if abs(vx) > eps:
            t = (tx - px) / vx
            if t < -tol:
                return False
            if t < 0.0:
                t = 0.0
            y = py + vy * t - 0.5 * g * t * t
            return abs(y - ty) <= eps

        if abs(tx - px) > eps:
            return False
        # vx == 0：解 y 方向二次方程 0.5*g*t^2 - vy*t + (ty-py) = 0
        disc = vy * vy - 2.0 * g * (ty - py)
        if disc < -eps:
            return False
        s = math.sqrt(max(0.0, disc))
        for t in ((vy - s) / g, (vy + s) / g):
            if t >= -tol:
                return True
        return False

    # -- 落点预测 -----------------------------------------------------------

    def land(self, p, v, ground=None):
        """预测首次到达 ground 高度（默认回到起点高度）的落点。

        返回 Landing(t, point, velocity)；无法到达时返回 None。
        与 arc 使用同一解析式，因此在落点时刻的采样完全一致。
        """
        px, py = self._point(p)
        vx, vy = self._velocity(v)
        g = self.g
        if ground is None:
            ground = py
        else:
            ground = _as_float(ground, "ground")

        disc = vy * vy + 2.0 * g * (py - ground)
        if disc < 0.0:
            return None  # 目标高度高于顶点
        s = math.sqrt(max(0.0, disc))
        roots = [(vy - s) / g, (vy + s) / g]
        positive = [t for t in roots if t > 1e-12]
        if positive:
            t = min(positive)
        elif any(t >= 0.0 for t in roots):
            t = 0.0
        else:
            return None
        point = (px + vx * t, py + vy * t - 0.5 * g * t * t)
        return Landing(t, point, (vx, vy - g * t))

    landing = land
    predict_landing = land

    # -- 能量与空中控制 -----------------------------------------------------

    @staticmethod
    def energy(v):
        """单位质量动能 E = |v|^2 / 2。"""
        vx, vy = _vec2(v, "velocity")
        return 0.5 * (vx * vx + vy * vy)

    def control(self, v, dv, max_speed=None, max_energy=None):
        """空中控制：按输入增量直接修改速度 v_new = v + dv。

        max_speed / max_energy 给出可测的能量上界，超界时按方向等比收缩
        （只削长度、不改方向）。返回新速度向量，不修改入参。
        """
        vx, vy = _vec2(v, "velocity")
        dx, dy = _vec2(dv, "dv")
        nx, ny = vx + dx, vy + dy

        limit = None
        if max_energy is not None:
            emax = _as_float(max_energy, "max_energy")
            if emax < 0.0:
                raise ValueError("max_energy 必须 >= 0")
            if emax == 0.0:
                return (0.0, 0.0)
            limit = math.sqrt(2.0 * emax)
        if max_speed is not None:
            smax = _as_float(max_speed, "max_speed")
            if smax < 0.0:
                raise ValueError("max_speed 必须 >= 0")
            limit = smax if limit is None else min(limit, smax)

        if limit is not None:
            speed = math.hypot(nx, ny)
            if speed > limit and speed > 0.0:
                k = limit / speed
                nx, ny = nx * k, ny * k
        return (nx, ny)

    air_control = control
    steer = control

    # -- 多段跳 -------------------------------------------------------------

    def sequence(self, p, v):
        """创建带段间速度缓存的多段跳状态机。"""
        return JumpSequence(self, p, v)

    def multi_arc(self, p, v, jumps, dt=1.0):
        """多段跳函数式接口。

        jumps 为若干 (dv, T) 元组：每段开始时把冲量 dv 叠加到缓存速度上，
        随后以重力弹道飞行 T 秒；段末速度自动缓存为下一段的初速。
        返回推进完成的 JumpSequence（含全部采样点与分段边界）。
        """
        seq = JumpSequence(self, p, v)
        for spec in jumps:
            if len(spec) == 2:
                dv, T = spec
                seq.jump(dv, T, dt=dt)
            else:
                dv, T, samples = spec
                seq.jump(dv, T, samples=samples)
        return seq

    chain = multi_arc

    # -- 障碍求交 -----------------------------------------------------------

    @staticmethod
    def _normalize_walls(walls):
        norm = []
        for idx, w in enumerate(walls):
            try:
                if len(w) == 2 and not isinstance(w[0], (int, float)):
                    ax, ay = _vec2(w[0], "wall[%d].a" % idx)
                    bx, by = _vec2(w[1], "wall[%d].b" % idx)
                elif len(w) == 4:
                    ax, ay = float(w[0]), float(w[1])
                    bx, by = float(w[2]), float(w[3])
                    if not all(math.isfinite(z) for z in (ax, ay, bx, by)):
                        raise ValueError
                else:
                    raise ValueError
            except (TypeError, IndexError, ValueError):
                raise ValueError("墙必须是 ((ax,ay),(bx,by)) 或 (ax,ay,bx,by)") from None
            norm.append(((ax, ay), (bx, by), (bx - ax, by - ay)))
        return norm

    def _intersect_window(self, p, v, walls, T, ignore=()):
        """在时间窗 [0, T] 内求弹道与墙段的首个交点，无则 None。"""
        px, py = p
        vx, vy = v
        g = self.g
        best = None
        eps_t = 1e-12 * max(1.0, abs(T))
        for idx, (a, b, d) in enumerate(walls):
            if idx in ignore:
                continue
            ax, ay = a
            dx, dy = d
            d2 = dx * dx + dy * dy
            if d2 == 0.0:
                continue  # 退化墙段，跳过
            # 直线方程 cross(r(t)-a, d) = 0 → A t^2 + B t + C = 0
            A = 0.5 * g * dx
            B = vx * dy - vy * dx
            C = (px - ax) * dy - (py - ay) * dx
            for t in _quadratic_roots(A, B, C):
                # 仅接受严格正时刻的交点：t=0 贴墙出发不算命中
                if t <= eps_t or t > T + eps_t:
                    continue
                t = min(T, t)
                qx = px + vx * t
                qy = py + vy * t - 0.5 * g * t * t
                s = ((qx - ax) * dx + (qy - ay) * dy) / d2
                eps_s = 1e-12 * max(1.0, abs(d2)) / d2
                if s < -eps_s or s > 1.0 + eps_s:
                    continue
                if best is None or t < best.t:
                    inv = 1.0 / math.sqrt(d2)
                    normal = (-dy * inv, dx * inv)
                    best = Hit(t, (qx, qy), (a, b), idx, normal)
        return best

    def intersect(self, p, v, walls, n, dt=1.0):
        """与 hit 相同的首个交点查询，但返回完整 Hit 信息（含点/墙/法线）。"""
        p = self._point(p)
        v = self._velocity(v)
        n = self._count(n)
        dt = self._dt(dt)
        walls = self._normalize_walls(walls)
        T = (n - 1) * dt
        return self._intersect_window(p, v, walls, T)

    collide = intersect

    def hit(self, p, v, walls, n, dt=1.0):
        """返回首个交点的时刻 t（float）；无障碍命中时返回 None。"""
        result = self.intersect(p, v, walls, n, dt)
        return None if result is None else result.t

    # -- 沿墙滑动 -----------------------------------------------------------

    def slide(self, p, v, walls, n, dt=1.0, max_contacts=8):
        """求交后剔除速度的法向分量，沿墙切线继续滑动。

        递归处理剩余时间窗内的后续碰撞（至多 max_contacts 次）。
        返回 Slide(hits, points, position, velocity, contacts)。
        """
        px, py = self._point(p)
        vx, vy = self._velocity(v)
        n = self._count(n)
        dt = self._dt(dt)
        walls = self._normalize_walls(walls)
        g = self.g
        T = (n - 1) * dt

        points = [(px, py)]
        hits = []
        remain = T
        ignore = set()

        for _ in range(max_contacts):
            hit = self._intersect_window((px, py), (vx, vy), walls, remain, ignore)
            ignore = set()
            if hit is None:
                if remain > 0.0:
                    ex = px + vx * remain
                    ey = py + vy * remain - 0.5 * g * remain * remain
                    px, py = ex, ey
                    vy = vy - g * remain
                    points.append((px, py))
                remain = 0.0
                break

            t = hit.t
            qx, qy = hit.point
            vpx, vpy = vx, vy - g * t
            nx, ny = hit.normal
            if vpx * nx + vpy * ny > 0.0:
                nx, ny = -nx, -ny  # 让法线指向来球一侧
            vn = vpx * nx + vpy * ny
            vx = vpx - vn * nx  # 去掉法向分量 → 切向滑动
            vy = vpy - vn * ny
            px, py = qx, qy
            remain = max(0.0, remain - t)
            hits.append(hit)
            points.append((px, py))
            if remain <= 1e-15:
                break
            ignore = {hit.index}  # 防止在同一面墙上零时间重复命中
        else:
            if remain > 0.0:
                px = px + vx * remain
                py = py + vy * remain - 0.5 * g * remain * remain
                vy = vy - g * remain
                points.append((px, py))

        return Slide(hits, points, (px, py), (vx, vy), len(hits))

    wall_slide = slide

    @staticmethod
    def reflect(v, normal):
        """弹性反射 v' = v - 2(v·n)n（碰撞响应辅助）。"""
        vx, vy = _vec2(v, "velocity")
        nx, ny = _vec2(normal, "normal")
        norm = math.hypot(nx, ny)
        if norm == 0.0:
            raise ValueError("法线不能为零向量")
        nx, ny = nx / norm, ny / norm
        dot = vx * nx + vy * ny
        return (vx - 2.0 * dot * nx, vy - 2.0 * dot * ny)


class JumpSequence:
    """多段跳状态机：段间自动缓存速度与位置。"""

    def __init__(self, arc, p, v):
        if not isinstance(arc, JumpArc):
            raise TypeError("arc 必须是 JumpArc 实例")
        self._arc = arc
        self.px, self.py = arc._point(p)
        self.vx, self.vy = _vec2(v, "velocity", exc=VelocityError, nonzero=True)
        self.time = 0.0
        self.count = 0
        self.boundaries = [(self.px, self.py)]
        self.points = [(self.px, self.py)]

    @property
    def g(self):
        return self._arc.g

    @property
    def position(self):
        return (self.px, self.py)

    @property
    def velocity(self):
        return (self.vx, self.vy)

    @property
    def segments(self):
        return self.count

    def jump(self, dv=(0.0, 0.0), duration=1.0, samples=None, dt=1.0):
        """开始下一段：先叠加冲量 dv，再按弹道飞行 duration 秒。

        段末速度 (vx, vy - g*T) 被缓存，供下一段直接使用。
        返回本段的采样点列表（含段起点）。
        """
        if dv is not None:
            dx, dy = _vec2(dv, "dv")
            self.vx += dx
            self.vy += dy
        T = _as_float(duration, "duration")
        if T < 0.0:
            raise ValueError("duration 必须 >= 0")
        g = self.g
        vx0, vy0 = self.vx, self.vy
        x0, y0 = self.px, self.py

        seg = [(x0, y0)]
        if samples is not None:
            n = JumpArc._count(samples)
            if n > 1:
                for i in range(1, n):
                    ti = T * i / (n - 1)
                    seg.append((x0 + vx0 * ti,
                                y0 + vy0 * ti - 0.5 * g * ti * ti))
        else:
            dt = self._arc._dt(dt)
            steps = int(round(T / dt))
            for i in range(1, steps + 1):
                ti = i * dt
                seg.append((x0 + vx0 * ti,
                            y0 + vy0 * ti - 0.5 * g * ti * ti))
            if steps == 0 or abs(steps * dt - T) > 1e-12 * max(1.0, T):
                if T > 0.0:
                    seg.append((x0 + vx0 * T,
                                y0 + vy0 * T - 0.5 * g * T * T))

        # 解析解推进并缓存段末状态
        self.px = x0 + vx0 * T
        self.py = y0 + vy0 * T - 0.5 * g * T * T
        self.vx = vx0
        self.vy = vy0 - g * T
        self.time += T
        self.count += 1
        self.boundaries.append((self.px, self.py))
        self.points.extend(seg[1:])
        return seg

    def steer(self, dv, max_speed=None, max_energy=None):
        """空中控制：直接修改缓存速度。"""
        nv = self._arc.control((self.vx, self.vy), dv,
                               max_speed=max_speed, max_energy=max_energy)
        self.vx, self.vy = nv
        return nv

    def __len__(self):
        return self.count

    def __repr__(self):
        return "JumpSequence(segments=%d, position=%r, velocity=%r)" % (
            self.count, (self.px, self.py), (self.vx, self.vy))
