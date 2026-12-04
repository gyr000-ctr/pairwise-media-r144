"""ledgegrab 核心 API（攀边：边缘探测 + 手部对齐 + 悬挂状态机，仅标准库）。"""

import math

__all__ = [
    "LedgeGrab",
    "LedgeGrabError",
    "InvalidReachError",
    "InvalidProbeError",
    "InvalidStateError",
]

_STATES = ("idle", "hang", "climb")


class LedgeGrabError(ValueError):
    """ledgegrab 所有非法参数错误的基类（ValueError 子类）。"""


class InvalidReachError(LedgeGrabError):
    """非法探测距离（reach 非正数或非有限值）。"""


class InvalidProbeError(LedgeGrabError):
    """非法探测输入（坐标维度错误、非数值或 NaN/Inf）。"""


class InvalidStateError(LedgeGrabError):
    """非法状态名。"""


def _check_point(p, what="point"):
    try:
        x, y = p
    except (TypeError, ValueError):
        raise InvalidProbeError(
            "%s must be a 2D point (x, y), got %r" % (what, p)
        ) from None
    try:
        x = float(x)
        y = float(y)
    except (TypeError, ValueError):
        raise InvalidProbeError(
            "%s coordinates must be numbers, got %r" % (what, p)
        ) from None
    if not (math.isfinite(x) and math.isfinite(y)):
        raise InvalidProbeError(
            "%s coordinates must be finite, got %r" % (what, p)
        )
    return x, y


def _parse_wall(wall):
    """接受 ((x1, y1), (x2, y2)) 或 (x1, y1, x2, y2) 两种线段表示。"""
    try:
        n = len(wall)
    except TypeError:
        raise InvalidProbeError("wall must be a segment, got %r" % (wall,)) from None
    if n == 2:
        a, b = wall
        ax, ay = _check_point(a, "wall endpoint")
        bx, by = _check_point(b, "wall endpoint")
    elif n == 4:
        ax, ay = _check_point(wall[0:2], "wall endpoint")
        bx, by = _check_point(wall[2:4], "wall endpoint")
    else:
        raise InvalidProbeError("wall must have 2 endpoints, got %r" % (wall,))
    return ax, ay, bx, by


def _closest_on_segment(px, py, ax, ay, bx, by):
    """解析式最近点：投影参数 t 截断到 [0, 1]。"""
    dx = bx - ax
    dy = by - ay
    seg_len2 = dx * dx + dy * dy
    if seg_len2 == 0.0:
        return ax, ay, 0.0
    t = ((px - ax) * dx + (py - ay) * dy) / seg_len2
    if t < 0.0:
        t = 0.0
    elif t > 1.0:
        t = 1.0
    return ax + t * dx, ay + t * dy, t


class LedgeGrab:
    """攀边控制器：探测墙面边缘、对齐手部、维护待机/悬挂/翻上状态机。"""

    def __init__(self, reach):
        """构造。reach 必须为正的有限数，否则抛出 InvalidReachError。"""
        try:
            reach = float(reach)
        except (TypeError, ValueError):
            raise InvalidReachError(
                "reach must be a positive finite number, got %r" % (reach,)
            ) from None
        if not math.isfinite(reach) or reach <= 0.0:
            raise InvalidReachError(
                "reach must be a positive finite number, got %r" % (reach,)
            )
        self._reach = reach
        self._state = "idle"
        self._edge = None
        self._normal = (0.0, 1.0)

    def probe(self, p, walls):
        """探测 reach 范围内最近的墙面边缘点。

        返回边缘点 (x, y)；范围内无边缘时返回 None 并清除悬挂状态。
        p 非法（维度/类型/NaN/Inf）时抛出 InvalidProbeError。
        """
        px, py = _check_point(p, "probe origin")
        best = None
        best_d2 = self._reach * self._reach
        best_nx, best_ny = 0.0, 1.0
        for wall in walls:
            ax, ay, bx, by = _parse_wall(wall)
            cx, cy, _ = _closest_on_segment(px, py, ax, ay, bx, by)
            ox = px - cx
            oy = py - cy
            d2 = ox * ox + oy * oy
            if d2 <= best_d2:
                if d2 > 0.0:
                    inv = 1.0 / math.sqrt(d2)
                    nx, ny = ox * inv, oy * inv
                else:
                    # 点在线段上：取线段的外法线（垂直于墙面）。
                    dx = bx - ax
                    dy = by - ay
                    seg_len = math.hypot(dx, dy)
                    if seg_len > 0.0:
                        nx, ny = -dy / seg_len, dx / seg_len
                    else:
                        nx, ny = 0.0, 1.0
                best = (cx, cy)
                best_d2 = d2
                best_nx, best_ny = nx, ny
        if best is None:
            self._edge = None
            self._normal = (0.0, 1.0)
            if self._state != "idle":
                self._state = "idle"
            return None
        self._edge = best
        self._normal = (best_nx, best_ny)
        return best

    def align(self, p):
        """手部对齐：有边缘时返回解析式边缘点，否则返回目标点本身。"""
        if self._edge is not None:
            return self._edge
        x, y = _check_point(p, "align target")
        return (x, y)

    def normal(self):
        """当前边缘的外法线（与墙面垂直、朝外），无边缘时为默认向上。"""
        return self._normal

    def state(self):
        """当前状态：'idle' / 'hang' / 'climb'。"""
        return self._state

    def step(self, input):
        """状态推进。input 为目标状态名，转换受条件守卫：

        - 'idle'：任何时候都允许；
        - 'hang'：仅当已探测到边缘；
        - 'climb'：仅当当前处于 'hang' 且边缘仍存在；
        - 无边缘时强制回到 'idle'。

        非法状态名抛出 InvalidStateError。返回转换后的状态名。
        """
        if input not in _STATES:
            raise InvalidStateError(
                "unknown state %r, expected one of %r" % (input, _STATES)
            )
        nxt = self._state
        if input == "idle":
            nxt = "idle"
        elif input == "hang":
            if self._edge is not None:
                nxt = "hang"
        elif input == "climb":
            if self._state == "hang" and self._edge is not None:
                nxt = "climb"
        if self._edge is None and nxt != "idle":
            nxt = "idle"
        self._state = nxt
        return nxt
