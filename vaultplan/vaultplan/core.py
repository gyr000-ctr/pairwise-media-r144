"""vaultplan 核心 API（仅标准库）。

翻越规划：按障碍高度分档选择翻越动作，并给出解析落点。

- 分档表为严格递增的正实数上界序列，构造时校验；
- 每个高度区间一一对应一个翻越动作；
- 落点由解析式给出（分档上界 + 安全余量），与地面检测一致；
- 高度超出最高分档上界时，plan 拒绝并返回 None（标记拒绝）；
- 非法分档表与非法高度抛出可区分的异常类型（均为 ValueError 子类）。
"""

import bisect
import math

__all__ = [
    "VaultPlan",
    "VaultPlanError",
    "InvalidBandsError",
    "InvalidHeightError",
    "InvalidGroundError",
]


class VaultPlanError(ValueError):
    """vaultplan 错误基类（可按 ValueError 捕获）。"""


class InvalidBandsError(VaultPlanError):
    """分档表非法（空、非正、非有限、非严格递增等）。"""


class InvalidHeightError(VaultPlanError):
    """障碍高度非法（负值、非有限、非数值）或超出分档上限。"""


class InvalidGroundError(VaultPlanError):
    """地面高度非法（非有限数值）。"""


# 动作池：与分档区间一一对应；分档数超出池长时自动扩展唯一名称。
_ACTION_POOL = ("step_over", "vault", "climb", "surmount")

# 落点安全余量：落点 = 地面高度 + 分档上界 + 余量（解析式）。
_LANDING_MARGIN = 0.25


def _is_real(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool)


def _check_height(h):
    if not _is_real(h) or not math.isfinite(h):
        raise InvalidHeightError("非法障碍高度: %r（须为有限实数）" % (h,))
    if h < 0.0:
        raise InvalidHeightError("非法障碍高度: %r（须为非负）" % (h,))
    return float(h)


def _check_ground(ground):
    if not _is_real(ground) or not math.isfinite(ground):
        raise InvalidGroundError("非法地面高度: %r（须为有限实数）" % (ground,))
    return float(ground)


class VaultPlan:
    """按障碍高度分档的翻越规划器。"""

    def __init__(self, bands):
        """构造。bands 为严格递增的正实数上界序列，非法时抛 InvalidBandsError。"""
        if isinstance(bands, (str, bytes)) or not hasattr(bands, "__iter__"):
            raise InvalidBandsError("非法分档表: %r（须为实数序列）" % (bands,))
        bands = list(bands)
        if not bands:
            raise InvalidBandsError("非法分档表: 不能为空")
        for b in bands:
            if not _is_real(b) or not math.isfinite(b) or b <= 0.0:
                raise InvalidBandsError(
                    "非法分档表: 分档上界须为正有限实数, 得到 %r" % (b,))
        for prev, cur in zip(bands, bands[1:]):
            if not cur > prev:
                raise InvalidBandsError(
                    "非法分档表: 必须严格递增, %r 不在 %r 之后" % (cur, prev))
        self._bands = tuple(float(b) for b in bands)
        self._actions = tuple(
            _ACTION_POOL[i] if i < len(_ACTION_POOL)
            else "%s_%d" % (_ACTION_POOL[-1], i)
            for i in range(len(self._bands))
        )
        # 每个分档的解析翻越距离（上界 + 安全余量）。
        self._distances = tuple(b + _LANDING_MARGIN for b in self._bands)

    def _band_index(self, h):
        """高度所属分档下标；超出上限返回 None。边界解析式精确（bisect）。"""
        i = bisect.bisect_left(self._bands, h)
        return i if i < len(self._bands) else None

    def bands(self):
        """返回分档上界列表（副本）。"""
        return list(self._bands)

    def action(self, h):
        """返回高度 h 对应分档的翻越动作（与区间一一对应）。"""
        h = _check_height(h)
        i = self._band_index(h)
        if i is None:
            raise InvalidHeightError(
                "障碍高度 %r 超出分档上限 %r" % (h, self._bands[-1]))
        return self._actions[i]

    def landing(self, h, ground):
        """返回翻越后的解析落点（与地面检测一致）。"""
        h = _check_height(h)
        ground = _check_ground(ground)
        i = self._band_index(h)
        if i is None:
            raise InvalidHeightError(
                "障碍高度 %r 超出分档上限 %r" % (h, self._bands[-1]))
        return float(ground + self._distances[i])

    def plan(self, h, ground):
        """规划一次翻越。

        高度非法抛 InvalidHeightError；高度超出上限时拒绝并返回 None（标记）；
        否则返回包含分档、动作与落点的 dict（纯函数，不修改自身状态）。
        """
        h = _check_height(h)
        ground = _check_ground(ground)
        i = self._band_index(h)
        if i is None:
            return None  # 超出上限：拒绝并标记
        return {
            "height": h,
            "ground": ground,
            "band": i,
            "action": self._actions[i],
            "landing": float(ground + self._distances[i]),
        }
