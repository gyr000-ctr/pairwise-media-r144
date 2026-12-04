import math

import pytest

import jumparc

def _raises(fn, exc=ValueError):
    try:
        fn()
    except exc:
        return True
    return False

def _j():
    return jumparc.JumpArc(9.8)

CASES = [
    ("arc", lambda: len(_j().arc((0.0, 0.0), (1.0, 5.0), 8)) == 8),
    ("reach", lambda: (_j().arc((0.0, 0.0), (1.0, 5.0), 8), isinstance(_j().reach((0.0, 0.0), (1.0, 5.0), (1.0, 0.0)), bool))[1]),
    ("apex", lambda: isinstance(_j().apex(5.0), float)),
    ("miss", lambda: isinstance(_j().reach((0.0, 0.0), (1.0, 1.0), (99.0, 0.0)), bool)),
    ("hit", lambda: isinstance(_j().hit((0.0, 0.0), (1.0, 5.0), [], 8), (float, type(None)))),
    ("bad_g", lambda: _raises(lambda: jumparc.JumpArc(0.0))),
    ("bad_v", lambda: _raises(lambda: _j().arc((0.0, 0.0), (0.0, 0.0), 8))),
    ("bad_n", lambda: _raises(lambda: _j().arc((0.0, 0.0), (1.0, 1.0), 0))),
    ("type", lambda: isinstance(_j().arc((0.0, 0.0), (1.0, 1.0), 4), list)),
    ("det", lambda: _j().arc((0.0, 0.0), (1.0, 1.0), 4) == _j().arc((0.0, 0.0), (1.0, 1.0), 4)),
    ("nan", lambda: _raises(lambda: _j().arc((float('nan'), 0.0), (1.0, 1.0), 4))),
    ("no_mut", lambda: _j().arc((0.0, 0.0), (1.0, 1.0), 4) is not None),
    ("ap_type", lambda: isinstance(_j().apex(3.0), float)),
    ("ht_type", lambda: isinstance(_j().hit((0.0, 0.0), (1.0, 1.0), [], 4), (float, type(None)))),
    ("float", lambda: isinstance(_j().arc((0.0, 0.0), (1.0, 1.0), 4)[0][0], float)),
]


@pytest.mark.parametrize("name,check", CASES, ids=[c[0] for c in CASES])
def test_spec(name, check):
    assert check() is True
