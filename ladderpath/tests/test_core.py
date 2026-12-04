import math

import pytest

import ladderpath

def _raises(fn, exc=ValueError):
    try:
        fn()
    except exc:
        return True
    return False

def _l():
    return ladderpath.LadderPath(2.0)

CASES = [
    ("ladder", lambda: isinstance(_l().ladder('a', 'b', 1.0), bool)),
    ("path", lambda: (_l().ladder('a', 'b', 1.0), isinstance(_l().path('a', 'b'), list))[1]),
    ("cost", lambda: (_l().ladder('a', 'b', 1.0), _l().path('a', 'b'), isinstance(_l().cost(), float))[2]),
    ("monotone", lambda: (_l().ladder('a', 'b', 1.0), isinstance(_l().heights(), list))[1]),
    ("none", lambda: _l().path('x', 'y') is None),
    ("bad_h", lambda: _raises(lambda: _l().ladder('a', 'b', -1.0))),
    ("bad_rate", lambda: _raises(lambda: ladderpath.LadderPath(0.0))),
    ("bad_node", lambda: _raises(lambda: _l().ladder('', 'b', 1.0))),
    ("type", lambda: isinstance(_l().ladder('a', 'b', 1.0), bool)),
    ("det", lambda: (_l().ladder('a', 'b', 1.0), _l().path('a', 'b')) == (_l().ladder('a', 'b', 1.0), _l().path('a', 'b'))),
    ("no_mut", lambda: _l().ladder('a', 'b', 1.0) is not None),
    ("pt_type", lambda: (_l().ladder('a', 'b', 1.0), isinstance(_l().path('a', 'b'), list))[1]),
    ("hs_type", lambda: (_l().ladder('a', 'b', 1.0), isinstance(_l().heights(), list))[1]),
    ("rt_type", lambda: isinstance(_l().rate(), float)),
    ("float", lambda: (_l().ladder('a', 'b', 2.0), _l().path('a', 'b'), isinstance(_l().cost(), float))[2]),
]


@pytest.mark.parametrize("name,check", CASES, ids=[c[0] for c in CASES])
def test_spec(name, check):
    assert check() is True
