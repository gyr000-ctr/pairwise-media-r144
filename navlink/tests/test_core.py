import math

import pytest

import navlink

def _raises(fn, exc=ValueError):
    try:
        fn()
    except exc:
        return True
    return False

def _n():
    return navlink.NavLink()

CASES = [
    ("link", lambda: isinstance(_n().link('a', 'b', 1.0), bool)),
    ("path", lambda: (_n().link('a', 'b', 1.0), isinstance(_n().path('a', 'b'), list))[1]),
    ("cost", lambda: (_n().link('a', 'b', 1.0), _n().path('a', 'b'), isinstance(_n().cost(), float))[2]),
    ("symmetric", lambda: (_n().link('a', 'b', 1.0), _n().symmetric())[1] is True),
    ("bidir", lambda: (_n().link('a', 'b', 1.0), isinstance(_n().bidirectional(), bool))[1]),
    ("bad_cost", lambda: _raises(lambda: _n().link('a', 'b', -1.0))),
    ("bad_node", lambda: _raises(lambda: _n().link('', 'b', 1.0))),
    ("bad_path", lambda: _raises(lambda: _n().path('zz', 'b'))),
    ("type", lambda: isinstance(_n().link('a', 'b', 1.0), bool)),
    ("det", lambda: (_n().link('a', 'b', 1.0), _n().path('a', 'b')) == (_n().link('a', 'b', 1.0), _n().path('a', 'b'))),
    ("no_mut", lambda: _n().link('a', 'b', 1.0) is not None),
    ("pt_type", lambda: (_n().link('a', 'b', 1.0), isinstance(_n().path('a', 'b'), list))[1]),
    ("cs_type", lambda: (_n().link('a', 'b', 1.0), _n().path('a', 'b'), isinstance(_n().cost(), float))[2]),
    ("sym_type", lambda: (_n().link('a', 'b', 1.0), isinstance(_n().symmetric(), bool))[1]),
    ("float", lambda: (_n().link('a', 'b', 1.5), _n().path('a', 'b'), isinstance(_n().cost(), float))[2]),
]


@pytest.mark.parametrize("name,check", CASES, ids=[c[0] for c in CASES])
def test_spec(name, check):
    assert check() is True
