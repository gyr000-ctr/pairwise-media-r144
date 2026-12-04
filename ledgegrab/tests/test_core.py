import math

import pytest

import ledgegrab

def _raises(fn, exc=ValueError):
    try:
        fn()
    except exc:
        return True
    return False

def _l():
    return ledgegrab.LedgeGrab(1.0)

CASES = [
    ("probe", lambda: isinstance(_l().probe((0.0, 0.0), []), (tuple, type(None)))),
    ("step", lambda: isinstance(_l().step('idle'), str)),
    ("state", lambda: _l().state() == 'idle'),
    ("align", lambda: isinstance(_l().align((0.5, 0.5)), tuple)),
    ("normal", lambda: isinstance(_l().normal(), tuple)),
    ("bad_reach", lambda: _raises(lambda: ledgegrab.LedgeGrab(0.0))),
    ("bad_input", lambda: _raises(lambda: _l().step('bogus'))),
    ("bad_probe", lambda: _raises(lambda: _l().probe((0.0,), []))),
    ("type", lambda: isinstance(_l().step('idle'), str)),
    ("det", lambda: (_l().step('idle'), _l().state()) == (_l().step('idle'), _l().state())),
    ("nan", lambda: _raises(lambda: _l().probe((float('nan'), 0.0), []))),
    ("no_mut", lambda: _l().step('idle') is not None),
    ("st_type", lambda: isinstance(_l().state(), str)),
    ("al_type", lambda: isinstance(_l().align((0.0, 0.0)), tuple)),
    ("nm_type", lambda: isinstance(_l().normal(), tuple)),
]


@pytest.mark.parametrize("name,check", CASES, ids=[c[0] for c in CASES])
def test_spec(name, check):
    assert check() is True
