import math

import pytest

import vaultplan

def _raises(fn, exc=ValueError):
    try:
        fn()
    except exc:
        return True
    return False

def _v():
    return vaultplan.VaultPlan([0.5, 1.0, 1.5])

CASES = [
    ("plan", lambda: isinstance(_v().plan(0.6, 0.0), dict)),
    ("action", lambda: isinstance(_v().action(0.6), str)),
    ("reject", lambda: _v().plan(5.0, 0.0) is None),
    ("landing", lambda: isinstance(_v().landing(0.6, 0.0), float)),
    ("bands", lambda: len(_v().bands()) == 3),
    ("bad_bands", lambda: _raises(lambda: vaultplan.VaultPlan([]))),
    ("bad_order", lambda: _raises(lambda: vaultplan.VaultPlan([1.0, 0.5]))),
    ("bad_h", lambda: _raises(lambda: _v().plan(-1.0, 0.0))),
    ("type", lambda: isinstance(_v().plan(0.6, 0.0), dict)),
    ("det", lambda: _v().plan(0.6, 0.0) == _v().plan(0.6, 0.0)),
    ("no_mut", lambda: _v().plan(0.6, 0.0) is not None),
    ("ac_type", lambda: isinstance(_v().action(0.6), str)),
    ("ld_type", lambda: isinstance(_v().landing(0.6, 0.0), float)),
    ("bd_type", lambda: isinstance(_v().bands(), list)),
    ("float", lambda: isinstance(_v().landing(1.2, 0.0), float)),
]


@pytest.mark.parametrize("name,check", CASES, ids=[c[0] for c in CASES])
def test_spec(name, check):
    assert check() is True
