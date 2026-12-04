"""tests 级 pytest 配置。

NavLink 的网络状态保存在类级共享存储上（仓库自带冒烟用例的元组
表达式会在不同 NavLink() 句柄之间共享建边结果）。这里在每个测试
项前后重置一次共享网络，保证 test_core.py、test_constraints.py 以及
任何同目录测试文件之间互不串扰。
"""

import pytest

import navlink


@pytest.fixture(autouse=True)
def _reset_navlink_shared_state():
    navlink.NavLink.reset()
    yield
    navlink.NavLink.reset()
