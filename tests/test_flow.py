"""End-to-end flow check: the default autonomous run reaches the goal."""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import config
from core.flow import SimSession


def _params(**overrides):
    """Return a copy of config.DEFAULTS with optional overrides.

    Inputs:
        **overrides: parameter names and replacement values
    Returns:
        new parameter dict
    """
    p = dict(config.DEFAULTS)
    p.update(overrides)
    return p


def test_autonomous_default_reaches_goal():
    """Full loop: default parameters reach the goal with no collisions.

    Inputs: none
    Returns: None; asserts final status, goal proximity and zero collisions
    """
    session = SimSession(_params())
    while session.active:
        session.step()
    result = session.summary()
    assert result["status"] == "goal reached"
    assert result["collisions"] == 0
    assert result["pos_err"] < 0.5


if __name__ == "__main__":
    for name, fn in sorted(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
