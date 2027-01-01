"""Layer-separation check: core must never import pygame or the ui package."""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

CORE_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                        "core")


def test_core_has_no_pygame_or_ui_imports():
    """The pure simulation core must not depend on pygame or ui modules.

    Inputs: none
    Returns: None; asserts forbidden import lines are absent from core/*.py
    """
    forbidden = ("import pygame", "from pygame", "from ui", "import ui")
    for name in sorted(os.listdir(CORE_DIR)):
        if not name.endswith(".py"):
            continue
        text = open(os.path.join(CORE_DIR, name), encoding="utf-8").read()
        for line in text.splitlines():
            stripped = line.strip()
            for bad in forbidden:
                assert not stripped.startswith(bad), f"{name}: {stripped}"


if __name__ == "__main__":
    test_core_has_no_pygame_or_ui_imports()
    print("ok test_core_has_no_pygame_or_ui_imports")
