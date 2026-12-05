import os
import sys

import pytest

os.environ["AGIBOT_GDK_INIT_WAIT"] = "0"
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
sys.path.insert(0, os.path.dirname(__file__))

import fake_gdk  # noqa: E402

from agibot_g2 import gdk  # noqa: E402


@pytest.fixture(autouse=True)
def fake():
    fake_gdk.WORLD.reset()
    gdk.reset_for_tests(fake_gdk)
    from agibot_g2 import gripper

    gripper._last_command.clear()
    yield fake_gdk.WORLD
