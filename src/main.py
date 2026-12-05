import asyncio

from viam.module.module import Module

# Importing the models registers them.
from agibot_g2.arm import G2Body, G2Head, G2LeftArm, G2RightArm  # noqa: F401
from agibot_g2.base import G2Base  # noqa: F401
from agibot_g2.camera import G2Camera  # noqa: F401
from agibot_g2.g2 import G2  # noqa: F401
from agibot_g2.gripper import G2LeftGripper, G2RightGripper  # noqa: F401
from agibot_g2.lidar import G2Lidar  # noqa: F401
from agibot_g2.movement_sensor import G2MovementSensor  # noqa: F401

if __name__ == "__main__":
    asyncio.run(Module.run_from_registry())
