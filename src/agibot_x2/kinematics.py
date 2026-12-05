"""Which embedded kinematics file each X2 variant uses.

The chains in ``urdf/`` come from AgibotTech/agibot_x2_urdf (``make x2-kinematics``).
"""

import os
from typing import Dict, Optional

KINEMATICS_DIR = os.path.join(os.path.dirname(__file__), "urdf")

# Config variant -> kinematics file prefix, or None where the part doesn't exist.
# "ultra": nameplate ends in "X2 Ultra" (description v1.3.0, head yaw only).
# "ultra_n": nameplate ends in "X2 Ultra -N" (v1.4.0, head yaw and pitch).
# "edu": X2 EDU (v1.4.0 body, no head).
VARIANTS: Dict[str, Optional[str]] = {"ultra": "x2_ultra", "ultra_n": "x2_ultra_n", "edu": None}
_BODY = {"ultra": "x2_ultra", "ultra_n": "x2_ultra_n", "edu": "x2_ultra_n"}


def chain_path(variant: str, part: str) -> str:
    if variant not in _BODY:
        raise ValueError(f"variant must be one of {sorted(_BODY)}, got {variant!r}")
    prefix = VARIANTS[variant] if part == "head" else _BODY[variant]
    if prefix is None:
        raise ValueError(f"the X2 {variant} has no {part}")
    return os.path.join(KINEMATICS_DIR, f"{prefix}_{part}.urdf")
