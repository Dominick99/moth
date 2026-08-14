"""Creation of the PyFlyt-managed PyBullet world."""

import numpy as np
from PyFlyt.core import Aviary


PHYSICS_HZ = 240
CONTROL_HZ = 120
CONTROL_STEP_SECONDS = 1.0 / CONTROL_HZ


def create_world(gui: bool = False) -> Aviary:
    """Create one quadcopter and let PyFlyt own physics and control stepping."""
    return Aviary(
        start_pos=np.array([[0.0, 0.0, 3.0]]),
        start_orn=np.array([[0.0, 0.0, 0.0]]),
        drone_type="quadx",
        drone_options={"drone_model": "primitive_drone", "control_hz": CONTROL_HZ},
        render=gui,
        physics_hz=PHYSICS_HZ,
    )
