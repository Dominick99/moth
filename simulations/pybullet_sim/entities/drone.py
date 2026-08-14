"""Adapter between project steering commands and a PyFlyt quadcopter."""

import numpy as np
from PyFlyt.core import Aviary

from steering.bounding_box_controller import SteeringCommand


class Drone:
    """Expose the small interface our simulation needs from a PyFlyt vehicle."""

    INDEX = 0

    def __init__(self, aviary: Aviary):
        self.aviary = aviary
        self.vehicle = aviary.drones[self.INDEX]
        self.body_id = self.vehicle.Id

        # Mode 6 accepts ground-frame vx, vy, yaw-rate, and vertical velocity.
        aviary.set_mode(6)

    def apply(self, command: SteeringCommand) -> None:
        # PyFlyt uses +Y left; our portable command uses positive values for right.
        setpoint = np.array(
            [command.forward, -command.right, 0.0, command.up], dtype=float
        )
        self.aviary.set_setpoint(self.INDEX, setpoint)

    def position(self):
        return tuple(self.vehicle.state[3])
