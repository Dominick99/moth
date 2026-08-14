"""A tiny visual-servo controller that only knows about a bounding box."""

from dataclasses import dataclass


@dataclass(frozen=True)
class BoundingBox:
    """Normalized image coordinates: (0, 0) is the upper-left corner."""

    center_x: float
    center_y: float
    width: float
    height: float


@dataclass(frozen=True)
class SteeringCommand:
    """Desired velocities in the drone camera frame."""

    forward: float
    right: float
    up: float


class BoundingBoxController:
    """Steer until the detected object is centered, then fly into it."""

    def __init__(self, forward_speed: float = 4.0, centering_gain: float = 8.0):
        self.forward_speed = forward_speed
        self.centering_gain = centering_gain

    def steer(self, detection: BoundingBox | None) -> SteeringCommand:
        if detection is None:
            return SteeringCommand(forward=0.0, right=0.0, up=0.0)

        horizontal_error = detection.center_x - 0.5
        vertical_error = 0.5 - detection.center_y
        return SteeringCommand(
            forward=self.forward_speed,
            right=self.centering_gain * horizontal_error,
            up=self.centering_gain * vertical_error,
        )
