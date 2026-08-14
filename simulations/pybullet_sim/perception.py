"""Perfect synthetic object detection for the first prototype."""

import math
import pybullet as bullet

from steering.bounding_box_controller import BoundingBox


class BoundingBoxDetector:
    """Project a target's PyBullet AABB into a forward-facing virtual camera."""

    def __init__(self, client_id: int, horizontal_fov_degrees: float = 90.0):
        self.client_id = client_id
        self.tan_half_fov = math.tan(math.radians(horizontal_fov_degrees) / 2.0)

    def detect(self, observer_id: int, target_id: int) -> BoundingBox | None:
        observer, _ = bullet.getBasePositionAndOrientation(
            observer_id, physicsClientId=self.client_id
        )
        minimum, maximum = bullet.getAABB(target_id, physicsClientId=self.client_id)
        corners = [
            (x, y, z)
            for x in (minimum[0], maximum[0])
            for y in (minimum[1], maximum[1])
            for z in (minimum[2], maximum[2])
        ]
        visible_corners = [corner for corner in corners if corner[0] - observer[0] > 0.05]
        if not visible_corners:
            return None

        projected = []
        for x, y, z in visible_corners:
            image_span = 2.0 * (x - observer[0]) * self.tan_half_fov
            projected.append(
                (
                    0.5 - (y - observer[1]) / image_span,
                    0.5 - (z - observer[2]) / image_span,
                )
            )
        left = min(point[0] for point in projected)
        right = max(point[0] for point in projected)
        top = min(point[1] for point in projected)
        bottom = max(point[1] for point in projected)

        box = BoundingBox(
            center_x=(left + right) / 2.0,
            center_y=(top + bottom) / 2.0,
            width=right - left,
            height=bottom - top,
        )
        if box.center_x + box.width / 2 < 0 or box.center_x - box.width / 2 > 1:
            return None
        if box.center_y + box.height / 2 < 0 or box.center_y - box.height / 2 > 1:
            return None
        return box
