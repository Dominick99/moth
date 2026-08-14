"""A simple moving car target."""

import pybullet as bullet


class MovingCar:
    def __init__(self, client_id: int, position=(8.0, -2.0, 0.35)):
        self.client_id = client_id
        half_extents = (0.9, 0.45, 0.35)
        collision = bullet.createCollisionShape(
            bullet.GEOM_BOX, halfExtents=half_extents, physicsClientId=client_id
        )
        visual = bullet.createVisualShape(
            bullet.GEOM_BOX,
            halfExtents=half_extents,
            rgbaColor=(0.85, 0.12, 0.08, 1.0),
            physicsClientId=client_id,
        )
        self.body_id = bullet.createMultiBody(
            baseMass=600.0,
            baseCollisionShapeIndex=collision,
            baseVisualShapeIndex=visual,
            basePosition=position,
            physicsClientId=client_id,
        )

    def set_velocity(self, velocity=(0.0, 1.0, 0.0)) -> None:
        bullet.resetBaseVelocity(
            self.body_id, linearVelocity=velocity, physicsClientId=self.client_id
        )

    def position(self):
        return bullet.getBasePositionAndOrientation(
            self.body_id, physicsClientId=self.client_id
        )[0]
