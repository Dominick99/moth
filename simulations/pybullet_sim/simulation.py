"""A minimal headless PyBullet simulation."""

import pybullet as bullet
import pybullet_data


TIME_STEP_SECONDS = 1.0 / 240.0
SIMULATION_STEPS = 240


def main() -> None:
    client_id = bullet.connect(bullet.DIRECT)

    try:
        bullet.setAdditionalSearchPath(pybullet_data.getDataPath())
        bullet.setGravity(0, 0, -9.81)
        bullet.setTimeStep(TIME_STEP_SECONDS)

        bullet.loadURDF("plane.urdf")
        box_id = bullet.loadURDF("cube_small.urdf", basePosition=(0, 0, 1))

        start_position, _ = bullet.getBasePositionAndOrientation(box_id)

        for _ in range(SIMULATION_STEPS):
            bullet.stepSimulation()

        end_position, _ = bullet.getBasePositionAndOrientation(box_id)

        print("PyBullet simulation completed.")
        print(f"Box start position: {start_position}")
        print(f"Box end position:   {end_position}")
    finally:
        bullet.disconnect(client_id)


if __name__ == "__main__":
    main()
