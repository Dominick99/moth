"""Moving-car interception prototype."""

import argparse
from pathlib import Path
import time
import pybullet as bullet

from .entities.car import MovingCar
from .entities.drone import Drone
from .perception import BoundingBoxDetector
from .recording import SimulationRecorder
from steering.bounding_box_controller import BoundingBoxController
from .world import CONTROL_HZ, CONTROL_STEP_SECONDS, create_world


MAX_STEPS = CONTROL_HZ * 12


def run(gui: bool = False, output_directory: Path | None = Path("artifacts")) -> bool:
    world = create_world(gui)
    client_id = world._client
    recorder = None
    try:
        car = MovingCar(client_id)
        world.register_all_new_bodies()
        drone = Drone(world)
        detector = BoundingBoxDetector(client_id)
        controller = BoundingBoxController()
        if output_directory is not None:
            recorder = SimulationRecorder(client_id, output_directory)

        for step in range(MAX_STEPS):
            car.set_velocity()
            bounding_box = detector.detect(drone.body_id, car.body_id)
            command = controller.steer(bounding_box)
            drone.apply(command)
            world.step()

            # Control runs at 120 Hz; videos are sampled at 30 FPS.
            if recorder is not None and step % 4 == 0:
                recorder.capture(drone.body_id, car.body_id, bounding_box)

            if step % 120 == 0:
                print(f"t={step * CONTROL_STEP_SECONDS:4.1f}s bbox={bounding_box} command={command}")

            if bullet.getContactPoints(
                bodyA=drone.body_id, bodyB=car.body_id, physicsClientId=client_id
            ):
                print(f"Interception successful at t={step * CONTROL_STEP_SECONDS:.2f}s")
                return True

            if gui:
                time.sleep(CONTROL_STEP_SECONDS)

        print("Interception failed: time limit reached.")
        return False
    finally:
        if recorder is not None:
            recorder.close()
            print(f"Recordings saved to {output_directory.resolve()}")
        world.disconnect()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--gui", action="store_true", help="show the PyBullet window")
    parser.add_argument(
        "--no-record", action="store_true", help="run without producing MP4 files"
    )
    parser.add_argument("--output-dir", type=Path, default=Path("artifacts"))
    arguments = parser.parse_args()
    output_directory = None if arguments.no_record else arguments.output_dir
    raise SystemExit(0 if run(arguments.gui, output_directory) else 1)
