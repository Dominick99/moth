"""Video recording for the PyBullet backend."""

from pathlib import Path

import imageio.v2 as imageio
import numpy as np
import pybullet as bullet

from steering.bounding_box_controller import BoundingBox


class SimulationRecorder:
    """Write synchronized third-person and drone-camera MP4 files."""

    FPS = 30
    OVERVIEW_SIZE = (640, 480)
    DRONE_SIZE = (512, 512)

    def __init__(self, client_id: int, output_directory: Path):
        self.client_id = client_id
        output_directory.mkdir(parents=True, exist_ok=True)
        self.overview_path = output_directory / "overview.mp4"
        self.drone_path = output_directory / "drone_view.mp4"
        self._overview_writer = imageio.get_writer(
            self.overview_path, fps=self.FPS, codec="libx264", quality=8
        )
        self._drone_writer = imageio.get_writer(
            self.drone_path, fps=self.FPS, codec="libx264", quality=8
        )

    def capture(
        self,
        drone_id: int,
        car_id: int,
        detection: BoundingBox | None,
    ) -> None:
        drone_position = self._position(drone_id)
        car_position = self._position(car_id)
        midpoint = tuple((a + b) / 2.0 for a, b in zip(drone_position, car_position))

        overview_view = bullet.computeViewMatrix(
            cameraEyePosition=(midpoint[0] - 8, midpoint[1] - 9, 6),
            cameraTargetPosition=midpoint,
            cameraUpVector=(0, 0, 1),
        )
        overview = self._render(self.OVERVIEW_SIZE, overview_view, field_of_view=55)
        self._overview_writer.append_data(overview)

        drone_view = bullet.computeViewMatrix(
            cameraEyePosition=drone_position,
            cameraTargetPosition=(
                drone_position[0] + 10,
                drone_position[1],
                drone_position[2],
            ),
            cameraUpVector=(0, 0, 1),
        )
        drone_frame = self._render(self.DRONE_SIZE, drone_view, field_of_view=90)
        self._draw_detection(drone_frame, detection)
        self._drone_writer.append_data(drone_frame)

    def close(self) -> None:
        self._overview_writer.close()
        self._drone_writer.close()

    def _position(self, body_id: int):
        return bullet.getBasePositionAndOrientation(
            body_id, physicsClientId=self.client_id
        )[0]

    def _render(self, size: tuple[int, int], view_matrix, field_of_view: float):
        width, height = size
        projection = bullet.computeProjectionMatrixFOV(
            fov=field_of_view,
            aspect=width / height,
            nearVal=0.05,
            farVal=100.0,
        )
        _, _, rgba, _, _ = bullet.getCameraImage(
            width,
            height,
            viewMatrix=view_matrix,
            projectionMatrix=projection,
            renderer=bullet.ER_TINY_RENDERER,
            physicsClientId=self.client_id,
        )
        return np.asarray(rgba, dtype=np.uint8).reshape(height, width, 4)[:, :, :3].copy()

    @staticmethod
    def _draw_detection(frame: np.ndarray, detection: BoundingBox | None) -> None:
        if detection is None:
            return

        height, width, _ = frame.shape
        left = int((detection.center_x - detection.width / 2) * width)
        right = int((detection.center_x + detection.width / 2) * width)
        top = int((detection.center_y - detection.height / 2) * height)
        bottom = int((detection.center_y + detection.height / 2) * height)
        left, right = np.clip((left, right), 0, width - 1)
        top, bottom = np.clip((top, bottom), 0, height - 1)
        thickness = 3
        color = np.array((30, 255, 30), dtype=np.uint8)
        frame[top : top + thickness, left : right + 1] = color
        frame[max(bottom - thickness + 1, 0) : bottom + 1, left : right + 1] = color
        frame[top : bottom + 1, left : left + thickness] = color
        frame[top : bottom + 1, max(right - thickness + 1, 0) : right + 1] = color
