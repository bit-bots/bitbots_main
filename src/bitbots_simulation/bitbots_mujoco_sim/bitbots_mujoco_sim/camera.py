import math

import mujoco
import numpy as np

# Camera parameters match the ZED mini config
CAMERA_WIDTH = 672
CAMERA_HEIGHT = 376
CAMERA_FX = 362.6533508300781
CAMERA_FY = 362.6533508300781


class Camera:
    """Represents a camera in the MuJoCo simulation, providing image rendering capabilities."""

    def __init__(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        name: str,
        width: int = CAMERA_WIDTH,
        height: int = CAMERA_HEIGHT,
        renderer: mujoco.Renderer | None = None,
        create_renderer: bool = True,
    ):
        self.model: mujoco.MjModel = model
        self.data: mujoco.MjData = data
        self.name: str = name
        self.instance = model.camera(name)
        self.id: int = int(self.instance.id)
        self.width: int = width
        self.height: int = height
        self.fx: float = CAMERA_FX
        self.fy: float = CAMERA_FY
        # MuJoCo renders with the principal point at the image center unless the camera defines a
        # principal offset. The published camera info has to describe the rendered image, so a
        # principal offset is rejected instead of being silently ignored.
        principal_offset = model.cam_intrinsic[self.id][2:]
        if np.any(principal_offset != 0.0):
            raise ValueError(
                f"MuJoCo camera '{name}' defines a principal point offset {principal_offset}, "
                "which the published camera info does not account for."
            )
        # Image center in the pixel-center convention of ROS camera info (first pixel center at 0)
        self.cx: float = (self.width - 1) / 2
        self.cy: float = (self.height - 1) / 2
        self._fov: float | None = None
        if renderer is not None:
            self.renderer: mujoco.Renderer | None = renderer
        elif create_renderer:
            self.renderer = mujoco.Renderer(self.model, height=self.height, width=self.width)
        else:
            self.renderer = None
        self._rgb_buffer: np.ndarray | None = (
            np.empty((self.height, self.width, 3), dtype=np.uint8) if self.renderer is not None else None
        )

    @property
    def fov(self) -> float:
        """Returns the camera's horizontal field of view in radians."""
        if self._fov is not None:
            return self._fov

        self._fov = 2 * math.atan(self.width / (2 * self.fx))
        return self._fov

    def render(self) -> bytes:
        """
        Renders and returns the camera image as raw bytes (RGB8 format).
        Returns raw image data in RGB8 format for ROS Image messages.
        """
        if self.renderer is None or self._rgb_buffer is None:
            raise RuntimeError(f"Camera '{self.name}' cannot render because offscreen rendering is disabled.")
        # Update renderer with current scene and render directly into pre-allocated RGB buffer
        self.renderer.update_scene(self.data, camera=self.name)
        rgb_array = self.renderer.render(out=self._rgb_buffer)
        return rgb_array.tobytes()
