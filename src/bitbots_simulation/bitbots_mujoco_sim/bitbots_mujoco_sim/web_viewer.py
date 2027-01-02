"""Web viewer that steps the simulation only on the thread that runs the viewer loop."""

import threading
from collections.abc import Callable

import mujoco
from mjviser import Viewer


class SimulationViewer(Viewer):
    """mjviser viewer whose "Step" button hands its step over to the viewer loop.

    mjviser runs GUI callbacks on worker threads, but the GameController of the automatic referee
    must only be used on the thread that created it.
    """

    def __init__(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        step_fn: Callable[[mujoco.MjModel, mujoco.MjData], None],
        **kwargs,
    ) -> None:
        self._simulation_thread = threading.current_thread()
        self._simulation_step_fn = step_fn
        self._requested_steps = threading.Semaphore(0)
        super().__init__(model, data, step_fn=self._step_or_request, **kwargs)

    def _step_or_request(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        if threading.current_thread() is self._simulation_thread:
            self._simulation_step_fn(model, data)
        else:
            self._requested_steps.release()

    def _tick(self) -> None:
        while self._requested_steps.acquire(blocking=False):
            with self._lock:
                self._simulation_step_fn(self.model, self.data)
                self._dirty = True
        super()._tick()
