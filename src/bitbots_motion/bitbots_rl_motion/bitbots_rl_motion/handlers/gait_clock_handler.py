import numpy as np

from bitbots_rl_motion.handlers import Handler


class GaitClockHandler(Handler):
    """Gait clock of the Pi Plus AMP walk policy.

    During training the clock runs inside the environment. The policy has one
    extra action dimension (the last one) that sets the clock frequency. With
    down = start - min and up = max - start:

    * action <= 0: frequency = start + down * tanh(action)
    * action > 0: frequency = start + up * tanh(action * down / up)

    The slope at 0 is down on the two sides. Thus, a different maximum frequency
    does not change the frequency of small actions. After each policy step the
    phase increases by frequency * control_dt (modulo 1). The policy observes (sin, cos) of 2 * pi * phase.

    The observation of a step uses the phase before the update with the action
    of the same step. This is the same order as in the training.

    When the robot stands (all velocity commands are zero), the clock runs on to
    the next double support phase (a multiple of 0.5) and stops there. When a
    non-zero command comes back, the clock runs on from that phase. This is the
    same logic as GaitPhaseAction.process_actions of the training.
    """

    def __init__(
        self,
        frequency_min: float,
        frequency_start: float,
        frequency_max: float,
        control_dt: float,
        initial_phase: float = 0.0,
    ):
        assert frequency_min < frequency_start < frequency_max, (
            "The start gait frequency must be between the minimum and the maximum"
        )
        assert control_dt > 0.0, "The control period must be positive"
        self._frequency_start = frequency_start
        self._frequency_down = frequency_start - frequency_min
        self._frequency_up = frequency_max - frequency_start
        self._control_dt = control_dt
        self._initial_phase = initial_phase % 1.0
        self._phase = self._initial_phase
        self._frequency = self._frequency_start

    def has_data(self) -> bool:
        return True

    def reset(self) -> None:
        """Sets the phase to the initial phase and the frequency to the start frequency."""
        self._phase = self._initial_phase
        self._frequency = self._frequency_start

    def frequency_from_action(self, frequency_action: float) -> float:
        """Converts the frequency action of the policy to a frequency in Hz."""
        if frequency_action > 0.0:
            scaled_action = frequency_action * self._frequency_down / self._frequency_up
            return float(self._frequency_start + self._frequency_up * np.tanh(scaled_action))
        return float(self._frequency_start + self._frequency_down * np.tanh(frequency_action))

    def advance(self, frequency_action: float, stand: bool) -> None:
        """Applies the frequency action of the current step and moves the phase forward.

        stand must be True if all velocity commands of the current step are zero.
        """
        self._frequency = self.frequency_from_action(frequency_action)
        advanced = self._phase + self._frequency * self._control_dt
        if stand:
            # Next double support phase at or after the current phase
            next_double_support = np.ceil(self._phase / 0.5) * 0.5
            advanced = min(advanced, next_double_support)
        self._phase = float(advanced % 1.0)

    def get_phase(self) -> float:
        return self._phase

    def get_frequency(self) -> float:
        return self._frequency

    def get_obs(self) -> np.ndarray:
        """Returns (sin, cos) of the phase angle."""
        angle = 2.0 * np.pi * self._phase
        return np.array([np.sin(angle), np.cos(angle)], dtype=np.float32)
