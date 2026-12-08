import mujoco
import numpy as np


class Sensor:
    """Represents a single sensor, providing a clean interface to its value."""

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData, name: str, ros_name: str):
        self._data = data
        self.ros_name: str = ros_name
        self.instance: int = model.sensor(name)
        self.id: int = int(self.instance.id)
        self._adr: int = int(self.instance.adr[0])
        self._dim: int = int(self.instance.dim[0])
        self._end: int = self._adr + self._dim

    @property
    def data(self) -> np.ndarray:
        """Gets the current sensor reading from sensordata array."""
        return self._data.sensordata[self._adr : self._end]

    @property
    def noisy_data(self) -> np.ndarray:
        """Gets the current sensor reading with measurement noise applied."""
        return self.data

    @property
    def adr(self) -> int:
        """Gets the address of the sensor data in sensordata array."""
        return self._adr

    @property
    def dim(self) -> int:
        """Gets the dimension of the sensor data."""
        return self._dim


class NoisySensor(Sensor):
    """Represents a sensor with fixed bias chosen on initialization and additive Gaussian noise."""

    def __init__(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        name: str,
        ros_name: str,
        gaussian_stddev: float = 0.0,
        bias_stddev: float = 0.0,
        rng: np.random.Generator | None = None,
        fixed_bias: np.ndarray | None = None,
    ):
        super().__init__(model, data, name, ros_name)
        self.gaussian_stddev = gaussian_stddev
        self.bias_stddev = bias_stddev
        self._rng = rng if rng is not None else np.random.default_rng()
        self._has_noise = gaussian_stddev > 0.0
        self._has_bias = False

        self.reset_fixed_bias(fixed_bias)

    @property
    def fixed_bias(self) -> np.ndarray:
        """Gets the fixed bias sampled at simulation start."""
        return self._fixed_bias

    @property
    def noisy_data(self) -> np.ndarray:
        """Gets the sensor reading with fixed bias and additive Gaussian noise."""
        value = self.data
        if self._has_bias:
            value = value + self._fixed_bias
        if self._has_noise:
            value = value + self._rng.normal(scale=self.gaussian_stddev, size=self._dim)
        return value

    def reset_fixed_bias(self, fixed_bias: np.ndarray | None = None) -> None:
        """Resets the fixed bias for this sensor."""
        if fixed_bias is not None:
            self._fixed_bias = np.asarray(fixed_bias, dtype=float)
            self._has_bias = bool(np.any(self._fixed_bias != 0.0))
        elif self.bias_stddev > 0:
            self._fixed_bias = self._rng.normal(scale=self.bias_stddev, size=self._dim)
            self._has_bias = True
        else:
            self._fixed_bias = np.zeros(self._dim, dtype=float)
            self._has_bias = False


_IDENTITY_QUAT = np.array([1.0, 0.0, 0.0, 0.0], dtype=float)


class QuaternionNoisySensor(NoisySensor):
    """Represents a quaternion sensor with noise and normalization."""

    @property
    def noisy_data(self) -> np.ndarray:
        if not self._has_noise and not self._has_bias:
            data = self.data
            if data[0] == 0.0 and data[1] == 0.0 and data[2] == 0.0 and data[3] == 0.0:
                return _IDENTITY_QUAT
            return data
        noisy = super().noisy_data
        norm = np.linalg.norm(noisy)
        if norm == 0:
            return _IDENTITY_QUAT
        return noisy / norm


class FootPressureSensor(Sensor):
    """Represents a foot pressure sensor, providing access to individual pressure readings."""

    @property
    def force(self) -> float:
        """Gets the total force measured by the sensor."""
        return self.data[2]
