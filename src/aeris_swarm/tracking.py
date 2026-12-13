from __future__ import annotations

import numpy as np
import numpy.typing as npt


class ConstantVelocityTrack:
    def __init__(
        self,
        position_m: npt.NDArray[np.float64],
        timestamp_s: float,
        measurement_noise_m: float = 2.0,
        process_noise_mps2: float = 3.0,
    ) -> None:
        self.state = np.zeros(6)
        self.state[:3] = position_m
        self.covariance = np.diag([25.0, 25.0, 25.0, 100.0, 100.0, 100.0])
        self.measurement_noise_m = measurement_noise_m
        self.process_noise_mps2 = process_noise_mps2
        self.timestamp_s = timestamp_s
        self.updates = 1

    def predict(self, timestamp_s: float) -> None:
        dt = max(0.0, timestamp_s - self.timestamp_s)
        if dt == 0.0:
            return
        transition = np.eye(6)
        transition[:3, 3:] = np.eye(3) * dt
        process = np.zeros((6, 6))
        q = self.process_noise_mps2**2
        process[:3, :3] = np.eye(3) * (q * dt**4 / 4.0)
        process[:3, 3:] = np.eye(3) * (q * dt**3 / 2.0)
        process[3:, :3] = process[:3, 3:]
        process[3:, 3:] = np.eye(3) * (q * dt**2)
        self.state = transition @ self.state
        self.covariance = transition @ self.covariance @ transition.T + process
        self.timestamp_s = timestamp_s

    def update(self, position_m: npt.NDArray[np.float64], timestamp_s: float) -> None:
        self.predict(timestamp_s)
        measurement = np.zeros((3, 6))
        measurement[:, :3] = np.eye(3)
        noise = np.eye(3) * self.measurement_noise_m**2
        innovation = position_m - measurement @ self.state
        innovation_covariance = measurement @ self.covariance @ measurement.T + noise
        gain = self.covariance @ measurement.T @ np.linalg.inv(innovation_covariance)
        self.state = self.state + gain @ innovation
        residual = np.eye(6) - gain @ measurement
        self.covariance = residual @ self.covariance @ residual.T + gain @ noise @ gain.T
        self.updates += 1

    @property
    def position(self) -> npt.NDArray[np.float64]:
        return self.state[:3].copy()

    @property
    def velocity(self) -> npt.NDArray[np.float64]:
        return self.state[3:].copy()
