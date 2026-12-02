"""Local quadratic least-squares gradient estimator for MTracker ESC."""

from __future__ import annotations

import math
from collections import deque
from typing import Deque, Optional, Tuple

import numpy as np


class LocalQuadraticGradientEstimator:
    """Fits a 2nd-order polynomial over a sliding time window to estimate gradient."""

    def __init__(
        self,
        estimation_window: float,
        polynomial_scale: float,
        min_samples: int,
        max_fit_condition: float,
        sensor_offset_x: float = 0.0,
        sensor_offset_y: float = 0.0,
    ) -> None:
        self.estimation_window = float(estimation_window)
        self.polynomial_scale = float(polynomial_scale)
        self.min_samples = int(min_samples)
        self.max_fit_condition = float(max_fit_condition)
        self.sensor_offset_x = float(sensor_offset_x)
        self.sensor_offset_y = float(sensor_offset_y)

        # Each entry is (monotonic_time, local_sensor_x, local_sensor_y, lux).
        self._samples: Deque[Tuple[float, float, float, float]] = deque()
        self.last_fit_condition: Optional[float] = None

    def __len__(self) -> int:
        return len(self._samples)

    def prune_samples(self, now_mono: float) -> None:
        """Remove samples older than the configured sliding window."""
        cutoff = now_mono - self.estimation_window
        while self._samples and self._samples[0][0] < cutoff:
            self._samples.popleft()

    def sensor_coordinates(self, f: np.ndarray) -> np.ndarray:
        """Return sensor position in the virtual frame's local XY coordinates."""
        c = math.cos(float(f[2]))
        s = math.sin(float(f[2]))
        offset_local = np.array(
            [
                c * self.sensor_offset_x - s * self.sensor_offset_y,
                s * self.sensor_offset_x + c * self.sensor_offset_y,
            ],
            dtype=float,
        )
        return np.asarray(f[:2], dtype=float) + offset_local

    def add_sample(
        self,
        sample_time: float,
        now_mono: float,
        f: np.ndarray,
        lux: float,
    ) -> None:
        """Append a valid measurement and prune expired entries."""
        sensor_xy = self.sensor_coordinates(f)
        self._samples.append(
            (
                float(sample_time),
                float(sensor_xy[0]),
                float(sensor_xy[1]),
                float(lux),
            )
        )
        self.prune_samples(now_mono)

    def estimate_gradient(self) -> Optional[np.ndarray]:
        """Fit a 2nd-order polynomial and return gradient at local origin (0, 0).

        mu_hat(x, y) = c0 + c1*xn + c2*yn + c3*xn^2 + c4*xn*yn + c5*yn^2
        where xn = x / polynomial_scale, yn = y / polynomial_scale.
        """
        if len(self._samples) < self.min_samples:
            return None

        data = np.asarray(list(self._samples), dtype=float)
        x = data[:, 1] / self.polynomial_scale
        y = data[:, 2] / self.polynomial_scale
        lux = data[:, 3]

        design = np.column_stack(
            (
                np.ones_like(x),
                x,
                y,
                x * x,
                x * y,
                y * y,
            )
        )

        # SVD-based least squares avoids explicitly forming A.T @ A.
        singular_values = np.linalg.svd(design, compute_uv=False)
        if singular_values.size < 6 or singular_values[-1] <= 1.0e-12:
            self.last_fit_condition = math.inf
            return None

        condition = float(singular_values[0] / singular_values[-1])
        self.last_fit_condition = condition
        if not math.isfinite(condition) or condition > self.max_fit_condition:
            return None

        coefficients, _, rank, _ = np.linalg.lstsq(design, lux, rcond=None)
        if rank < 6 or not np.all(np.isfinite(coefficients)):
            return None

        gradient = np.array(
            [
                coefficients[1] / self.polynomial_scale,
                coefficients[2] / self.polynomial_scale,
            ],
            dtype=float,
        )
        if not np.all(np.isfinite(gradient)):
            return None
        return gradient