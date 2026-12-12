"""Plot the drift example's recorded flight telemetry."""

from collections.abc import Sequence
from pathlib import Path

from matplotlib.axes import Axes
from matplotlib.figure import Figure

from drone_control.drift_corrected import DriftTelemetry
from drone_control.imu_position import Vector


def plot_components(axis: Axes, elapsed: Sequence[float], vectors: Sequence[Vector], ylabel: str) -> None:
    for index, name in enumerate(("X", "Y")):
        axis.plot(elapsed, [vector[index] for vector in vectors], label=name)
    axis.set(xlabel="Time since first sample (s)", ylabel=ylabel)
    axis.grid(alpha=0.25)
    axis.legend()


def save_flight_plot(samples: Sequence[DriftTelemetry], output: Path) -> None:
    """Write a PNG of horizontal motion from nonempty, time-ordered flight telemetry."""
    first_timestamp = samples[0].imu.received_at
    elapsed = [sample.imu.received_at - first_timestamp for sample in samples]
    x = [sample.imu.position.x for sample in samples]
    y = [sample.imu.position.y for sample in samples]
    figure = Figure(figsize=(12, 7), layout="constrained")
    grid = figure.add_gridspec(2, 2)
    path_axes = figure.add_subplot(grid[:, 0])
    path_axes.plot(x, y, marker=".", markersize=2)
    path_axes.set(title="Estimated XY path", xlabel="X (m)", ylabel="Y (m)", aspect="equal")
    path_axes.grid(alpha=0.25)

    acceleration_axes = figure.add_subplot(grid[0, 1])
    plot_components(acceleration_axes, elapsed, [sample.imu.acceleration for sample in samples], "Acceleration (m/s²)")
    velocity_axes = figure.add_subplot(grid[1, 1], sharex=acceleration_axes)
    plot_components(velocity_axes, elapsed, [sample.imu.velocity for sample in samples], "Estimated velocity (m/s)")

    figure.savefig(output, dpi=150)
