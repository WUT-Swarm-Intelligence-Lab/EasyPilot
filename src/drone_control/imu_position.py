"""IMU dead reckoning adapted from sdk-bitcraze-drone-control's ImuPosition."""

import math
import time
from dataclasses import dataclass
from threading import Event, Lock

from drone_control.models import Position

GRAVITY = 9.81  # m/s²
CALIBRATION_MS = 3000
ACC_THRESH = 0.005 # m/s² per horizontal axis
VEC_THREHS = 0.001  # m/s per horizontal axis
VELOCITY_DAMPING_FACTOR = 1  # Divide horizontal velocity by this factor per second.
ACCELERATION_VARIABLES = ("acc.x", "acc.y", "acc.z")
ATTITUDE_VARIABLES = ("stabilizer.roll", "stabilizer.pitch", "stabilizer.yaw")
IMU_VARIABLES = ACCELERATION_VARIABLES + ATTITUDE_VARIABLES
Vector = tuple[float, float, float]


@dataclass(frozen=True)
class ImuState:
    position: Position
    attitude: Vector
    received_at: float
    raw_acceleration: Vector
    acceleration: Vector
    velocity: Vector
    calibrated: bool


def world_acceleration(data: dict[str, float], attitude: Vector) -> Vector:
    """Rotate the accelerometer reading into world axes and remove gravity."""
    ax, ay, az = (data[name] * GRAVITY for name in ACCELERATION_VARIABLES)
    roll, pitch, yaw = map(math.radians, attitude)
    pitch = -pitch  # Crazyflie reports nose up as positive.
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        cy * cp * ax + (cy * sp * sr - sy * cr) * ay + (cy * sp * cr + sy * sr) * az,
        sy * cp * ax + (sy * sp * sr + cy * cr) * ay + (sy * sp * cr - cy * sr) * az,
        -sp * ax + cp * sr * ay + cp * cr * az - GRAVITY,
    )


class BaseSensor:
    pass

class ImuSensor(BaseSensor):


    def on_data(self, timestamp: int, data: dict[str, float], _log: object = None) -> None:
        pass

class ImuPosition:
    """Integrate gravity- and bias-corrected acceleration twice in world axes."""

    def __init__(self) -> None:
        self._lock = Lock()
        self._calibrated = Event()
        self._bias = [0.0, 0.0, 0.0]
        self._samples: list[Vector] = []
        self._start: int | None = None
        self._last: int | None = None
        self._position = [0.0, 0.0, 0.0]
        self._velocity = [0.0, 0.0, 0.0]
        self._acceleration = [0.0, 0.0, 0.0]
        self._raw_acceleration: Vector = (0.0, 0.0, 0.0)
        self._attitude: Vector = (0.0, 0.0, 0.0)
        self._received_at = 0.0

    def wait_calibrated(self, timeout: float) -> bool:
        return self._calibrated.wait(timeout)

    @property
    def position(self) -> Position:
        """Return displacement in metres since the last reset."""
        with self._lock:
            return Position(*self._position)

    def state(self) -> ImuState:
        """Return world-axis estimates and raw body-axis acceleration in g."""
        with self._lock:
            return ImuState(
                position=Position(*self._position),
                attitude=self._attitude,
                received_at=self._received_at,
                raw_acceleration=self._raw_acceleration,
                acceleration=tuple(self._acceleration),
                velocity=tuple(self._velocity),
                calibrated=self._calibrated.is_set(),
            )

    def reset(self) -> None:
        """Set the current origin and zero velocity without discarding the bias."""
        with self._lock:
            self._position = [0.0, 0.0, 0.0]
            self._velocity = [0.0, 0.0, 0.0]
            self._acceleration = [0.0, 0.0, 0.0]

    def on_data(self, timestamp: int, data: dict[str, float], _log: object = None) -> None:
        """Consume a Crazyflie log packet with a timestamp in milliseconds."""
        if not all(math.isfinite(data[name]) for name in IMU_VARIABLES):
            return
        roll, pitch, yaw = (data[name] for name in ATTITUDE_VARIABLES)
        attitude = (roll, pitch, yaw)
        raw_acceleration = (data["acc.x"], data["acc.y"], data["acc.z"])
        acceleration = world_acceleration(data, attitude)
        with self._lock:
            previous = self._last
            if previous is not None and timestamp <= previous:
                return
            self._last = timestamp
            self._attitude = attitude
            self._raw_acceleration = raw_acceleration
            self._received_at = time.monotonic()
            if not self._calibrated.is_set():
                self._calibrate(timestamp, acceleration)
            elif previous is not None:
                self._integrate((timestamp - previous) / 1000, acceleration)

    def _calibrate(self, timestamp: int, acceleration: Vector) -> None:
        if self._start is None:
            self._start = timestamp
        self._samples.append(acceleration)
        if timestamp - self._start >= CALIBRATION_MS:
            self._bias = [sum(axis) / len(self._samples) for axis in zip(*self._samples)]
            self._samples.clear()
            self._calibrated.set()

    def _integrate(self, dt: float, acceleration: Vector) -> None:
        horizontal_decay = VELOCITY_DAMPING_FACTOR ** -dt
        for axis, measured_acceleration in enumerate(acceleration):
            is_horizontal = axis < 2
            current_acceleration = measured_acceleration - self._bias[axis]
            if is_horizontal and abs(current_acceleration) <= ACC_THRESH:
                current_acceleration = 0.0

            previous_velocity = self._velocity[axis]
            mean_acceleration = (self._acceleration[axis] + current_acceleration) / 2
            decay = horizontal_decay if is_horizontal else 1.0
            velocity = previous_velocity * decay + mean_acceleration * dt
            self._velocity[axis] = velocity
            self._acceleration[axis] = current_acceleration

            # Keep sub-threshold increments so sustained acceleration can build velocity.
            if is_horizontal and abs(previous_velocity) <= VEC_THREHS:
                previous_velocity = 0.0
            if is_horizontal and abs(velocity) <= VEC_THREHS:
                velocity = 0.0
            self._position[axis] += (previous_velocity + velocity) / 2 * dt
