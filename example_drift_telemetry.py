"""Print Crazyflie telemetry without arming: uv run python example_drift_telemetry.py."""

import time
import math
import logging
import numpy as np
from contextlib import ExitStack
from functools import partial


from drone_control.drone import Drone
from drone_control.connection import ImuSensor, AttitudeSensor

READ_TIME = 30.0  # s


# class ImuPosition:
#     """Integrate gravity- and bias-corrected acceleration twice in world axes."""

#     def __init__(self) -> None:
#         self._lock = Lock()
#         self._calibrated = Event()
#         self._bias = [0.0, 0.0, 0.0]
#         self._samples: list[Vector] = []
#         self._start: int | None = None
#         self._last: int | None = None
#         self._position = [0.0, 0.0, 0.0]
#         self._velocity = [0.0, 0.0, 0.0]
#         self._acceleration = [0.0, 0.0, 0.0]
#         self._raw_acceleration: Vector = (0.0, 0.0, 0.0)
#         self._attitude: Vector = (0.0, 0.0, 0.0)
#         self._received_at = 0.0

#     def wait_calibrated(self, timeout: float) -> bool:
#         return self._calibrated.wait(timeout)

#     def reset(self) -> None:
#         """Set the current origin and zero velocity without discarding the bias."""
#         with self._lock:
#             self._position = [0.0, 0.0, 0.0]
#             self._velocity = [0.0, 0.0, 0.0]
#             self._acceleration = [0.0, 0.0, 0.0]

#     def on_data(self, timestamp: int, data: dict[str, float], _log: object = None) -> None:
#         """Consume a Crazyflie log packet with a timestamp in milliseconds."""
#         if not all(math.isfinite(data[name]) for name in IMU_VARIABLES):
#             return
#         roll, pitch, yaw = (data[name] for name in ATTITUDE_VARIABLES)
#         attitude = (roll, pitch, yaw)
#         raw_acceleration = (data["acc.x"], data["acc.y"], data["acc.z"])
#         acceleration = world_acceleration(data, attitude)
#         with self._lock:
#             previous = self._last
#             if previous is not None and timestamp <= previous:
#                 return
#             self._last = timestamp
#             self._attitude = attitude
#             self._raw_acceleration = raw_acceleration
#             self._received_at = time.monotonic()
#             if not self._calibrated.is_set():
#                 self._calibrate(timestamp, acceleration)
#             elif previous is not None:
#                 self._integrate((timestamp - previous) / 1000, acceleration)

#     def _calibrate(self, timestamp: int, acceleration: Vector) -> None:
#         if self._start is None:
#             self._start = timestamp
#         self._samples.append(acceleration)
#         if timestamp - self._start >= CALIBRATION_MS:
#             self._bias = [sum(axis) / len(self._samples) for axis in zip(*self._samples)]
#             self._samples.clear()
#             self._calibrated.set()

#     def _integrate(self, dt: float, acceleration: Vector) -> None:
#         horizontal_decay = VELOCITY_DAMPING_FACTOR ** -dt
#         for axis, measured_acceleration in enumerate(acceleration):
#             is_horizontal = axis < 2
#             current_acceleration = measured_acceleration - self._bias[axis]
#             if is_horizontal and abs(current_acceleration) <= ACC_THRESH:
#                 current_acceleration = 0.0

#             previous_velocity = self._velocity[axis]
#             mean_acceleration = (self._acceleration[axis] + current_acceleration) / 2
#             decay = horizontal_decay if is_horizontal else 1.0
#             velocity = previous_velocity * decay + mean_acceleration * dt
#             self._velocity[axis] = velocity
#             self._acceleration[axis] = current_acceleration

#             # Keep sub-threshold increments so sustained acceleration can build velocity.
#             if is_horizontal and abs(previous_velocity) <= VEC_THREHS:
#                 previous_velocity = 0.0
#             if is_horizontal and abs(velocity) <= VEC_THREHS:
#                 velocity = 0.0
#             self._position[axis] += (previous_velocity + velocity) / 2 * dt

count = 0
def print_data(self, data: dict[str, float], _log: object, timestamp: int = 0) -> None:
    """Print the Crazyflie log packet with a timestamp in milliseconds."""
    global count
    count += 1
    if count % 10 == 0:
        print(f"Timestamp: {timestamp} ms | Data: {data}", flush=True)

class FusionPositionEstimator:

    def __init__(self) -> None:
        self._samples = []
        self._acc_bias = np.zeros(3)
        self._velocity = np.zeros(3)
        self._position = np.zeros(3)
        self._count = 0
        self.roll  = 0.0 
        self.pitch = 0.0
        self.yaw = 0.0
        self._last_timestamp = 0

    def __to_world(self, acc, roll, pitch):   # body (g) -> level world; at rest = (0,0,1)
        ax, ay, az = acc
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        return np.array([
            cp*ax + sp*sr*ay + sp*cr*az,
            cr*ay - sr*az,
            -sp*ax + cp*sr*ay + cp*cr*az,
        ])

    def correct_acceleration(self, acc: np.ndarray) -> np.ndarray:
        world_acc = self.__to_world(acc, self.roll, self.pitch)
        gravity = np.array([0.0, 0.0, 1.0])  # g, level frame
        corrected = world_acc - gravity - self._acc_bias
        return corrected

    @property
    def calibration_complete(self) -> bool:
        return len(self._samples) >= 100

    def on_estimator_data(self, timestamp: int, data: dict[str, float], _log: object = None) -> None:
        self.roll = data.get("roll", self.roll)
        self.pitch = data.get("pitch", self.pitch)
        self.yaw = data.get("yaw", self.yaw)
        
    def on_imu_data(self, timestamp: int, data: dict[str, float], _log: object = None) -> None:
        """Consume a Crazyflie log packet with a timestamp in milliseconds."""

        acc = [data["acc.x"], data["acc.y"], data["acc.z"]]
        unc_acc = acc
        acc = self.correct_acceleration(np.array(acc))
        if not self.calibration_complete:
            self._samples.append(acc)
            for n, _ in enumerate(self._acc_bias):
                self._acc_bias[n] = sum(sample[n] for sample in self._samples) / len(self._samples)

        self._count += 1
        if self._count % 10 == 0:
            # print(f"Collected samples: {len(self._samples)} | Data: {data} | Bias: {self._acc_bias} | Corrected: {np.array(acc) - self._acc_bias}", flush=True)
            self.__integrate(np.array(acc) - self._acc_bias,timestamp)
            self._last_timestamp = timestamp

    def __integrate(self, acc: np.ndarray, timestamp: int):
        if self._last_timestamp == 0:
            self._last_timestamp = timestamp
            return

        acc_ignore = np.where(np.abs(acc) > np.abs(self._acc_bias), acc, 0)
        dt = (timestamp - self._last_timestamp) / 1000.0  # Convert ms to seconds
        # acc = acc * 9.81  # Convert g to m/s²
        self._velocity = self._velocity / 10
        self._velocity += acc_ignore * dt
        self._position += self._velocity * dt

        print(f"dt: {dt:.3f}s | Acc: {acc} m/s² | Vel: {self._velocity} m/s | Pos: {self._position} m", flush=True)

class ImuPositionEstimator:

    def __init__(self) -> None:
        self._samples = []
        self._acc_bias = np.zeros(3)
        self._velocity = np.zeros(3)
        self._position = np.zeros(3)
        self._count = 0
        self.roll  = 0.0 
        self.pitch = 0.0

    def __calc_attitude(self, data: list[float]) -> tuple[float, float, float]:
        ax, ay, az = data
        self.roll = math.atan2(ay, az)
        self.pitch = math.atan2(-ax, math.hypot(ay, az))
        return (self.roll, self.pitch, 0.0)  # Yaw is not estimated here

    def __to_world(self, acc, roll, pitch):   # body (g) -> level world; at rest = (0,0,1)
        ax, ay, az = acc
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        return np.array([
            cp*ax + sp*sr*ay + sp*cr*az,
            cr*ay - sr*az,
            -sp*ax + cp*sr*ay + cp*cr*az,
        ])

    def correct_acceleration(self, acc: np.ndarray) -> np.ndarray:
        roll, pitch, _ = self.__calc_attitude(acc)
        world_acc = self.__to_world(acc, roll, pitch)
        gravity = np.array([0.0, 0.0, 1.0])  # g, level frame
        corrected = world_acc - gravity - self._acc_bias
        return corrected

    @property
    def calibration_complete(self) -> bool:
        return len(self._samples) >= 100

    def on_data(self, timestamp: int, data: dict[str, float], _log: object = None) -> None:
        """Consume a Crazyflie log packet with a timestamp in milliseconds."""
        acc = [data["acc.x"], data["acc.y"], data["acc.z"]]
        acc = self.correct_acceleration(np.array(acc))
        if not self.calibration_complete:
            self._samples.append(acc)
            for n, _ in enumerate(self._acc_bias):
                self._acc_bias[n] = sum(sample[n] for sample in self._samples) / len(self._samples)

        self._count += 1
        if self._count % 10 == 0:
            print(f"Collected samples: {len(self._samples)} | Data: {data} | Bias: {self._acc_bias} | Corrected: {np.array(acc) - self._acc_bias}", flush=True)


def main() -> None:
    logging.basicConfig(level=logging.ERROR)

    drone = Drone(uri="radio://0/80/2M/E7E7E7E701")

    # imp = ImuPositionEstimator()
    # drone.add_sensor(ImuSensor(
    #     on_data=imp.on_data
    # ))

    fun = FusionPositionEstimator()
    drone.add_sensor(ImuSensor(
        on_data=fun.on_imu_data
    ))
    drone.add_sensor(AttitudeSensor(
        on_data=fun.on_estimator_data
    ))

    time.sleep(READ_TIME)
    print("Done reading telemetry. Disconnecting...")
    drone.disconnect()

if __name__ == "__main__":
    main()
