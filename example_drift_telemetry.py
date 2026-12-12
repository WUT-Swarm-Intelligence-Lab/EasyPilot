"""Print Crazyflie telemetry without arming: uv run python example_drift_telemetry.py."""

import time
from contextlib import ExitStack
from functools import partial
from cflib.crazyflie.log import LogConfig

from drone_control.drone import Drone
from drone_control.connection import ImuSensor

READ_TIME = 10.0  # s


def on_data(self, timestamp: int, data: dict[str, float], _log: object = None) -> None:
    """Consume a Crazyflie log packet with a timestamp in milliseconds."""
    print(f"Timestamp: {timestamp} | Data: {data}", flush=True)

def main() -> None:
    drone = Drone(uri="radio://0/80/2M/E7E7E7E701")
    drone.add_sensor(ImuSensor(
        on_data=on_data
    ))
    drone.connect()
    time.sleep(READ_TIME)
    print("Done reading telemetry. Disconnecting...")
    drone.disconnect()

if __name__ == "__main__":
    main()
