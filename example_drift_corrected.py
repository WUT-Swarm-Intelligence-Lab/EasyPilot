"""Climb to 50 cm, hold X/Y over the takeoff point for 20 seconds, and land.

Scan and choose a drone: uv run python example_drift_corrected.py
Opens a live XY plot. Press Start flight in the browser to begin.
Saves drift_flight_*.png after disconnecting.
Read range, battery, and IMU estimates without arming: uv run python example_drift_telemetry.py
Requires a downward range deck. Keep the drone still on a flat floor during calibration.
Use a clear flight area; position is dead reckoned and can drift.
"""

import argparse
import math
import time
from datetime import datetime
from pathlib import Path
from threading import Event, Thread

import cflib.crtp

from drone_control import DroneDriftCorrected
from drone_control.browser_plot import browser_plot
from drone_control.drift_corrected import FLIGHT_TIMEOUT, TELEMETRY_TIMEOUT, DriftTelemetry
from drone_control.flight_plot import save_flight_plot
from drone_control.imu_position import ImuState
from drone_control.scanner import Scanner

TAKEOFF_HEIGHT = 0.5  # m
HOVER_TIME = 20.0
PRINT_INTERVAL = 0.2
SAMPLE_INTERVAL = 0.02
MOVING_SPEED = 0.03
SCAN_ADDRESSES = (None, 0xE7E7E7E701, 0xE7E7E7E710)


def select_drone_uri(action: str = "fly") -> str:
    print("Scanning for Crazyflies...")
    drones = Scanner().scan(addresses=SCAN_ADDRESSES)
    if not drones:
        raise SystemExit("No Crazyflies found. Check that the drone is powered on and the Crazyradio is plugged in.")

    for number, drone in enumerate(drones, start=1):
        print(f"  {number}. {drone.uri}")

    try:
        selection = int(input(f"Select the drone to {action} (1–{len(drones)}): "))
    except (EOFError, KeyboardInterrupt):
        raise SystemExit("No drone selected.") from None
    except ValueError:
        raise SystemExit("Enter a drone number from the list.") from None

    if not 1 <= selection <= len(drones):
        raise SystemExit(f"Drone number must be between 1 and {len(drones)}.")
    return drones[selection - 1].uri


def format_xy(x: float, y: float) -> str:
    return f"({x:+.3f}, {y:+.3f})"


def format_imu_state(state: ImuState) -> str:
    if not state.received_at:
        return "Waiting for IMU telemetry"
    if not state.calibrated:
        raw_x, raw_y, _ = state.raw_acceleration
        return f"raw acc XY {format_xy(raw_x, raw_y)} g | IMU calibrating (keep the drone still)"
    acc_x, acc_y, _ = state.acceleration
    vel_x, vel_y, _ = state.velocity
    speed = math.hypot(vel_x, vel_y)
    motion = "moving" if speed >= MOVING_SPEED else "low estimated speed"
    return (
        f"acc XY {format_xy(acc_x, acc_y)} m/s² | "
        f"vel XY {format_xy(vel_x, vel_y)} m/s | "
        f"IMU pos XY {format_xy(state.position.x, state.position.y)} m | "
        f"IMU motion: {motion} ({speed:.3f} m/s)"
    )


def format_flight_sample(telemetry: DriftTelemetry) -> str:
    readings = format_imu_state(telemetry.imu)
    if telemetry.correction_waypoint is None:
        return readings
    return f"{readings} | correction ΔXY {format_xy(*telemetry.correction_waypoint)} m"


def record_flight_telemetry(drone: DroneDriftCorrected, stopped: Event, samples: list[DriftTelemetry]) -> None:
    next_print = time.monotonic() + PRINT_INTERVAL
    last_printed = None
    while not stopped.wait(SAMPLE_INTERVAL):
        telemetry = drone.get_telemetry()
        timestamp = telemetry.imu.received_at
        now = time.monotonic()
        stale = timestamp > 0 and now - timestamp > TELEMETRY_TIMEOUT
        if not stale and telemetry.imu.calibrated and (not samples or timestamp > samples[-1].imu.received_at):
            samples.append(telemetry)
        reading = (timestamp, stale)
        if now >= next_print and reading != last_printed:
            message = "IMU telemetry stopped updating." if stale else format_flight_sample(telemetry)
            print(message, flush=True)
            last_printed = reading
            next_print = now + PRINT_INTERVAL


def takeoff_or_exit(drone: DroneDriftCorrected) -> None:
    try:
        drone.takeoff(height=TAKEOFF_HEIGHT)
    except (RuntimeError, TimeoutError) as error:
        raise SystemExit(f"Takeoff aborted: {error}") from None


def fly_example(drone: DroneDriftCorrected, samples: list[DriftTelemetry]) -> None:
    stopped = Event()
    reporter = Thread(target=record_flight_telemetry, args=(drone, stopped, samples), name="imu-telemetry")
    reporter.start()
    try:
        print(f"[1/3] Takeoff: calibrate IMU, then climb to {TAKEOFF_HEIGHT:.2f} m", flush=True)
        takeoff_or_exit(drone)
        print(f"[2/3] Hover over takeoff point for {HOVER_TIME:g} s", flush=True)
        drone.hover(HOVER_TIME)
        print("[3/3] Land", flush=True)
    except (RuntimeError, TimeoutError) as error:
        raise SystemExit(f"Hover aborted: {error}") from None
    except KeyboardInterrupt:
        print("Interrupted. Landing before disconnecting.", flush=True)
        raise SystemExit(130) from None
    finally:
        finish_flight(drone, stopped, reporter)


def finish_flight(drone: DroneDriftCorrected, stopped: Event, reporter: Thread) -> None:
    try:
        drone.land()
    finally:
        stopped.set()
        reporter.join()


def fly_with_live_plot(drone: DroneDriftCorrected, samples: list[DriftTelemetry]) -> None:
    with browser_plot(samples) as plot:
        print(f"Live plot: {plot.url} — press Start flight to begin.", flush=True)
        try:
            plot.start_requested.wait()
        except KeyboardInterrupt:
            print("Cancelled before takeoff.", flush=True)
            raise SystemExit(130) from None
        fly_example(drone, samples)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("uri", nargs="?", help="Crazyflie radio URI; omit to scan and choose")
    args = parser.parse_args()

    uri = args.uri
    if uri is None:
        uri = select_drone_uri()
    else:
        cflib.crtp.init_drivers()
    drone = DroneDriftCorrected(flight_timeout=HOVER_TIME + FLIGHT_TIMEOUT)
    try:
        drone.connect(uri)
    except (ConnectionError, TimeoutError) as error:
        raise SystemExit(str(error)) from None

    samples: list[DriftTelemetry] = []
    try:
        with drone:
            fly_with_live_plot(drone, samples)
    finally:
        if samples:
            output = Path(f"drift_flight_{datetime.now():%Y%m%d_%H%M%S}.png")
            save_flight_plot(samples, output)
            print(f"Saved {len(samples)} telemetry samples to {output}")


if __name__ == "__main__":
    main()
