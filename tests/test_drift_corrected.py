import json
import unittest
from collections.abc import Callable
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import MagicMock, call, patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from cflib.crazyflie import Crazyflie

import example_drift_corrected
import example_drift_telemetry
from drone_control import Drone, DroneDriftCorrected
from drone_control.browser_plot import browser_plot
from drone_control.drift_corrected import DriftTelemetry, _relative_correction_waypoint
from drone_control.flight_plot import save_flight_plot
from drone_control.imu_position import ImuPosition
from drone_control.models import Position


def imu_packet(acc_x: float, acc_y: float = 0.0) -> dict[str, float]:
    return {
        "acc.x": acc_x,
        "acc.y": acc_y,
        "acc.z": 1.0,
        "stabilizer.roll": 0.0,
        "stabilizer.pitch": 0.0,
        "stabilizer.yaw": 0.0,
    }


def emit_calibration(callback: Callable[[int, dict[str, float], object], None]) -> None:
    for timestamp in range(0, 3010, 10):
        callback(timestamp, imu_packet(0.02), None)


def fail_radio_link(crazyflie: Crazyflie, uri: str) -> None:
    crazyflie.connection_failed.call(uri, "Too many packets lost")

class FlightPlotTests(unittest.TestCase):
    @patch("builtins.print")
    @patch("example_drift_corrected.browser_plot")
    @patch("example_drift_corrected.fly_example")
    def test_browser_start_gate_waits_before_beginning_flight(self, fly_example, open_browser_plot, output):
        drone = MagicMock()
        samples = []
        url = "http://127.0.0.1:12345/"
        plot = open_browser_plot.return_value.__enter__.return_value
        plot.url = url
        plot.start_requested.wait.side_effect = fly_example.assert_not_called

        example_drift_corrected.fly_with_live_plot(drone, samples)

        fly_example.assert_called_once_with(drone, samples)
        open_browser_plot.assert_called_once_with(samples)
        plot.start_requested.wait.assert_called_once_with()
        output.assert_any_call(f"Live plot: {url} — press Start flight to begin.", flush=True)

    def test_browser_start_requires_a_local_post_with_the_flight_token(self):
        with browser_plot([], open_tab=False) as plot:
            start_url = f"{plot.url}start"
            for headers in ({}, {"Host": "other.example", "X-Flight-Token": plot.flight_token}):
                with self.assertRaises(HTTPError) as error:
                    urlopen(Request(start_url, method="POST", headers=headers), timeout=2)
                with error.exception as response:
                    self.assertEqual(response.code, 403)
                self.assertFalse(plot.start_requested.is_set())

            request = Request(start_url, method="POST", headers={"X-Flight-Token": plot.flight_token})
            with urlopen(request, timeout=2) as response:
                self.assertEqual(response.status, 200)
            self.assertTrue(plot.start_requested.is_set())

class SimulatedLog:
    def __init__(self) -> None:
        self.started = False
        self.deleted = False
        self.callback = None
        self.cf = None
        self.data_received_cb = self

    def add_variable(self, name, kind) -> None:
        pass

    def add_callback(self, callback) -> None:
        self.callback = callback

    def stop(self) -> None:
        self.started = False

    def delete(self) -> None:
        self.deleted = True

    def emit(self, timestamp, data) -> None:
        self.callback(timestamp, data, self)


class SimulatedFlight:
    def __init__(self, cf, calibrate=True, starting_range_mm: int = 30, range_works: bool = True) -> None:
        self.cf = cf
        self.calibrate = calibrate
        self.starting_range_mm = starting_range_mm
        self.range_works = range_works
        self.range_dropout = False
        self.imu_works = True
        self.lateral_acceleration = 0.0  # m/s²
        self.yaw = 0.0
        self.firmware_x = 0.4
        self.firmware_y = 0.2
        self.logs = {}
        self.timestamp = 3000
        self.forward_command = False
        self.motion_steps = 0

    def create_log(self, name, period_in_ms):
        log = SimulatedLog()
        log.cf = self.cf
        self.logs[name] = log
        log.start = self.start_imu if name == "imu_position" else self.start_height
        return log

    def start_imu(self) -> None:
        if self.calibrate:
            emit_calibration(self.logs["imu_position"].callback)

    def start_height(self) -> None:
        self.logs["imu_height"].emit(
            3000,
            {
                "range.zrange": self.starting_range_mm,
                "pm.vbat": 4.0,
                "stateEstimate.x": self.firmware_x,
                "stateEstimate.y": self.firmware_y,
            },
        )

    def send_setpoint(self, x, y, height, _yaw) -> None:
        self.timestamp += 20
        if x - self.firmware_x > 0.1:
            self.forward_command = True
        acceleration = 0.0
        if self.forward_command:
            self.motion_steps += 1
            # A half-second pulse yields about 25 cm in the damped estimate.
            if self.motion_steps <= 25:
                acceleration = 1.2
        packet = imu_packet(0.02 + acceleration / 9.81, self.lateral_acceleration / 9.81)
        packet["stabilizer.yaw"] = self.yaw
        if self.imu_works:
            self.logs["imu_position"].emit(self.timestamp, packet)
        range_mm = height * 1000
        if not self.range_works or (self.starting_range_mm == 0 and height < 0.04):
            range_mm = 0
        if self.range_dropout and 0.10 <= height < 0.16:
            range_mm = 0
        self.logs["imu_height"].emit(
            self.timestamp,
            {
                "range.zrange": range_mm,
                "pm.vbat": 4.0,
                "stateEstimate.x": self.firmware_x,
                "stateEstimate.y": self.firmware_y,
                "ctrltarget.x": x,
                "ctrltarget.y": y,
                "ctrltarget.z": height,
                "stateEstimate.z": range_mm / 1000,
                "stabilizer.thrust": 25000.0,
                "supervisor.info": 0x000A,
            },
        )


class DroneDriftCorrectedTests(unittest.TestCase):
    @patch("example_drift_corrected.fly_with_live_plot")
    @patch("example_drift_corrected.DroneDriftCorrected")
    @patch("example_drift_corrected.cflib.crtp.init_drivers")
    @patch("sys.argv", ["example_drift_corrected.py", "radio://mock"])
    def test_drift_example_starts_live_plot_by_default(self, _init_drivers, drone_class, live_flight):
        example_drift_corrected.main()

        live_flight.assert_called_once_with(drone_class.return_value, [])

    @patch("builtins.print")
    def test_demo_hovers_twenty_seconds_without_a_forward_waypoint(self, _output):
        drone = MagicMock()

        example_drift_corrected.fly_example(drone, [])

        drone.takeoff.assert_called_once_with(height=0.5)
        drone.goto.assert_not_called()
        drone.land.assert_called_once()
        drone.hover.assert_called_once_with(20.0)

    @patch("builtins.print")
    def test_demo_interrupt_lands_and_exits_without_a_traceback(self, output):
        drone = MagicMock()
        drone.hover.side_effect = KeyboardInterrupt

        with self.assertRaises(SystemExit) as error:
            example_drift_corrected.fly_example(drone, [])

        self.assertEqual(error.exception.code, 130)
        drone.land.assert_called_once()
        output.assert_any_call("Interrupted. Landing before disconnecting.", flush=True)

    @patch("drone_control.drift_corrected.VERTICAL_SPEED", 10.0)
    @patch("drone_control.drone._DroneConnection")
    @patch("drone_control.drift_corrected.LogConfig")
    def test_hover_raises_the_control_fault_when_imu_updates_stop(self, log_config, connection):
        cf = connection.return_value.crazyflie
        flight = SimulatedFlight(cf)
        log_config.side_effect = flight.create_log
        cf.commander.send_position_setpoint.side_effect = flight.send_setpoint

        with DroneDriftCorrected("radio://mock") as drone:
            drone.takeoff(0.3)
            flight.imu_works = False
            with self.assertRaisesRegex(RuntimeError, "IMU or downward range telemetry stopped"):
                drone.hover(20.0)

        cf.supervisor.send_arming_request.assert_called_with(False)

    @patch("builtins.print")
    @patch("example_drift_telemetry.time.sleep")
    @patch("example_drift_corrected.DroneDriftCorrected")
    @patch("example_drift_telemetry.LogConfig")
    @patch("example_drift_telemetry.DroneConnection")
    @patch("example_drift_telemetry.select_drone_uri", return_value="radio://0/80/2M/E7E7E7E701")
    def test_telemetry_example_reads_without_constructing_flight_controller(
        self, select_drone, connection_class, log_config, drone_class, _sleep, _print
    ):
        imu_log = MagicMock()
        range_log = MagicMock()
        log_config.side_effect = [imu_log, range_log]

        example_drift_telemetry.main()

        select_drone.assert_called_once_with("read telemetry from")
        connection_class.assert_called_once_with("radio://0/80/2M/E7E7E7E701")
        imu_log.add_variable.assert_any_call("acc.x", "float")
        self.assertEqual(range_log.add_variable.call_args_list, [call("range.zrange", "uint16_t"), call("pm.vbat", "float")])
        for log in (imu_log, range_log):
            log.start.assert_called_once()
            log.delete.assert_called_once()
        drone_class.assert_not_called()

    @patch("builtins.print")
    @patch("builtins.input", return_value="2")
    @patch("example_drift_corrected.DroneDriftCorrected")
    @patch("drone_control.scanner.cflib.crtp.init_drivers")
    @patch("drone_control.scanner.scan_interfaces")
    @patch("sys.argv", ["example_drift_corrected.py"])
    def test_example_finds_custom_addresses_and_lists_each_uri_once(self, scan, init_drivers, drone_class, _input, output):
        uri_01 = "radio://0/80/2M/E7E7E7E701"
        uri_10 = "radio://0/90/2M/E7E7E7E710"
        scan.side_effect = [[("usb://0", "")], [("usb://0", ""), [uri_01, ""]], [[uri_10, ""]]]
        drone_class.return_value.connect.side_effect = ConnectionError("Mock radio failure")

        with self.assertRaisesRegex(SystemExit, "Mock radio failure"):
            example_drift_corrected.main()

        init_drivers.assert_called_once()
        self.assertEqual(scan.call_args_list, [call(address=None), call(address=0xE7E7E7E701), call(address=0xE7E7E7E710)])
        output.assert_any_call(f"  3. {uri_10}")
        drone_class.assert_called_once_with(flight_timeout=35.0)
        drone_class.return_value.connect.assert_called_once_with(uri_01)

    @patch("builtins.print")
    @patch("builtins.input")
    @patch("example_drift_corrected.Scanner.scan", return_value=[])
    def test_empty_scan_exits_without_prompting(self, _scan, input_prompt, _print):
        with self.assertRaisesRegex(SystemExit, "No Crazyflies found"):
            example_drift_corrected.select_drone_uri()

        input_prompt.assert_not_called()

    @patch("drone_control.drift_corrected.LogConfig")
    @patch("example_drift_corrected.cflib.crtp.init_drivers")
    @patch.object(Crazyflie, "open_link", autospec=True, side_effect=fail_radio_link)
    @patch("sys.argv", ["example_drift_corrected.py", "radio://0/80/2M"])
    def test_example_reports_packet_loss_without_starting_telemetry(self, _open_link, _init_drivers, log_config):
        with self.assertRaises(SystemExit) as exit_error:
            example_drift_corrected.main()

        self.assertEqual(exit_error.exception.code, "Connection failed to radio://0/80/2M: Too many packets lost")
        log_config.assert_not_called()

    @patch("drone_control.drone._DroneConnection")
    @patch("drone_control.drift_corrected._DriftController._wait_for_position")
    def test_eighty_centimeter_waypoint_requires_explicit_radius(self, wait_for_position, _connection):
        target = Position(0.8, 0.0, 0.5)
        with DroneDriftCorrected("radio://mock", max_dist=1.0) as drone:
            with self.assertRaisesRegex(ValueError, "within 0.5 m"):
                drone.goto(target)
        wait_for_position.assert_not_called()

        with DroneDriftCorrected("radio://mock", max_dist=0.8, max_target_radius=0.8) as drone:
            drone.goto(target)
            with self.assertRaisesRegex(ValueError, "within 0.8 m"):
                drone.goto(Position(0.81, 0.0, 0.5))
        wait_for_position.assert_called_once_with(target, 7.0)

    @patch("drone_control.drift_corrected.POSITION_GAIN", 1.0)
    def test_relative_correction_waypoint_points_toward_target(self):
        target = Position(0, 0, 0.3)
        self.assertEqual(_relative_correction_waypoint(Position(0.1, 0, 0.3), target, (0, 0, 0)), (-0.1, 0.0))
        self.assertEqual(_relative_correction_waypoint(target, target, (0, 0, 0)), (0.0, 0.0))

    def test_relative_correction_waypoint_limits_step_toward_distant_target(self):
        waypoint_xy = _relative_correction_waypoint(Position(0, 0, 0.3), Position(0.8, 0, 0.3), (0, 0, 0))
        self.assertAlmostEqual(waypoint_xy[0], 0.15)
        self.assertEqual(waypoint_xy[1], 0.0)

    @patch("drone_control.drift_corrected.POSITION_GAIN", 0.5)
    def test_position_gain_scales_the_correction_before_the_step_limit(self):
        position = Position(0.20, 0, 0.5)
        target = Position(0, 0, 0.5)
        self.assertEqual(_relative_correction_waypoint(position, target, (0, 0, 0)), (-0.10, 0.0))

    @patch("drone_control.drift_corrected.POSITION_GAIN", 1.0)
    def test_relative_correction_waypoint_brakes_before_predicted_crossing(self):
        waypoint_xy = _relative_correction_waypoint(Position(0, -0.055, 0.5), Position(0, 0, 0.5), (0, 0.26, 0))
        self.assertAlmostEqual(waypoint_xy[1], -0.01)

    @patch("drone_control.drift_corrected.POS_THRESH", 0.05)
    def test_relative_correction_waypoint_ignores_horizontal_error_up_to_five_centimetres(self):
        target = Position(0, 0, 0.5)
        velocity = (0.25, 0.0, 0.0)
        self.assertEqual(_relative_correction_waypoint(Position(0.05, 0, 0.5), target, velocity), (0.0, 0.0))
        self.assertNotEqual(_relative_correction_waypoint(Position(0.04, 0.04, 0.5), target, velocity), (0.0, 0.0))

    @patch("drone_control.drift_corrected.POSITION_GAIN", 1.0)
    def test_hover_corrects_position_error_at_low_estimated_speed(self):
        position = Position(0.10, 0, 0.5)
        target = Position(0, 0, 0.5)
        correction_x, correction_y = _relative_correction_waypoint(position, target, (0.02, 0, 0))
        self.assertAlmostEqual(correction_x, -0.105)
        self.assertEqual(correction_y, 0)
        self.assertEqual(_relative_correction_waypoint(position, target, (0, 0, 0)), (-0.10, 0))

    @patch("drone_control.drift_corrected.VERTICAL_SPEED", 10.0)
    @patch("drone_control.drone._DroneConnection")
    @patch("drone_control.drift_corrected.LogConfig")
    def test_goto_sends_horizontal_feedback_and_land_releases_control(self, log_config, connection):
        cf = connection.return_value.crazyflie
        flight = SimulatedFlight(cf)
        log_config.side_effect = flight.create_log
        cf.commander.send_position_setpoint.side_effect = flight.send_setpoint

        with DroneDriftCorrected("radio://mock", max_dist=0.25) as drone:
            self.assertIs(DroneDriftCorrected.goto, Drone.goto)
            drone.takeoff(0.30)
            drone.goto([0.25, 0.0, 0.30])
            self.assertTrue(flight.forward_command)
            drone.wait()
            self.assertFalse(drone.is_moving())
            self.assertAlmostEqual(drone.position.x, 0.25, delta=0.05)
            drone.land()

        cf.high_level_commander.go_to.assert_not_called()
        cf.commander.send_zdistance_setpoint.assert_not_called()
        cf.commander.send_stop_setpoint.assert_called_once()
        cf.supervisor.send_arming_request.assert_called_with(False)
        self.assertTrue(all(log.deleted for log in flight.logs.values()))
        connection.return_value.disconnect.assert_called_once()

    @patch("drone_control.drift_corrected.CALIBRATION_TIMEOUT", 0)
    @patch("drone_control.drone._DroneConnection")
    @patch("drone_control.drift_corrected.LogConfig")
    def test_calibration_timeout_cleans_up_without_arming(self, log_config, connection):
        cf = connection.return_value.crazyflie
        flight = SimulatedFlight(cf, calibrate=False)
        log_config.side_effect = flight.create_log
        with DroneDriftCorrected("radio://mock") as drone:
            with self.assertRaisesRegex(TimeoutError, "IMU calibration"):
                drone.takeoff()
        cf.supervisor.send_arming_request.assert_not_called()
        self.assertTrue(all(log.deleted for log in flight.logs.values()))

    @patch.object(Drone, "goto", autospec=True, side_effect=Drone.goto)
    @patch("drone_control.drone._DroneConnection")
    @patch("drone_control.drift_corrected.LogConfig")
    def test_ground_takeoff_uses_public_goto_and_holds_heading(self, log_config, connection, goto):
        cf = connection.return_value.crazyflie
        flight = SimulatedFlight(cf, starting_range_mm=0)
        flight.range_dropout = True
        flight.lateral_acceleration = 0.7
        flight.yaw = 20.0
        log_config.side_effect = flight.create_log
        cf.commander.send_position_setpoint.side_effect = flight.send_setpoint

        with DroneDriftCorrected("radio://mock") as drone:
            drone.takeoff(0.25)
            self.assertGreaterEqual(drone.position.z, 0.21)
            self.assertGreater(drone.position.y, 0.04)
            telemetry = drone.get_telemetry()
            self.assertIsNotNone(telemetry.correction_waypoint)
            self.assertLess(telemetry.correction_waypoint[1], 0.0)
            self.assertIsNotNone(telemetry.sent_waypoint)
            self.assertAlmostEqual(telemetry.sent_waypoint.y, flight.firmware_y + telemetry.correction_waypoint[1])
            self.assertIn("correction ΔXY", example_drift_corrected.format_flight_sample(telemetry))
            drone.land()
            firmware_correction = drone.get_telemetry().firmware_correction

        first_setpoint = cf.commander.send_position_setpoint.call_args_list[0].args
        self.assertEqual(first_setpoint[:2], (flight.firmware_x, flight.firmware_y))
        self.assertLess(first_setpoint[2], 0.01)
        self.assertEqual(first_setpoint[3], 0.0)
        setpoints = cf.commander.send_position_setpoint.call_args_list
        self.assertTrue(all(request.args[3] == 0.0 for request in setpoints))
        last_x, last_y, _, _ = setpoints[-1].args
        self.assertEqual(firmware_correction, (last_x - flight.firmware_x, last_y - flight.firmware_y))
        sent_waypoints = [call(drone, Position(*request.args[:3]), 0.0, correction=True) for request in setpoints]
        self.assertEqual(goto.call_args_list, sent_waypoints)
        self.assertEqual(cf.supervisor.send_arming_request.call_args_list, [call(True), call(False)])

    @patch("drone_control.drift_corrected.CALIBRATION_TIMEOUT", 0.1)
    @patch("drone_control.drift_corrected.WAYPOINT_TIMEOUT", 0.25)
    @patch("drone_control.drift_corrected.VERTICAL_SPEED", 2.0)
    @patch("drone_control.drone._DroneConnection")
    @patch("drone_control.drift_corrected.LogConfig")
    def test_ground_takeoff_stops_if_range_stays_at_zero(self, log_config, connection):
        cf = connection.return_value.crazyflie
        flight = SimulatedFlight(cf, starting_range_mm=0, range_works=False)
        log_config.side_effect = flight.create_log
        cf.commander.send_position_setpoint.side_effect = flight.send_setpoint

        with DroneDriftCorrected("radio://mock") as drone:
            with self.assertRaisesRegex(TimeoutError, "Z-ranger still reports 0 mm"):
                drone.takeoff(0.3)
            telemetry = drone.get_telemetry()
            self.assertEqual(telemetry.range_mm, 0.0)
            self.assertEqual(telemetry.battery_voltage, 4.0)
            self.assertEqual(telemetry.supervisor_info, 0x000A)
            self.assertAlmostEqual(telemetry.firmware_target_z, 0.15)
            self.assertEqual(telemetry.firmware_z, 0.0)
            self.assertEqual(telemetry.thrust, 25000.0)

        commanded_heights = [setpoint.args[2] for setpoint in cf.commander.send_position_setpoint.call_args_list]
        self.assertAlmostEqual(max(commanded_heights), 0.15)
        cf.commander.send_stop_setpoint.assert_called_once()
        self.assertEqual(cf.supervisor.send_arming_request.call_args_list, [call(True), call(False)])
