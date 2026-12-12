from __future__ import annotations

import time
import logging
import threading
from dataclasses import dataclass, field

from cflib.crazyflie.log import LogConfig
from cflib.crazyflie import Crazyflie
import cflib.crtp

logger = logging.getLogger(__name__)

class DroneSensor:
    group_name: str

    def __init__(self, on_data : callable | None = None) -> None:
        self.logGroup = LogConfig(name=self.group_name, period_in_ms=20)
        if on_data:
            self.logGroup.data_received_cb.add_callback(on_data)

    def add_cb(self, callback: callable) -> None:
        self.logGroup.data_received_cb.add_callback(callback)

class ImuSensor(DroneSensor):

    def __init__(self, on_data: callable | None = None) -> None:
        self.group_name = "Accelerometer"
        super().__init__(on_data)
        self.logGroup.add_variable("acc.x", "float")
        self.logGroup.add_variable("acc.y", "float")
        self.logGroup.add_variable("acc.z", "float")
        self.logGroup.add_variable("gyro.x", "float")
        self.logGroup.add_variable("gyro.y", "float")
        self.logGroup.add_variable("gyro.z", "float")

    def getLogGroup(self) -> LogConfig:
        return self.logGroup

class AttitudeSensor(DroneSensor):

    def __init__(self, on_data: callable | None = None) -> None:
        self.group_name = "Attitude"
        super().__init__(on_data)
        self.logGroup.add_variable("stabilizer.roll", "float")
        self.logGroup.add_variable("stabilizer.pitch", "float")
        self.logGroup.add_variable("stabilizer.yaw", "float")

    def getLogGroup(self) -> LogConfig:
        return self.logGroup



@dataclass
class DroneConnection:
    uri: str
    _cf: Crazyflie = field(init=False, repr=False)
    _connected: bool = field(default=False, init=False, repr=False)
    _connected_event: threading.Event = field(default_factory=threading.Event, init=False, repr=False)
    _connection_error: str | None = field(default=None, init=False, repr=False)
    sensorGroups: list[DroneSensor] = field(default_factory=list)

    def __init__(self, uri: str) -> None:
        cflib.crtp.init_drivers()
        self.uri = uri
        self._connected = False
        self._connected_event = threading.Event()
        self._connection_error = None
        self.sensorGroups = []
        self._cf = Crazyflie()
        self._cf.connected.add_callback(self._on_connected)
        self._cf.disconnected.add_callback(self._on_disconnected)
        self._cf.connection_failed.add_callback(self._on_connection_failed)
        self._cf.connection_lost.add_callback(self._on_disconnected)

    def add_sensor_group(self, sensorGroup: DroneSensor) -> None:
        self.sensorGroups.append(sensorGroup)
        if self._connected:
            self._start_sensor_group(sensorGroup)

    def _start_all_sensors(self) -> None:
        for sensorGroup in self.sensorGroups:
            self._start_sensor_group(sensorGroup)

    def _start_sensor_group(self, sensorGroup: DroneSensor) -> None:
        log = sensorGroup.getLogGroup()
        self._cf.log.add_config(log)
        log.start()

    @property
    def is_connected(self) -> bool:
        return self._connected

    @property
    def crazyflie(self) -> Crazyflie:
        return self._cf

    def connect(self, timeout: float = 10.0) -> None:
        start_time = time.time()
        while not self._connected and timeout > time.time() - start_time:
            try: 
                self.__connection_protocol(timeout=timeout)
            except Exception as e:
                logger.error("Connection attempt failed: %s", e)
                time.sleep(1)  # Wait a bit before retrying

    def __connection_protocol(self, timeout: float = 10.0) -> None:
        if self._connected:
            logger.warning("Already connected to %s", self.uri)
            return

        logger.info("Connecting to %s...", self.uri)

        self._connection_error = None
        self._connected_event.clear()
        self._cf.open_link(self.uri)
        self._connected = True

        if not self._connected_event.wait(timeout=timeout):
            self._cf.close_link()
            raise TimeoutError(f"Connection to {self.uri} timed out after {timeout}s")
        if not self._connected:
            reason = self._connection_error or "Link closed during setup"
            raise ConnectionError(f"Connection failed to {self.uri}: {reason}")

        for sensorGroup in self.sensorGroups:
            self._start_sensor_group(sensorGroup)

        self._start_all_sensors()
        logger.info("Connected to %s", self.uri)

    def disconnect(self) -> None:
        if not self._connected:
            return

        logger.info("Disconnecting from %s...", self.uri)
        self._cf.close_link()
        self._connected = False
        logger.info("Disconnected from %s", self.uri)

    def _on_connected(self, uri: str) -> None:
        self._connected = True
        self._connected_event.set()
        logger.info("Link connected: %s", uri)

    def _on_disconnected(self, uri: str) -> None:
        self._connected = False
        logger.info("Link disconnected: %s", uri)

    def _on_connection_failed(self, uri: str, msg: str) -> None:
        self._connected = False
        self._connection_error = msg
        self._connected_event.set()

    def __enter__(self) -> DroneConnection:
        self.connect()
        return self

    def __exit__(self, *args: object) -> None:
        self.disconnect()
