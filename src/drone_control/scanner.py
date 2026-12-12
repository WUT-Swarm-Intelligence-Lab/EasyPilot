from __future__ import annotations

import logging
from dataclasses import dataclass

import cflib
from cflib.crtp import scan_interfaces

from drone_control.models import DroneInfo

logger = logging.getLogger(__name__)


@dataclass
class Scanner:
    def scan(self, addresses: tuple[int | None, ...] = (None,)) -> list[DroneInfo]:
        """Return unique Crazyflie URIs; None scans the default radio address."""
        cflib.crtp.init_drivers(enable_debug_driver=False)
        logger.info("Scanning for Crazyflie devices...")

        scan_results = []
        for address in addresses:
            scan_results.extend(scan_interfaces(address=address))

        drones = []
        seen_uris = set()

        for entry in scan_results:
            uri = entry[0] if isinstance(entry, (list, tuple)) else entry
            if not uri or uri in seen_uris:
                continue
            seen_uris.add(uri)
            info = DroneInfo(uri=uri)
            drones.append(info)
            logger.info("Found drone: %s", uri)

        logger.info("Scan complete: %d drone(s) found.", len(drones))
        return drones
