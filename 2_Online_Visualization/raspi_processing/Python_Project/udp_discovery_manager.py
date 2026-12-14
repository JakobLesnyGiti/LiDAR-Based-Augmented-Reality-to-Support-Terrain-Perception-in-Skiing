# --------------------------------------------------
# IMPORTS
# --------------------------------------------------

import logging
import re
import subprocess
import time
import threading
from system_status_manager import System_Status_Manager

# --------------------------------------------------
# SETUP
# --------------------------------------------------

logger = logging.getLogger(__name__)

# --------------------------------------------------
# CONFIG
# --------------------------------------------------

# does need to be increased, more hz means less waiting time in the beginning because raspi finds beam pro faster
UDP_DISCOVERY_STATUS_HZ = 2 


BEAM_PRO_WIFI_INTERFACE = "wlan0"
BEAM_PRO_ETHERNET_INTERFACE = "enx9c69d3bc8ec7"
BEAM_PRO_ETHERNET_SUBNET = "192.168.2."

CONNECTION_MODE_AUTO = "AUTO"
CONNECTION_MODE_ETHERNET = "ETHERNET"
CONNECTION_MODE_HOTSPOT = "HOTSPOT"
# --------------------------------------------------
# UDP DISCOVERY MANAGER
# --------------------------------------------------

class UDP_Discovery_Manager:
    """

        Manages the UDP-based discovery of the Beam Pro device on the local network.

        The manager periodically determines the Beam Pro IP address from the current
        Wi-Fi routing information so that the Communicate Middelware can then send a 
        UDP discovery message containing the Raspi MAC address to the configured discovery port.

        This allows the Beam Pro Unity application to detect the Raspi and
        establish further communication using the ipo addressse of the Raspi to communicate via ROS.
    """

    def __init__(self, system_status_manager: System_Status_Manager):
        """
            Initializes the UDP discovery manager.
        """

        self.connection_mode = CONNECTION_MODE_AUTO
        self.beam_pro_ip = None
        self.beam_pro_ip_lock = threading.Lock()
        self.system_status_manager = system_status_manager

        logger.info("UDP_Discovery_Manager initialized")

    # --------------------------------------------------

    def run_udp_discovery(self):
        """
            Continuously determines and stores the current Beam Pro IP address.

            During AUTO mode, the first available connection is selected.

        """

        while True:

            try:
                beam_pro_ip, discovered_mode = self.find_beam_pro_ip()

                selected_mode = None

                with self.beam_pro_ip_lock:
                    self.beam_pro_ip = beam_pro_ip

                    if (
                        self.connection_mode == CONNECTION_MODE_AUTO
                        and discovered_mode is not None
                    ):
                        self.connection_mode = discovered_mode
                        selected_mode = discovered_mode

                if selected_mode is not None:
                    self.system_status_manager.set_connection_mode(selected_mode)

                    logger.info( "Automatic connection mode selected: %s", discovered_mode)

            except Exception:
                logger.exception("UDP discovery failed.")

            time.sleep(1.0 / UDP_DISCOVERY_STATUS_HZ)

    # --------------------------------------------------

    def find_beam_pro_ip_wifi(self):
        """
            Determines the Beam Pro IP address from the active Wi-Fi default route.
        """

        try:
            result = subprocess.run(
                [
                    "ip",
                    "-4",
                    "route",
                    "show",
                    "default",
                    "dev",
                    BEAM_PRO_WIFI_INTERFACE,
                ],

                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                text=True,
                timeout=2,
                check=False,
            )

        except (OSError, subprocess.TimeoutExpired) as error:

            logger.warning("Could not determine Beam Pro Wi-Fi IP: %s", error)
            return None

        if result.returncode != 0:
            return None

        match = re.search(
            r"\bvia\s+(\d+\.\d+\.\d+\.\d+)\b",
            result.stdout
        )

        if match is None:
            return None

        return match.group(1)

    # --------------------------------------------------

    def find_beam_pro_ip_ethernet(self):
        """
            Determines the Beam Pro IP address from the neighbor table
            of the dedicated Ethernet interface.
        """

        try:
            result = subprocess.run(
                [
                    "ip",
                    "-4",
                    "neigh",
                    "show",
                    "dev",
                    BEAM_PRO_ETHERNET_INTERFACE,
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                text=True,
                timeout=2,
                check=False,
            )

        except (OSError, subprocess.TimeoutExpired) as error:
            logger.warning(
                "Could not determine Beam Pro Ethernet IP: %s",
                error,
            )
            return None

        if result.returncode != 0:
            return None

        for line in result.stdout.splitlines():

            if "FAILED" in line or "INCOMPLETE" in line:
                continue

            match = re.match(
                r"(\d+\.\d+\.\d+\.\d+)",
                line,
            )

            if match is None:
                continue

            ip_address = match.group(1)

            if ip_address.startswith(BEAM_PRO_ETHERNET_SUBNET):
                return ip_address

        return None


    # --------------------------------------------------

    def find_beam_pro_ip(self):
        """
            Searches for the Beam Pro according to the selected connection mode.

            AUTO:
                Prefer Ethernet if available.
                Otherwise try the Beam Pro hotspot.


                                        AUTO
                                          ↓
                                Search for Ethernet
                                          ↓
                                     Not found
                                          ↓
                                  Search for Hotspot
                                          ↓
                                        Found
                                          ↓
                                connection_mode = HOTSPOT

                
        """

        with self.beam_pro_ip_lock:
            connection_mode = self.connection_mode

        # --------------------------------------------------
        # ETHERNET
        # --------------------------------------------------

        if connection_mode == CONNECTION_MODE_ETHERNET:
            beam_pro_ip = self.find_beam_pro_ip_ethernet()

            if beam_pro_ip is not None:
                return beam_pro_ip, CONNECTION_MODE_ETHERNET

            return None, None

        # --------------------------------------------------
        # HOTSPOT
        # --------------------------------------------------

        if connection_mode == CONNECTION_MODE_HOTSPOT:
            beam_pro_ip = self.find_beam_pro_ip_wifi()

            if beam_pro_ip is not None:
                return beam_pro_ip, CONNECTION_MODE_HOTSPOT

            return None, None

        # --------------------------------------------------
        # AUTO
        # --------------------------------------------------

        beam_pro_ip = self.find_beam_pro_ip_ethernet()

        if beam_pro_ip is not None:
            return beam_pro_ip, CONNECTION_MODE_ETHERNET

        beam_pro_ip = self.find_beam_pro_ip_wifi()

        if beam_pro_ip is not None:
            return beam_pro_ip, CONNECTION_MODE_HOTSPOT

        return None, None


    # --------------------------------------------------

    def get_beam_pro_ip(self):
        """
            Returns the latest known Beam Pro IP.
        """

        with self.beam_pro_ip_lock:
            return self.beam_pro_ip
        

     # --------------------------------------------------

    def set_connection_mode(self, mode: str):
        """
            Changes the Beam Pro connection mode and invalidates
            the IP address belonging to the previous link.
        """
        with self.beam_pro_ip_lock:

            # Do nothing if mode is already active.
            if self.connection_mode == mode:
                return

            # Remove IP from previous connection mode.
            self.connection_mode = mode
            self.beam_pro_ip = None

        logger.info("UDP discovery connection mode changed to %s", mode)

     # --------------------------------------------------

    def get_connection_mode(self):
        with self.beam_pro_ip_lock:
            return self.connection_mode



