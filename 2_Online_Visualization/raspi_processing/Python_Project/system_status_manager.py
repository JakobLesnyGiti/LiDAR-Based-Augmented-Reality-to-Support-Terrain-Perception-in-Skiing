# --------------------------------------------------
# IMPORTS
# --------------------------------------------------

import logging
import subprocess
import threading
import time

# --------------------------------------------------
# SETUP
# --------------------------------------------------

logger = logging.getLogger(__name__)

# --------------------------------------------------
# CONFIG
# --------------------------------------------------
 
# could be increased, because often better but cpu problematic
SYSTEM_STATUS_HZ = 30

ROS_TCP_PORT = 10000
LIDAR_IP_ADDRESS = "192.168.1.180"

HOTSPOT_NAME = "Beam Pro"

# Wifi hotspot needs to be turned on on beam pro
BEAM_PRO_ETHERNET_INTERFACE = "enx9c69d3bc8ec7"
BEAM_PRO_ETHERNET_SUBNET = "192.168.2."

CONNECTION_MODE_AUTO = "AUTO"
CONNECTION_MODE_ETHERNET = "ETHERNET"
CONNECTION_MODE_HOTSPOT = "HOTSPOT"

# --------------------------------------------------
# SYSTEM STATUS MANAGER
# --------------------------------------------------

class System_Status_Manager:
    """
        Monitors the availability of the main system components required by the application. 
        This is running in a thread because  ping and similar commands block timer and ros when taking to long.
        Therefore, this class can provides immediate response.

        The manager periodically checks the LiDAR connection, the connection to the Beam Pro
        hotspot, and the ROS TCP connection. The latest connection states are stored in a
        thread-safe manner and can be retrieved by by a ROS timer that publishes the current 
        system status to the Unity application.

    """
 
    def __init__(self):
        """
            Initializes the system status manager.
        """

        self.connection_mode = CONNECTION_MODE_AUTO

        self.lock = threading.Lock()

        # holds the latest connection link stats
        self.lidar_connected = False
        self.beam_pro_connected = False
        self.tcp_established = False

        logger.info("Pipeline_Manager initialized")


    # --------------------------------------------------

    def run_system_status(self):
        """
            Periodically checks the LiDAR, hotspot, and ROS TCP connections and updates the
            internally stored status values in a thread-safe manner. The monitoring frequency
            is defined by SYSTEM_STATUS_HZ.

            Used as method running in thread.
        """

        while True:

            lidar_connected = self.check_lidar()
            beam_pro_connected = self.check_beam_pro_connection()

            if beam_pro_connected:
                tcp_established = self.check_tcp_connection()
            else:
                tcp_established = False

            with self.lock:
                self.lidar_connected = lidar_connected
                self.beam_pro_connected = beam_pro_connected
                self.tcp_established = tcp_established

            # keep in mind: methods above are already blocking
            # therefore System Status Hz not too low
            time.sleep(1.0 / SYSTEM_STATUS_HZ)

    # --------------------------------------------------

    def get_status(self):
        """
            Returns the latest system connection states.
            Provides a thread-safe snapshot of the LiDAR, hotspot, and ROS TCP connection states
        """

        with self.lock:
            return (
                self.lidar_connected,
                self.beam_pro_connected,
                self.tcp_established,
            )

    # --------------------------------------------------

    def check_lidar(self):
        """
            Checks whether the LiDAR device is reachable over the network.
            Sends a single ping request to the configured LiDAR IP address and considers the
            LiDAR connected if the command completes successfully.
        """
        
        try:
            result = subprocess.run(
                [
                    "ping",
                    "-c",
                    "1",
                    "-W",
                    "1",
                    LIDAR_IP_ADDRESS,
                ],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=2,
                check=False,
            )

            return result.returncode == 0

        except (OSError, subprocess.TimeoutExpired) as error:

            logger.warning("LiDAR check failed: %s", error)
            return False

    # --------------------------------------------------

    def check_beam_pro_ethernet(self):
        """
            Checks whether the Beam Pro is present on the dedicated
            Ethernet interface.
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

            if result.returncode != 0:
                return False

            for line in result.stdout.splitlines():

                if "FAILED" in line or "INCOMPLETE" in line:
                    continue

                if line.startswith(BEAM_PRO_ETHERNET_SUBNET):
                    return True

            return False

        except (OSError, subprocess.TimeoutExpired) as error:

            logger.warning(
                "Beam Pro Ethernet check failed: %s",
                error,
            )

            return False
        
    # --------------------------------------------------

    def check_hotspot(self):
        """
            Checks whether the system is connected to the Beam Pro Wi-Fi hotspot.
        """

        try:
            result = subprocess.run(
                [
                    "nmcli",
                    "-t",
                    "-f",
                    "ACTIVE,SSID",
                    "dev",
                    "wifi",
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                text=True,
                timeout=4,
                check=False,
            )

            if result.returncode != 0:
                return False

            return any(
                line.strip() == f"yes:{HOTSPOT_NAME}"
                for line in result.stdout.splitlines()
            )

        except (OSError, subprocess.TimeoutExpired) as error:
            logger.warning("Hotspot check failed: %s", error)
            return False

    # --------------------------------------------------

    def check_beam_pro_connection(self):

        with self.lock:
            connection_mode = self.connection_mode

        if connection_mode == CONNECTION_MODE_ETHERNET:
            return self.check_beam_pro_ethernet()

        if connection_mode == CONNECTION_MODE_HOTSPOT:
            return self.check_hotspot()

        # AUTO mode
        if self.check_beam_pro_ethernet():
            return True

        return self.check_hotspot()

    # --------------------------------------------------

    def check_tcp_connection(self):
        """
            Checks whether an established ROS TCP connection currently exists.
            Inspects active TCP connections and verifies whether an established connection
            using the configured ROS TCP port is present.
        """

        try:
            result = subprocess.run(
                [
                    "ss",
                    "-tn",
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                text=True,
                timeout=6, # has to wait longer then commands before otherwise timeout
                check=False,
            )

            if result.returncode != 0:
                return False

            return any(
                "ESTAB" in line
                and f":{ROS_TCP_PORT}" in line
                for line in result.stdout.splitlines()
            )

        except (OSError, subprocess.TimeoutExpired) as error:

            logger.warning("TCP check failed: %s", error)
            return False

   # --------------------------------------------------

    def set_connection_mode(self, mode: str):
        """
            Updates the Beam Pro connection mode used for status checks
            and invalidates the previous connection state.
        """

        with self.lock:

            # Do nothing if mode is already active.
            if self.connection_mode == mode:
                return

            # old status belongs to the previous link
            self.beam_pro_connected = False
            self.tcp_established = False
            self.connection_mode = mode


        logger.info("System status connection mode changed to %s", mode)