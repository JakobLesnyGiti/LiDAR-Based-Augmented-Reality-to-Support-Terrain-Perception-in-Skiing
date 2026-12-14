# --------------------------------------------------
# IMPORTS
# --------------------------------------------------

from __future__ import annotations

import logging
import threading
import numpy as np
from collections import deque
from fps_counter import FPS_Counter

# --------------------------------------------------
# SETUP
# --------------------------------------------------

logger = logging.getLogger(__name__)

# --------------------------------------------------
# TUNING PARAMETERS
# --------------------------------------------------

SAVE_LAST_X_SCAN_CYCLES = 30
SAVE_LAST_X_ODOM_MESSAGES = 30
SAVE_LAST_X_IMU_MESSAGES = 200

# --------------------------------------------------
# STATE MANAGER
# --------------------------------------------------

class State_Manager:
    """
        The State Manager keeps bounded, thread-safe buffers for odometry,
        pointcloud, and IMU messages. It provides access to recent sensor data
        required by the processing pipeline and keeps additional state used for
        FastLIO restart and prediction handling.
    """

    def __init__(self, fps_counter: FPS_Counter, DEBUG_MODE: bool, LOGGING_E2E: bool):
        """
            Initializes the state manager, sensor buffers, thread locks,
            runtime state variables, and the FPS counter reference.
        """

        
        self.DEBUG_MODE = DEBUG_MODE
        self.LOGGING_E2E = LOGGING_E2E
        self.fps_counter = fps_counter

        # saves odometry packets
        self.odom_buffer = deque(maxlen=SAVE_LAST_X_ODOM_MESSAGES)
        self.odom_mutex = threading.RLock()

        # This counter must never be reset to zero during a
        # FastLIO restart. System_Manager uses it to detect
        # whether a genuinely new odometry message arrived.
        self.odometry_generation = 0
        
        # saves pointcloud packets
        self.pointcloud_buffer = deque(maxlen=SAVE_LAST_X_SCAN_CYCLES)
        self.pointcloud_mutex = threading.RLock()

        # saves imu packets, used for gravity alignment
        self.imu_buffer = deque(maxlen=SAVE_LAST_X_IMU_MESSAGES)
        self.imu_mutex = threading.RLock()

        self.fastLioHasStarted = False

        logger.info("State_Manager initialized.")


    # --------------------------------------------------
    # POINTCLOUD
    # --------------------------------------------------

    def set_pointcloud(self, points, timestamp, frame_id=None):
        """
            Stores one FastLIO pointcloud message in the pointcloud buffer.
        """

        if points is None:
            return

        with self.pointcloud_mutex:
            self.pointcloud_buffer.append((timestamp, points, frame_id))

        self.fps_counter.tick_receiving_pointcloud()

    # --------------------------------------------------

    def get_pointcloud_of_last_x_scan_cycles(self, last_x_scan_cycles):
        """
            Returns a merged pointcloud of the last x scan cycles.
        """

        if last_x_scan_cycles <= 0:
            return {
                "pointcloud": np.empty((0, 3), dtype=np.float32),
                "timestamp": {"sec": 0, "nanosec": 0},
                "frame_id": None
            }


        # return only required parts of buffer
        with self.pointcloud_mutex:

            buffer_length = len(self.pointcloud_buffer)

            if buffer_length == 0:
                return {
                    "pointcloud": np.empty((0, 3), dtype=np.float32),
                    "timestamp": {"sec": 0, "nanosec": 0},
                    "frame_id": None,
                }

            count = min(last_x_scan_cycles, buffer_length)

            selected_entries = [self.pointcloud_buffer[index] for index in range(buffer_length - count, buffer_length)]


        # merge pointcloud by getting points in tupel per scan
        merged_pointcloud = np.vstack([entry[1] for entry in selected_entries])

        return {
            "pointcloud": merged_pointcloud,
            "timestamp": selected_entries[-1][0],
            "frame_id": selected_entries[-1][2],
        }

    # --------------------------------------------------

    def get_pointcloud_buffer_length(self):
        """
            Returns the current number of stored pointcloud scan cycles.
        """

        with self.pointcloud_mutex:
            return len(self.pointcloud_buffer)

    # --------------------------------------------------
    # ODOMETRY
    # --------------------------------------------------

    def set_current_odom(self, pose, orientation, timestamp):
        """
            Stores one FastLIO odometry message in the odometry buffer
        """

        if pose is None or orientation is None:
            return

        with self.odom_mutex:
            self.odom_buffer.append((timestamp, pose, orientation))
            self.odometry_generation += 1


    # --------------------------------------------------

    def get_current_odom(self):
        """
            Returns the latest odometry message.
        """

        with self.odom_mutex:
            if not self.odom_buffer:
                return {"pose": None, "orientation": None, "timestamp": None}

            timestamp, pose, orientation = self.odom_buffer[-1]

            return {
                "pose": pose,
                "orientation": orientation,
                "timestamp": timestamp,
            }


    # --------------------------------------------------

    def get_odometry_generation(self):
        """
            Returns the total number of received odometry messages.
        """

        with self.odom_mutex:
            return self.odometry_generation

    # --------------------------------------------------
    # IMU
    # --------------------------------------------------

    def set_imu_measurement(self, linear_acceleration, angular_velocity, timestamp):
        """
            Stores one FastLIO imu message in the imu buffer
        """
    
        if (not np.all(np.isfinite(linear_acceleration))
                or not np.all(np.isfinite(angular_velocity))):
                return
    
        with self.imu_mutex:
            self.imu_buffer.append((timestamp, linear_acceleration, angular_velocity))


    # --------------------------------------------------

    def get_imu_samples(self, count):
        """
            Returns up to the requested number of most recent IMU messages.
        """

        if count <= 0:
            return []

        with self.imu_mutex:

            buffer_length = len(self.imu_buffer)

            if buffer_length == 0:
                return []

            count = min(count, buffer_length)

            return list(self.imu_buffer)[-count:]

    # --------------------------------------------------
    # RESTART FASTLIO SYSTEM
    # --------------------------------------------------

    def reset_sensor_state(self):
        """
            Removes all sensor data belonging to the previous
            FastLIO coordinate system.
        """

        with self.odom_mutex:
            with self.pointcloud_mutex:
                with self.imu_mutex:
                            self.imu_buffer.clear()
                            self.odom_buffer.clear()
                            self.pointcloud_buffer.clear()

        logger.info("State_Manager sensor buffers reset.")
