# --------------------------------------------------
# IMPORTS
# --------------------------------------------------

from __future__ import annotations

import logging
import numpy as np
import threading

from scipy.spatial.transform import Rotation as R
from transformation import Transformation

# --------------------------------------------------
# SETUP
# --------------------------------------------------

logger = logging.getLogger(__name__)

# --------------------------------------------------
# GRAVITY ALIGNMENT
# --------------------------------------------------

class GravityAlignment:
    """
        Creates a fixed transformation from FastLIO camera_init
        into a gravity-aligned world coordinate system.

        The alignment is initialized once per FastLIO session.
    """

    def __init__(self):
        """
            Estimates and stores the fixed rotation from the FastLIO
            camera_init coordinate system into a gravity-aligned world
            coordinate system.
        """

        self.lock = threading.Lock()
        self.initialized = False

        # transformation matrix: init coordinate system -> gravity aligned init coordinate system 
        self.rotation_camera_init_to_gravity = np.eye(3, dtype=np.float32)

        logger.info("GravityAlignment initialized.")

    # --------------------------------------------------
    # INITIALIZATION
    # --------------------------------------------------

    def initialize(self, imu_samples):
        """
            Estimates the gravity direction from IMU acceleration samples
            and determines the fixed rotation from camera_init into the
            gravity-aligned world coordinate system.

        """

        # estimate up vector in lidar coordinate system
        accelerations = np.array([acceleration for _, acceleration, _ in imu_samples], dtype=np.float32)
        mean_acceleration = np.mean(accelerations, axis=0)
        mean_norm = float(np.linalg.norm(mean_acceleration))
        measured_up_livox = (mean_acceleration/ mean_norm).astype(np.float32)

        # calucalte rotations matrix so that up vecotr is 0 0 1 in world livox coordinate system
        rotation_camera_init_to_gravity = self.calculate_leveling_rotation(measured_up_livox)

        with self.lock:
            self.rotation_camera_init_to_gravity=rotation_camera_init_to_gravity
            self.initialized = True

        logger.info("Gravity alignment initialized.\n")


    # --------------------------------------------------

    @staticmethod
    def calculate_leveling_rotation(measured_up_camera_init):
        """
            Calculates the rotation that aligns the measured up direction
            with the positive Z-axis.
        """

        measured_up_camera_init = np.asarray(measured_up_camera_init, dtype=np.float64)
        norm = np.linalg.norm(measured_up_camera_init)

        if norm <= 1e-6:
            raise ValueError("Measured up vector must not be zero.")

        measured_up_camera_init /= norm

        target_up = np.array([0.0, 0.0, 1.0], dtype=np.float64)
        leveling_rotation, _ = R.align_vectors(target_up.reshape(1, 3), measured_up_camera_init.reshape(1, 3))

        return leveling_rotation.as_matrix().astype(np.float32)

        
    # --------------------------------------------------

    def get_rotation(self) -> np.ndarray:
        """
            Returns the rotation from camera_init into gravity world.
        """
        with self.lock:
            if not self.initialized:
                raise RuntimeError("Gravity alignment is not initialized.")

            return self.rotation_camera_init_to_gravity

    # --------------------------------------------------

    def getInitStatus(self):
        """
            Returns the initalization status.
        """

        with self.lock:
            return self.initialized

    # --------------------------------------------------

    
    def reset(self):
        """
            Resets the gravity alignment for a new FastLIO session.
        """

        self.rotation_camera_init_to_gravity = np.eye(3, dtype=np.float32)
        self.initialized = False
        logger.info("Gravity alignment reset.")