# --------------------------------------------------
# IMPORTS
# --------------------------------------------------

import time
import logging
import threading

# --------------------------------------------------
# SETUP
# --------------------------------------------------

logger = logging.getLogger(__name__)

# --------------------------------------------------
# FPS COUNTER
# --------------------------------------------------

class FPS_Counter:
    """
        This class is used to measure and log the FPS of different parts of the system.

        It keeps separate counters for:
            - incoming odometry messages
            - incoming pointcloud messages
            - the main processing pipeline
    """

    def __init__(self, interval: float = 5.0):
        """
            Initializes the FPS counter.
        """

        self.interval = interval
        self.summary_last_time = time.perf_counter()
        self.lock = threading.Lock()

        self.counters = {
            "0_receiving_odom": {
                "name": "Receiving Odom",
                "frame_count": 0,
                "fps": 0.0,
            },
            "1_receiving_pointcloud": {
                "name": "Receiving Pointcloud",
                "frame_count": 0,
                "fps": 0.0,
            },
            "4_pipeline": {
                "name": "Pipeline",
                "frame_count": 0,
                "fps": 0.0,
            },
        }

        logger.info("FPS_Counter initialized")

    # ----------------------------------------------

    def _tick(self, key: str):
        """
            Updates one FPS counter.

            This method is called internally by the public tick methods.
            If the configured interval has passed, all FPS values are updated
            and a summary is printed.

            Parameters:
                key:
                    Name of the counter that should be updated.

            Returns:
                Current FPS value of the selected counter.
        """

        now = time.perf_counter()

        with self.lock:
            if key not in self.counters:
                logger.warning("FPS counter key does not exist: %s", key)
                return 0.0

            counter = self.counters[key]
            counter["frame_count"] += 1

            elapsed = now - self.summary_last_time

            if elapsed >= self.interval:
                self._update_fps_values(elapsed)
                self._print_summary()
                self._reset_frame_counts()
                self.summary_last_time = now

            return counter["fps"]

    # ----------------------------------------------

    def _update_fps_values(self, elapsed: float):
        """
        Calculates the FPS value for every registered counter.

        Parameters:
            elapsed:
                Time in seconds since the last FPS summary.
        """

        if elapsed <= 0.0:
            return

        for counter in self.counters.values():
            counter["fps"] = counter["frame_count"] / elapsed

    # ----------------------------------------------

    def fps_pipe(self):

        return self.counters["4_pipeline"]["fps"]

    # ----------------------------------------------


    def _print_summary(self):
        """
        Prints all current FPS values to the logger.
        """

        for key, counter in self.counters.items():
            number = key.split("_", 1)[0]

            logger.info(
                "%s | %s: %.2f FPS",
                number,
                counter["name"],
                counter["fps"]
            )

        logger.info("------------------------------------------------")

    # ----------------------------------------------

    def _reset_frame_counts(self):
        """
        Resets all frame counters after the FPS values have been calculated.
        """

        for counter in self.counters.values():
            counter["frame_count"] = 0

    # ----------------------------------------------

    def tick_processing_pipeline(self):
        """
        Updates the FPS counter for the main processing pipeline.

        Returns:
            Current pipeline FPS.
        """

        return self._tick("4_pipeline")

    # ----------------------------------------------

    def tick_receiving_odom(self):
        """
        Updates the FPS counter for incoming odometry messages.

        Returns:
            Current odometry receiving FPS.
        """

        return self._tick("0_receiving_odom")

    # ----------------------------------------------

    def tick_receiving_pointcloud(self):
        """
        Updates the FPS counter for incoming pointcloud messages.

        Returns:
            Current pointcloud receiving FPS.
        """

        return self._tick("1_receiving_pointcloud")

    # ----------------------------------------------