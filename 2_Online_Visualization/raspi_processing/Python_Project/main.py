"""
    Entry-Point for running the whole system on raspi.

    Class Overview:
        - System Manager:
          Starts FastLIO2, ROS2, the TCP endpoint, and the processing pipeline.

        - Communication Channel:
          Handles communication between the LiDAR, Raspberry Pi, XREAL Glasses and ROS2 subscriptions.

        - State Manager:
          Stores the latest odometry data and the registered point cloud.

        - Transformation:
          Transforms pointclouds between different coordinate frames.

        - Ground Segmentation:
          Extracts the ski slope or ground surface from the point cloud.

        - Pipeline Manager:
          Retrieves, transforms, filters, and sends the final extracted data to the tcp endpoint.

        - FPS Counter:
          Logs FPS information for performance-critical parts of the program.
        
        - Digital Terrain Model:
          Represents the point cloud in a quadtree structure for efficient spatial processing.

        - Terrain Pathfinder:
          Finds the path down the piste with the highest slope.

       -  Gravity Alignment:
          Calculates the Up Vector for a gravity aligned coordinate system. 
       
       -  Pose Extrapolator:
          Extrapolates the odometry of the lidar because fastlio is only limited to 10Hz.

       -  UDP Discovery Manager: 
          Raspi sends udp packets to beam pro unity application so that beam pro knows ip addresse of raspi.
"""

# --------------------------------------------------
# IMPORTS
# --------------------------------------------------

import time
import logging
import subprocess
from system_manager import System_Manager

# --------------------------------------------------
# SETUP
# --------------------------------------------------

# NOTE: turn off for run on raspi
DEBUG_MODE = False
LOGGING_PERFORMANCE_DATA = False # folder performance_logs
LOGGING_E2E = False

# --------------------------------------------------

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(name)s: %(message)s"
)
logger = logging.getLogger(__name__)

# --------------------------------------------------
# RUN THE SYSTEM
# --------------------------------------------------

def stopSystem():
    cmd = """
            pkill -INT -f "livox_ros_driver2_node"
            pkill -INT -f "default_server_endpoint"
            pkill -INT -f "fastlio_mapping"
            pkill -INT -f "rviz2"
            
          """
  
    subprocess.run(cmd, 
                   stdout=subprocess.DEVNULL,
                   stderr=subprocess.DEVNULL,
                   shell=True, 
                   executable="/bin/bash")
    
# --------------------------------------------------

def main():
    """
      Starts the main process.
    """
    logger.info("==================================== CLASS INITIALIZATION ====================================")

    system_manager = System_Manager(DEBUG_MODE, LOGGING_PERFORMANCE_DATA, LOGGING_E2E)
    system_manager.start_wake_up_routine()

    try:
        while True:
            time.sleep(1000)

    except KeyboardInterrupt:
        stopSystem()
        logger.warning("System stopped with terminal command Ctrl+C")


# --------------------------------------------------

if __name__ == "__main__":
    main()

