"""
What the script does:
    1.) Odometry of the Lidar
    2.) Transformation Pointcloud from World to Camera Frame
    3.) Project Points to perspective view
    4.) SIMPLE 2D Slope Ahead HUD
    5.) COMPLEX 3D Visualizations (Heatmap + Arrows)
    6.) Rendering of the video (only in offline run)

0. Prerequisites:
    - adjust paths in the script

1. Input:
    - Equirectangular Video

2. Run:
    - To run this script follow the README file in "./Insta360_SIM/README.md"
    - Then you can run with:
        cd /home/jakoblesny/Documents/Bachelorarbeit/outdoar/ar-visualization-pipeline/1_Camera_Pointcloud_Alignment/Insta360_SIM
        python3 "./03_odom_transform_project_pipeline/main.py"

3. Output:
    - Perspective Video with SIMPLE 2D Overlay + COMPLEX 3D Visualizations
"""

# --------------------------------------------------
# IMPORTS
# --------------------------------------------------

import rclpy
from pipeline_manager_offline import PipelineManagerOffline

# --------------------------------------------------
# SETUP
# --------------------------------------------------

PROCESSING_TYPE = "online"

# --------------------------------------------------
# START PROCESSING OFFLINE VS ONLINE PIPELINE
# --------------------------------------------------

def main():
    rclpy.init()

    try:
        manager = PipelineManagerOffline()
        manager.run_processing_offline()

    except KeyboardInterrupt:
        print("[INFO] Stopped by user.")

    finally:
        rclpy.shutdown()

# --------------------------------------------------

if __name__ == "__main__":
    main()