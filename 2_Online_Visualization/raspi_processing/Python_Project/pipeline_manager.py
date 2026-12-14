# ------------------------------------------------
# IMPORTS
# --------------------------------------------------

import logging
import math
import time
import numpy as np

from fps_counter import FPS_Counter
from state_manager import State_Manager
from transformation import Transformation
from terrain_pathfinder import Terrain_Pathfinder
from ground_segmentation import Ground_Segmentation
from digital_terrain_model import Digital_Terrain_Model
from gravity_alignment import GravityAlignment
from commmunication_middelware import Communication_Middelware
from gravity_alignment import GravityAlignment
from performance_logger import PerformanceLogger

# --------------------------------------------------
# SETUP
# --------------------------------------------------

logger = logging.getLogger(__name__)


# --------------------------------------------------
# TUNING PARAMETERS
# --------------------------------------------------

# processing pipe
PROCESSING_PIPELINE_HZ = 10

# See the sensing-range Excel file for details on how this value was determined.
# Not more than 26 scans are required to cover the full relevant sensing history (assuming 48km/h skiing speed).
# Using a larger value would unnecessarily increase processing cost, since older
# scans become less relevant as the skier moves forward.
# At lower skiing speeds, more scans would be required to cover the same temporal
# history. However, this would not necessarily provide additional useful terrain
# information, since older scans may largely contain already observed areas.
DEFAULT_MERGED_SCAN_COUNT = 26

# flow vis
FLOW_VISUALIZATION_GRID_SIZE = 2.0
FOV_DEG_FLOW = 100.0  

# path recompute parameter
PATH_START_FORWARD_DISTANCE = 0.5
PATH_GOAL_REFRESH_DISTANCE = 2.5
PATH_DEVIATION_THRESHOLD = 4.0

# path general paramter
PATH_SEARCH_RADIUS = 10.0
PATH_CANDIDATE_ANGLE_STEP_DEG = 15.0
FOV_DEG_TRAJ = 70.0  
PATH_MIN_GOAL_DROP = 0.0

# --------------------------------------------------
# PIPELINE MANAGER
# --------------------------------------------------

class Pipeline_Manager:
    """

        Coordinates the complete LiDAR processing pipeline.

        The manager retrieves sensor data from the State Manager, applies the
        required coordinate transformations and ground segmentation, and forwards
        the processed terrain data to the selected visualization pipeline.

        Depending on the selected run mode, the processed ground point cloud is
        either converted into a regular terrain grid for flow visualization or
        into an adaptive quadtree for trajectory path planning.

        The manager also controls gravity-alignment initialization, processing rate,
        and reset behavior between FastLIO sessions.

    """

    def __init__(
        self,
        state_manager: State_Manager,
        communication_middelware: Communication_Middelware,
        fps_counter: FPS_Counter,
        DEBUG_MODE: bool,
        LOGGING_PERFORMANCE_DATA: bool,
        LOGGING_E2E: bool,
        system_manager,
        gravity_alignment_manager: GravityAlignment,
        transformation: Transformation):
        """
            Initializes the processing pipeline and its required components.
        """
                   
        self.DEBUG_MODE = DEBUG_MODE
        self.LOGGING_E2E = LOGGING_E2E

        # applications components
        self.fps_counter = fps_counter
        self.state_manager = state_manager
        self.system_manager = system_manager
        self.communication_middelware = communication_middelware

        self.transformation = transformation
        self.gravity_alignment = gravity_alignment_manager
        self.digital_terrain_model = Digital_Terrain_Model()
        self.ground_segmentation = Ground_Segmentation(fps_counter)
        self.terrain_pathfinder = Terrain_Pathfinder()

        # for performance logging: cpu, temp, runtime
        self.LOGGING_PERFORMANCE_DATA = LOGGING_PERFORMANCE_DATA
        self.performance_logger = None

        if self.LOGGING_PERFORMANCE_DATA:
            self.performance_logger = PerformanceLogger()

        logger.info("Pipeline_Manager initialized")

    # --------------------------------------------------

    def voxel_grid_downsample(self, points: np.ndarray, voxel_size: float):
        if points is None or len(points) == 0:
            return np.empty((0, 3), dtype=np.float32)

        voxel_indices = np.floor(points / voxel_size).astype(np.int32)

        voxel_indices -= voxel_indices.min(axis=0)

        max_y = int(voxel_indices[:, 1].max()) + 1
        max_z = int(voxel_indices[:, 2].max()) + 1

        keys = (
            voxel_indices[:, 0].astype(np.int64) * max_y * max_z
            + voxel_indices[:, 1].astype(np.int64) * max_z
            + voxel_indices[:, 2].astype(np.int64)
        )

        _, unique_indices = np.unique(keys, return_index=True)

        return points[unique_indices]
    
    # --------------------------------------------------
    # PROCESSING LOOP
    # --------------------------------------------------

    def run_preprocessing_data(self, mode, merged_scan_count):
        """
            Preprocesses the current LiDAR point cloud for the selected visualization mode.
        """
        t_start = time.perf_counter()

        # --------------------------------------------------
        # 1. GET DATA
        # --------------------------------------------------
        t0 = time.perf_counter()

        # get pointcloud
        current_pointcloud = self.state_manager.get_pointcloud_of_last_x_scan_cycles(merged_scan_count)
        pointcloud_world_init = current_pointcloud["pointcloud"]
        point_len_1 = len(pointcloud_world_init)
    
        # get odometry
        current_odom = self.state_manager.get_current_odom()
        pose_camera_init = current_odom["pose"]
        orientation_camera_init = current_odom["orientation"]


        frame_id = current_pointcloud["frame_id"]

        # gravity alignment rotation
        rotation_camera_init_to_gravity = self.gravity_alignment.get_rotation()

        t1 = time.perf_counter()

        pointcloud_world_init_downsampled = self.voxel_grid_downsample(pointcloud_world_init, 0.5)
        point_len_2 = len(pointcloud_world_init_downsampled)

        t2 = time.perf_counter()
        # --------------------------------------------------
        # 2. TRANSFROM DATA
        # --------------------------------------------------
    
        # init coordinate system -> gravity aligned init coordinate system 
        pointcloud_gravity_world = self.transformation.transform_points_camera_init_to_gravity_world(pointcloud_world_init_downsampled, rotation_camera_init_to_gravity)
        pose_gravity_world, orientation_gravity_world = self.transformation.transform_pose_camera_init_to_gravity_world(pose_camera_init, orientation_camera_init,rotation_camera_init_to_gravity)
            
        # gravity aligned init coordinate system -> gravity aligned lidar coordinate system
        # need to be in glasses frame becuase ground segmentation is height base depeneded
        points_gravity_glasses = self.transformation.transform_pointcloud_gravity_world_to_gravity_glasses(pose_gravity_world, orientation_gravity_world, pointcloud_gravity_world)
            

        t3 = time.perf_counter()

        if (points_gravity_glasses is None or len(points_gravity_glasses) == 0):
            return None

        points_glasses_front = []
        

        # --------------------------------------------------
        # 3. CLIP DATA
        # --------------------------------------------------

        if mode == "1":
            # reduce the field of points based on FOV_DEG
            half_fov_rad = np.deg2rad(FOV_DEG_FLOW / 2.0)
            angles = np.arctan2(points_gravity_glasses[:, 1], points_gravity_glasses[:, 0])
            mask = (points_gravity_glasses[:, 0] > 0) & (np.abs(angles) <= half_fov_rad)
            points_glasses_front = points_gravity_glasses[mask]
        elif mode == "2":
            # reduce the field of points based on FOV_DEG
            half_fov_rad = np.deg2rad(FOV_DEG_TRAJ / 2.0)
            angles = np.arctan2(points_gravity_glasses[:, 1], points_gravity_glasses[:, 0])
            mask = (points_gravity_glasses[:, 0] > 0) & (np.abs(angles) <= half_fov_rad)
            points_glasses_front = points_gravity_glasses[mask]
        else:
            return None

        t4 = time.perf_counter()


        if len(points_glasses_front) == 0:
            return None

        point_len_3 = len(points_glasses_front)

        #print(
        #     f"Preprocessing | "
         #    f"Get data: {(t1 - t0) * 1000:.2f} ms | "
         #    f"Downsample: {(t2 - t1) * 1000:.2f} ms ({point_len_1} -> {point_len_2} pts) | "
          #   f"Transform: {(t3 - t2) * 1000:.2f} ms | "
          #   f"Clip: {(t4 - t3) * 1000:.2f} ms ({point_len_2} -> {point_len_3} pts) | "
         #    f"Total: {(t4 - t_start) * 1000:.2f} ms"
         #)

        # --------------------------------------------------
        # 4. GROUND SEGMENT DATA
        # --------------------------------------------------
    
        # apply ground segmentation
        points_ground_segmented = self.ground_segmentation.segment_ground_fast_fast(points_glasses_front, 1, 60.0, 0.70, 3, 3, -1)

        t5 = time.perf_counter()    

        if (points_ground_segmented is None or len(points_ground_segmented) == 0):
            return None

        point_len_4 = len(points_ground_segmented)


        # --------------------------------------------------
        # 5. TRANSFORM DATA BACK TO aligned init coordinate system
        # --------------------------------------------------
   
        # gravity aligned lidar coordinate system -> gravity aligned init coordinate system
        points_ground_segmented_gravity_world = self.transformation.transform_pointcloud_gravity_glasses_to_gravity_world(pose_gravity_world, orientation_gravity_world, points_ground_segmented)

        t6 = time.perf_counter()


        # for performance logging
        preprocess_timings = {

            "get_ms":
                (t1 - t0) * 1000.0,

            "voxel_ms":
                (t2 - t1) * 1000.0,

            "transform_ms": (
                (t3 - t2)
                + (t6 - t5)
            ) * 1000.0,

            "clip_ms":
                (t4 - t3) * 1000.0,

            "ground_ms":
                (t5 - t4) * 1000.0,

            # Point counts for benchmark
            "merged_points":
                point_len_1,

            "voxel_points":
                point_len_2,

            "clipped_points":
                point_len_3,

            "ground_points":
                point_len_4,
        }


        # --------------------------------------------------
        # 6. PUBLISH AND RETURN FINISHED PROCESSING
        # --------------------------------------------------

        # ground segemented rviz2 
        if self.DEBUG_MODE:
            pointcloud_world_init = self.transformation.transform_points_gravity_world_to_camera_init(points_ground_segmented_gravity_world, rotation_camera_init_to_gravity)
            self.communication_middelware.publish_ground_pointcloud(pointcloud_world_init, frame_id="camera_init")

        # return 
        return pose_gravity_world, orientation_gravity_world, points_ground_segmented_gravity_world, preprocess_timings, frame_id
            
    
    # --------------------------------------------------
    # FLOW VISUALIZATION
    # --------------------------------------------------

    def run_flow_visualization(self, points_ground_segmented_world, frame_id):
        """
            Generates the flow visualization from the segmented ground point cloud.

            The ground points are converted into a static terrain grid. Each grid cell
            contains the local terrain information required to determine and visualize
            the downhill flow direction. The resulting grid is then published to the
            visualization client.
        """

        t0 = time.perf_counter()         
        leaves = self.digital_terrain_model.build_static_grid(points_ground_segmented_world, FLOW_VISUALIZATION_GRID_SIZE)
        t1 = time.perf_counter()
        
        self.communication_middelware.publish_grid(leaves, frame_id)
        t2 = time.perf_counter()

        return {
            "terrain_ms": (t1 - t0) * 1000.0,
            "path_ms": 0.0,
            "publish_ms": (t2 - t1) * 1000.0,
        }

    # --------------------------------------------------
    # TRAJECTORY VISUALIZATION
    # --------------------------------------------------

    def run_trajectory_visualization(self, pose, orientation, points_ground_segmented_world, frame_id):
        """
            Generates and publishes a stable trajectory visualization from the
            segmented ground point cloud.

            The ground points are converted into a quadtree terrain representation.
            The terrain pathfinder then determines candidate paths based on the current
            pose, orientation, terrain geometry, and configured path-search parameters.
            The resulting path candidates are published to the visualization client.
        """


        t0 = time.perf_counter()
        leaves = self.digital_terrain_model.build_quadtree(points_ground_segmented_world, 10, 0.25, 100, 0.20)
        t1 = time.perf_counter()
        
        if leaves is None or len(leaves) == 0:
            return

        
        start_leaf, goal_leaf, path_leaves, path_cost, candidates = self.terrain_pathfinder.get_stable_path(
            leaves,
            pose,
            orientation,

            PATH_START_FORWARD_DISTANCE,
            PATH_SEARCH_RADIUS,
            PATH_CANDIDATE_ANGLE_STEP_DEG,
            PATH_GOAL_REFRESH_DISTANCE,
            PATH_DEVIATION_THRESHOLD,
            PATH_MIN_GOAL_DROP,

            20.0,
            12.0,

            3000.0,
            5000.0,
            4000.0,
            6000.0,
            0.05
        )

        t2 = time.perf_counter()

        self.communication_middelware.publish_path(candidates, frame_id)

        t3 = time.perf_counter()

        return {
            "terrain_ms": (t1 - t0) * 1000.0,
            "path_ms": (t2 - t1) * 1000.0,
            "publish_ms": (t3 - t2) * 1000.0,
        }

    # --------------------------------------------------

    def sleep_to_pipeline_rate(self, start_time):
        """
            Makes the run processing pipeline run in PROCESSING_PIPELINE_HZ Hertz.
        """
        elapsed = time.monotonic() - start_time
        sleep_time = max(0.0, (1.0 / PROCESSING_PIPELINE_HZ) - elapsed)
        time.sleep(sleep_time)

    # --------------------------------------------------
   
    def run_processing_pipeline(self):
        """
            Continuously processes incoming LiDAR data according to the selected run mode.
            Processing starts only after FastLIO has been initialized and a visualization mode has been selected.
        """
        
        logger.info("Processing pipeline successfully started.")
    
        while True:
            try:
               

                start_time = time.monotonic()

                # wait for fastlio start - managed by system manager
                if not self.system_manager.has_fast_lio_started():
                    self.sleep_to_pipeline_rate(start_time)
                    continue

                # wait for gravity alignment, this method gives impuls to initialize
                if not self.gravity_alignment.getInitStatus():
                    imu_samples = self.state_manager.get_imu_samples(200)

                    if len(imu_samples) < 200:
                        self.sleep_to_pipeline_rate(start_time)
                        continue

                    self.gravity_alignment.initialize(imu_samples)

                    if not self.gravity_alignment.getInitStatus():
                        self.sleep_to_pipeline_rate(start_time)
                        continue


                processing_start = time.perf_counter()
                
                # Get run mode
                mode = self.communication_middelware.get_selected_run_mode()
                    
                # Mode 0 means that no pointcloud processing is needed.
                if mode == "0":
                    self.sleep_to_pipeline_rate(start_time)
                    continue


                # --------------------------------------------------
                # PERFORMANCE BENCHMARK STATE
                # --------------------------------------------------

                if self.performance_logger is not None:

                    # During benchmark cooldown the processing
                    # pipeline is intentionally paused.
                    if not self.performance_logger.should_process():

                        self.sleep_to_pipeline_rate(start_time)
                        continue

                # --------------------------------------------------
                # GET CURRENT MERGED SCAN COUNT
                # --------------------------------------------------

                if self.performance_logger is not None:
                    merged_scan_count = self.performance_logger.get_current_scan_count()
                else:
                    merged_scan_count = DEFAULT_MERGED_SCAN_COUNT
                    

                # --------------------------------------------------
                # WAIT UNTIL REQUIRED SCANS ARE AVAILABLE
                # --------------------------------------------------

                if (self.state_manager.get_pointcloud_buffer_length()< merged_scan_count):
                    self.sleep_to_pipeline_rate(start_time)
                    continue


                # Processes data
                preprocessing_result = self.run_preprocessing_data(mode, merged_scan_count)


                if preprocessing_result is None:
                    self.sleep_to_pipeline_rate(start_time)
                    continue

                pose, orientation, points_ground_segmented_world, timings, frame_id = preprocessing_result

    
                if mode == "1":
                    visualization_timings = self.run_flow_visualization(points_ground_segmented_world, frame_id)
                elif mode == "2":
                    visualization_timings = self.run_trajectory_visualization(pose, orientation, points_ground_segmented_world, frame_id)

                if visualization_timings is None:
                    self.sleep_to_pipeline_rate(start_time)
                    continue


                processing_end = time.perf_counter()
                total_ms = (processing_end - processing_start) * 1000.0

                # Add visualization measurements
                timings.update(visualization_timings)

                # Add complete pipeline time
                timings["total_ms"] = total_ms


                # -----------------------------------------
                # Write performance log
                # -----------------------------------------

                if self.performance_logger is not None:
                    self.performance_logger.log_frame(
                        mode,
                        timings
                    )

                    
                # count only successfully processed frames
                self.fps_counter.tick_processing_pipeline()

                # limit processing loop rate
                self.sleep_to_pipeline_rate(start_time)


            except Exception:
                logger.exception("Unhandled processing pipeline error.")
                time.sleep(0.1)
    

    # --------------------------------------------------
    # RESTART FASTLIO SYSTEM
    # --------------------------------------------------

    def reset_processing_state(self):
        """
            Removes processing state belonging to the previous
            FastLIO camera_init coordinate system.
        """

        self.gravity_alignment.reset()
        self.digital_terrain_model.clear()
        self.terrain_pathfinder = Terrain_Pathfinder()

        logger.info("Pipeline processing state reset.")