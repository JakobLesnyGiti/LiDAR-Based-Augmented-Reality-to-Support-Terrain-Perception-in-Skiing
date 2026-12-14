# --------------------------------------------------
# IMPORTS
# --------------------------------------------------
from typing import Iterator
import time
import json

import cv2
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from odometry import Odometry
from transform import Transform
from visualizer import Visualizer
from ground_segmentation import GroundSegmentation
from projection import Projection, OUTPUT_FPS, PERSPECTIVE_WIDTH, PERSPECTIVE_HEIGHT

# --------------------------------------------------
# SETUP
# --------------------------------------------------

PATH_LASER_MAP = "/home/jakoblesny/Documents/Bachelorarbeit/outdoar/ar-visualization-pipeline/1_Camera_Pointcloud_Alignment/Insta360_SIM/OUTPUT/laser_map.las"
PATH_ROSBAG = "/home/jakoblesny/Documents/Bachelorarbeit/outdoar/ar-visualization-pipeline/1_Camera_Pointcloud_Alignment/Insta360_SIM/OUTPUT/total_bag"
PATH_OUTPUT_VIDEO = "/home/jakoblesny/Documents/Bachelorarbeit/outdoar/ar-visualization-pipeline/1_Camera_Pointcloud_Alignment/Insta360_SIM/OUTPUT/projected_output_perspective.mp4"

IMAGE_TOPIC = "/video/image/compressed"
ODOM_TOPIC = "/Odometry"

# preview
SHOW_PREVIEW = False
DISPLAY_SCALE = 0.6
PREVIEW_WINDOW_NAME = "Perspective Preview"

ENABLE_VIDEO_WRITE = False

# --------------------------------------------------
# ROS2 GRID PUBLISHER
# --------------------------------------------------
class SimpleGridPublisher(Node):
    def __init__(self, topic_name: str = "/grid"):
        super().__init__("simple_grid_publisher")
        self.pub = self.create_publisher(String, topic_name, 10)

    def publish_grid(self, grid_payload: dict):
        print("Grid Published")
        msg = String()
        msg.data = json.dumps(grid_payload)
        self.pub.publish(msg)

        self.get_logger().info(
            f"Published {len(grid_payload.get('entities', []))} grid cells | "
            f"averagedSlopeInKorridor={grid_payload.get('averagedSlopeInKorridor', 0.0):.2f}"
        )


class PipelineManagerOffline:
    def __init__(self):
        self.transform = Transform()
        self.ground_segmentation = GroundSegmentation()
        self.visualizer = Visualizer()
        self.projection = Projection(self.transform)
        self.odometry = Odometry(PATH_LASER_MAP, PATH_ROSBAG, IMAGE_TOPIC, ODOM_TOPIC)
        self.iterator_frame_odom_mapping = self.odometry.get_iter_frame_odom_mapping()

        # ROS2 publisher
        self.grid_publisher = SimpleGridPublisher(topic_name="/grid")

    def build_grid_publish_payload(
        self,
        grid_local: dict,
        averaged_slope_in_korridor: float,
        frame_id: str = "lidar_gravity",
    ) -> dict:
        """
        Build JSON payload in local LiDAR gravity-aligned frame.
        """
        entities = []

        for cell in grid_local.get("entities", []):
            center_local = np.asarray(cell["center_world"], dtype=np.float32).reshape(3,)
            downhill_dir_local = np.asarray(
                cell["downhill_dir_world_xy"],
                dtype=np.float32,
            ).reshape(2,)

            entities.append({
                "center_x": float(center_local[0]),
                "center_y": float(center_local[1]),
                "z_mean": float(center_local[2]),
                "slope": float(cell["slope_deg"]),
                "gradient_downhill_dir_x": float(downhill_dir_local[0]),
                "gradient_downhill_dir_y": float(downhill_dir_local[1]),
            })

        return {
            "frame_id": frame_id,
            "cell_size": float(grid_local["cell_size"]),
            "averagedSlopeInKorridor": float(averaged_slope_in_korridor),
            "entities": entities,
        }

    def show_pointcloud_viewer(self, points: np.ndarray):
        """
        Zeigt eine Punktwolke mit Open3D an.

        Parameter:
        ----------
        points : np.ndarray
                Array der Form (N, 3) mit XYZ-Koordinaten.
        """
        if len(points) == 0:
            print("Keine Punkte vorhanden – Viewer wird nicht geöffnet.")
            return

        points = points.astype(np.float64)

        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points)

        print(f"Viewer startet mit {len(points)} Punkten ...")

        coordinate_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=1.0)

        o3d.visualization.draw_geometries(
            [pcd, coordinate_frame],
            window_name="Laser Map Viewer",
            width=1280,
            height=720
        )

    def get_relevant_points(
        self,
        position_xyz: np.ndarray,
        laser_map: np.ndarray,
        radius: float,
    ) -> np.ndarray:
        if len(laser_map) == 0:
            return np.empty((0, 3), dtype=np.float32)

        laser_tree = cKDTree(laser_map)
        idx = laser_tree.query_ball_point(position_xyz, radius)

        if not idx:
            return np.empty((0, 3), dtype=np.float32)

        return laser_map[idx].astype(np.float32)
    

    def compute_grid_centers_to_yaw_gravity_aligned(self, grid_world: np.array, pos: np.array, quat: np.array):
        grid_local_yaw_entities = []
        if len(grid_world["entities"]) > 0:
            centers_world = np.asarray(
                [cell["center_world"] for cell in grid_world["entities"]],
                dtype=np.float32,
            )

            centers_local_yaw = self.transform.world_to_local_yaw_aligned(
                centers_world,
                pos,
                quat,
            )

            for cell, center_local in zip(grid_world["entities"], centers_local_yaw):
                grid_local_yaw_entities.append({
                    "center_world": center_local.astype(np.float32),
                    "z_mean": float(cell["z_mean"]),
                    "slope_deg": float(cell["slope_deg"]),
                    "downhill_dir_world_xy": cell["downhill_dir_world_xy"],
                })

        return {
            "frame_id": "local_yaw",
            "cell_size": float(grid_world["cell_size"]),
            "entities": grid_local_yaw_entities,
        }


    def process_frame(
        self,
        eq_frame: np.ndarray,
        pos: np.ndarray,
        quat: np.ndarray,
        ) -> np.ndarray:
        """
        Wieder wie vorher:

        1.) relevante Punkte aus Welt holen
        2.) world -> local yaw gravity aligned
        3.) ground segmentation in local yaw gravity aligned
        4.) grid + slope corridor ebenfalls in local yaw gravity aligned
        5.) arrows ebenfalls in local yaw gravity aligned
        6.) alles zurück nach world
        7.) world -> camera
        8.) projection + HUD
        """

        # needs to be improved tile based
        laser_map_world = self.odometry.get_laser_map().astype(np.float32)
        relevant_points_world = self.get_relevant_points(pos, laser_map_world, 50.0)

        # world -> local yaw gravity aligned
        relevant_points_local_yaw = self.transform.world_to_local_yaw_aligned(
                relevant_points_world,
                pos,
                quat,
        )

        # for ground segmenation is a gravity yaw algined coord necessary
        ground_points_local_yaw = self.ground_segmentation.run_ground_segmentation_pipeline(
        relevant_points_local_yaw,
        )

        grid_local_yaw = self.ground_segmentation.build_world_grid(
        ground_points_local_yaw,
        cell_size=2.0,
        )

        averaged_slope_in_korridor = self.ground_segmentation.compute_corridor_slope_from_local_yaw_grid(
        grid_local_yaw,
        )

        # arrows also in local yaw gravity aligned frame
        arrow_shafts_local_yaw, arrow_tips_local_yaw = self.visualizer.build_arrow_pointcloud_from_world_grid(
                grid_local_yaw
        )

        # local yaw gravity aligned -> world
        ground_points_world = self.transform.local_yaw_aligned_to_world(
                ground_points_local_yaw,
                pos,
                quat,
        )

        shaft_world = self.transform.local_yaw_aligned_to_world(
                arrow_shafts_local_yaw,
                pos,
                quat,
        )

        tip_world = self.transform.local_yaw_aligned_to_world(
                arrow_tips_local_yaw,
                pos,
                quat,
        )

        # Für Projektion in Kamera
        pointcloud_cam = self.transform.world_to_camera(
                ground_points_world,
                pos,
                quat,
        )

        shaft_cam = self.transform.world_to_camera(
                shaft_world,
                pos,
                quat,
        )

        tip_cam = self.transform.world_to_camera(
                tip_world,
                pos,
                quat,
        )

        # render eqirectangular to perspective
        perspective_frame = self.projection.render_projected_perspective_frame(
                eq_frame=eq_frame,
                pointcloud_cam=pointcloud_cam,
                arrows_cam=shaft_cam,
                tip_cam=tip_cam,
                quat=quat,
        )

        # inject simple 2D overlay
        perspective_frame = self.visualizer.inject_HUD(
                averaged_slope_in_korridor,
                perspective_frame,
        )

        return perspective_frame
    
    def process_frame_3(
        self,
        eq_frame: np.ndarray,
        pos: np.ndarray,
        quat: np.ndarray,
    ) -> np.ndarray:
        laser_map_world = self.odometry.get_laser_map().astype(np.float32)
        relevant_points_world = self.get_relevant_points(pos, laser_map_world, 30.0)

        # --------------------------------------------------
        # world -> LiDAR gravity-aligned local frame
        # origin at current LiDAR position
        # yaw aligned with LiDAR heading
        # pitch/roll ignored
        # --------------------------------------------------
        relevant_points_lidar = self.transform.world_to_local_yaw_aligned(
            relevant_points_world,
            pos,
            quat,
        )

        # ground segmentation directly in LiDAR local gravity-aligned frame
        ground_points_lidar = self.ground_segmentation.run_ground_segmentation_pipeline(
            relevant_points_lidar,
        )

        # grid directly in LiDAR frame
        grid_lidar = self.ground_segmentation.build_world_grid(
            ground_points_lidar,
            cell_size=2.0,
        )

        # in this frame the sensor position is the origin
        pos_lidar = np.zeros(3, dtype=np.float32)

        # forward direction in this frame is +Y for your corridor logic
        heading_dir_lidar = np.array([0.0, 1.0, 0.0], dtype=np.float32)

        corridor_width = 4.0
        corridor_length_1 = 7.0
        corridor_length_2 = 14.0

        corridor_mask = self.ground_segmentation.get_corridor_cell_mask_from_gravity_grid(
            grid_lidar,
            pos_gravity=pos_lidar,
            heading_dir_gravity=heading_dir_lidar,
            corridor_width=corridor_width,
            corridor_length_1=corridor_length_1,
            corridor_length_2=corridor_length_2,
        )

        averaged_slope_in_korridor = self.ground_segmentation.compute_corridor_slope_from_gravity_grid(
            grid_lidar,
            pos_gravity=pos_lidar,
            heading_dir_gravity=heading_dir_lidar,
            corridor_width=corridor_width,
            corridor_length_1=corridor_length_1,
            corridor_length_2=corridor_length_2,
        )

        averaged_slope_in_korridor = self.ground_segmentation.smooth_slope(
            averaged_slope_in_korridor,
            alpha=0.2,
        )

        # --------------------------------------------------
        # ROS2 publish in LiDAR frame
        # --------------------------------------------------
        grid_payload = self.build_grid_publish_payload(
            grid_local=grid_lidar,
            averaged_slope_in_korridor=averaged_slope_in_korridor,
            frame_id="lidar_gravity",
        )

        self.grid_publisher.publish_grid(grid_payload)

        rclpy.spin_once(self.grid_publisher, timeout_sec=0.001)

        return None

    def process_frame_2(
        self,
        eq_frame: np.ndarray,
        pos: np.ndarray,
        quat: np.ndarray,
        ) -> np.ndarray:
        laser_map_world = self.odometry.get_laser_map().astype(np.float32)
        relevant_points_world = self.get_relevant_points(pos, laser_map_world, 80.0)

        # world -> fester gravity-frame
        relevant_points_gravity = self.transform.world_to_gravity_aligned(
                relevant_points_world,
                pos,
                quat,
        )

        # ground segmentation im festen gravity-frame
        ground_points_gravity = self.ground_segmentation.run_ground_segmentation_pipeline(
                relevant_points_gravity,
        )

        #self.visualizer.show_pointcloud(ground_points_gravity)

        # grid im festen gravity-frame
        grid_gravity = self.ground_segmentation.build_world_grid(
                ground_points_gravity,
                cell_size=2.0,
        )


        #self.visualizer.show_grid_as_pointcloud(grid_gravity)

        # self.visualizer.show_points_and_grid(
        #    points_world=ground_points_gravity,
        #    grid_world=grid_gravity)

        # heading im festen gravity-frame
        pos_gravity = self.transform.position_to_gravity_frame(pos)
        heading_dir_gravity = self.transform.get_heading_direction_in_gravity_frame(quat)

        corridor_width = 15.0
        corridor_length_1 = 25.0
        corridor_length_2 = 30.0

        corridor_mask = self.ground_segmentation.get_corridor_cell_mask_from_gravity_grid(
            grid_gravity,
            pos_gravity=pos_gravity,
            heading_dir_gravity=heading_dir_gravity,
            corridor_width=corridor_width,
            corridor_length_1=corridor_length_1,
            corridor_length_2=corridor_length_2,
        )

        # self.visualizer.show_grid_with_corridor(grid_world=grid_gravity, corridor_mask=corridor_mask, pos_world=pos_gravity, heading_dir_world=heading_dir_gravity, corridor_length_2=corridor_length_2)

        averaged_slope_in_korridor = self.ground_segmentation.compute_corridor_slope_from_gravity_grid(grid_gravity, pos_gravity=pos_gravity, heading_dir_gravity=heading_dir_gravity, 
                                                                                                       corridor_width=corridor_width, corridor_length_1=corridor_length_1, corridor_length_2=corridor_length_2)
        
        averaged_slope_in_korridor = self.ground_segmentation.smooth_slope(
            averaged_slope_in_korridor,
            alpha=0.2,
        )

        # arrows im gravity-frame
        # arrow_shafts_gravity, arrow_tips_gravity = (
        #        self.visualizer.build_arrow_pointcloud_from_world_grid(grid_gravity)
        # )

        # gravity -> world
        ground_points_world = self.transform.gravity_aligned_to_world(
                ground_points_gravity,
                pos,
                quat,
        )

        #shaft_world = self.transform.gravity_aligned_to_world(arrow_shafts_gravity,pos, quat)

        # tip_world = self.transform.gravity_aligned_to_world(arrow_tips_gravity, pos, quat)

        # world -> camera
        # pointcloud_cam = self.transform.world_to_camera(ground_points_world, pos, quat)

        #shaft_cam = self.transform.world_to_camera(shaft_world, pos, quat)

        # tip_cam = self.transform.world_to_camera(tip_world, pos, quat)

        # perspective_frame = self.projection.render_projected_perspective_frame(eq_frame=eq_frame, pointcloud_cam=pointcloud_cam, 
        #                                                                        arrows_cam=shaft_cam, tip_cam=tip_cam, quat=quat)

        #perspective_frame = self.visualizer.inject_HUD(averaged_slope_in_korridor, perspective_frame)

        #return perspective_frame
        return None
        

    def run_processing_offline(self):
        ffmpeg_proc = None
        frame_count = 0

        if SHOW_PREVIEW:
            cv2.namedWindow(PREVIEW_WINDOW_NAME, cv2.WINDOW_NORMAL)

        try:
            for item in self.iterator_frame_odom_mapping:
                frame_count += 1

                if frame_count < 500 or frame_count > 1200:
                    continue

                eq_frame = item["frame"].copy()
                pos = item["position_xyz"]
                quat = item["orientation_xyzw"]

                perspective_frame = self.process_frame_3(
                    eq_frame,
                    pos,
                    quat,
                )

                # ------------------------------------------
                # Preview
                # ------------------------------------------
                if SHOW_PREVIEW and perspective_frame is not None:
                    preview_frame = cv2.resize(
                        perspective_frame,
                        None,
                        fx=DISPLAY_SCALE,
                        fy=DISPLAY_SCALE,
                        interpolation=cv2.INTER_AREA,
                    )
                    cv2.imshow(PREVIEW_WINDOW_NAME, preview_frame)

                    key = cv2.waitKey(1) & 0xFF
                    if key == 27:  # ESC
                        print("[INFO] Aborted by ESC")
                        break

                # ------------------------------------------
                # Video writer
                # ------------------------------------------
                if ENABLE_VIDEO_WRITE and perspective_frame is not None:
                    if ffmpeg_proc is None:
                        ffmpeg_proc = self.projection.start_ffmpeg_writer(
                            PATH_OUTPUT_VIDEO,
                            PERSPECTIVE_WIDTH,
                            PERSPECTIVE_HEIGHT,
                            OUTPUT_FPS,
                        )

                    if ffmpeg_proc.stdin is None:
                        raise RuntimeError("ffmpeg stdin is not available.")

                    ffmpeg_proc.stdin.write(perspective_frame.tobytes())

                if frame_count % 100 == 0:
                    print(f"[INFO] Processed frames: {frame_count}")

                time.sleep(0.01)

        finally:
            if SHOW_PREVIEW:
                cv2.destroyAllWindows()

            if ffmpeg_proc is not None:
                if ffmpeg_proc.stdin is not None:
                    ffmpeg_proc.stdin.close()

                return_code = ffmpeg_proc.wait()
                if return_code != 0:
                    raise RuntimeError(f"ffmpeg exited with error code {return_code}.")

            self.grid_publisher.destroy_node()

        print(f"[INFO] Total processed frames: {frame_count}")


