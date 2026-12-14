"""
This script combines Pose Esimtation + Transformation Pointcloud in Camera Frame + rendering Video with Pointcloud in perspective view
THIS VERSION CONTAINS gradient overlay and (Frame, Pose)- Mapping is done with LINEAR AND SLERP 
SEE readme for more information!
"""

# --------------------------------------------------
# IMPORTS
# --------------------------------------------------

import os
import time
import subprocess

import cv2
import laspy
import numpy as np
import rclpy
import rosbag2_py

from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

# --------------------------------------------------
# PATHS TO RESOURCES
# --------------------------------------------------

BAG_PATH = "/home/jakoblesny/Documents/Bachelorarbeit/outdoar/ar-visualization-pipeline/1_Camera_Pointcloud_Alignment/Insta360_SIM/OUTPUT/total_bag"
LASER_MAP_PATH = "/home/jakoblesny/Documents/Bachelorarbeit/outdoar/ar-visualization-pipeline/1_Camera_Pointcloud_Alignment/Insta360_SIM/OUTPUT/laser_map.las"
PROCESSED_MP4_PATH = "/home/jakoblesny/Documents/Bachelorarbeit/outdoar/ar-visualization-pipeline/1_Camera_Pointcloud_Alignment/Insta360_SIM/OUTPUT/projected_output_perspective.mp4"

# --------------------------------------------------
# ROS2 TOPICS
# --------------------------------------------------

IMAGE_TOPIC = "/video/image/compressed"
ODOM_TOPIC = "/Odometry"

# --------------------------------------------------
# SETTINGS
# --------------------------------------------------

OUTPUT_FPS = 30.0
CRF = 10
X264_PRESET = "veryslow"

MAX_TIME_DIFF_MS = 100.0
RELEVANT_POINTS_RADIUS_M = 100.0

SHOW_STATISTICS = False

POINT_RENDER_MODE = "pixel"   # "pixel", "square", "circle"

# Front region in gravity-aligned local frame
# Axis convention:
#   0 = forward
#   1 = lateral
#   2 = up
FORWARD_MIN = 7.0
FORWARD_MAX = 15.0

LATERAL_HALF_WIDTH = 4.0
HEIGHT_MIN = -2.0
HEIGHT_MAX = 0.5

MIN_FRONT_POINTS_FOR_PLANE = 1

TEXT_FONT_SCALE = 2.0
TEXT_THICKNESS = 3
TEXT_COLOR = (255, 255, 255)
TEXT_BG_COLOR = (0, 0, 0)
TEXT_VERTICAL_OFFSET_PX = 40

ALL_POINTS_COLOR = (0, 0, 255)
FRONT_POINTS_COLOR = (255, 255, 0)

PERSPECTIVE_FOV_DEG = 135.0
PERSPECTIVE_WIDTH = 1920
PERSPECTIVE_HEIGHT = 1080

# offsets applied inside the virtual camera basis
PERSPECTIVE_YAW_OFFSET_DEG = 0.0
PERSPECTIVE_PITCH_DEG = -20.0
PERSPECTIVE_ROLL_DEG = 10.0

# sign only for horizontal offset direction
YAW_SIGN = -1.0

# --------------------------------------------------
# RENDERING & PREVIEW
# --------------------------------------------------

SHOW_PREVIEW = True
DISPLAY_SCALE = 1.0
PREVIEW_WINDOW_WIDTH = 970
PREVIEW_WINDOW_HEIGHT = 600

WRITE_VIDEO = True
SHOW_PROJECTED_POINTS = True
SHOW_FRONT_SLOPE = True

# --------------------------------------------------
# STABILIZER
# --------------------------------------------------

ENABLE_STABILIZATION = True
STAB_ALPHA_YAW = 0.95
STAB_ALPHA_PITCH = 0.95
STAB_DEADBAND_DEG = 0.20

# --------------------------------------------------

ALL_POINTS_RADIUS_PX = 1
FRONT_POINTS_RADIUS_PX = 4

# --------------------------------------------------
# STATIC EXTRINSICS Matrix: Lidar -> Camera
# --------------------------------------------------

R_LC = np.array([
    [0.0, 0.0, 1.0],
    [-1.0, 0.0, 0.0],
    [0.0, -1.0, 0.0],
], dtype=np.float32)

t_LC = np.array([-0.060153, 0.057200, 0.00], dtype=np.float32)

# --------------------------------------------------
# TRACKING
# --------------------------------------------------

class RuntimeTracker:
    """Simple runtime tracker for repeated processing steps."""

    def __init__(self, name: str, print_interval_sec: float = 5.0):
        self.name = name
        self.print_interval_sec = float(print_interval_sec)

        self.count = 0
        self.total_ms = 0.0
        self.min_ms = float("inf")
        self.max_ms = 0.0

        self.start_time = time.perf_counter()
        self.last_print_time = self.start_time

    def add(self, dt_ms: float) -> None:
        dt_ms = float(dt_ms)

        self.count += 1
        self.total_ms += dt_ms
        self.min_ms = min(self.min_ms, dt_ms)
        self.max_ms = max(self.max_ms, dt_ms)

        now = time.perf_counter()
        if (now - self.last_print_time) >= self.print_interval_sec:
            if SHOW_STATISTICS:
                self.print_status()
            self.last_print_time = now

    def print_status(self) -> None:
        if self.count == 0:
            return

        avg_ms = self.total_ms / self.count
        fps = 1000.0 / avg_ms if avg_ms > 0 else 0.0
        elapsed = time.perf_counter() - self.start_time

        print(
            f"[{self.name}] elapsed={elapsed:.1f}s | "
            f"count={self.count} | "
            f"avg={avg_ms:.3f} ms | "
            f"min={self.min_ms:.3f} ms | "
            f"max={self.max_ms:.3f} ms | "
            f"est_fps={fps:.2f}"
        )

    def print_final(self) -> None:
        print(f"\n[{self.name}] Final summary")
        self.print_status()

# --------------------------------------------------
# STABILIZER
# --------------------------------------------------

class Stabilizer:
    """Smooths yaw and pitch offsets for a more stable virtual camera."""

    def __init__(self, alpha_yaw: float, alpha_pitch: float, deadband_deg: float):
        self.alpha_yaw = float(alpha_yaw)
        self.alpha_pitch = float(alpha_pitch)
        self.deadband_deg = float(deadband_deg)

        self.yaw_initialized = False
        self.pitch_initialized = False

        self.yaw_smooth = 0.0
        self.pitch_smooth = 0.0

    def smooth(self, yaw_raw: float, pitch_raw: float) -> tuple[float, float]:
        if not self.yaw_initialized:
            self.yaw_smooth = float(yaw_raw)
            self.yaw_initialized = True
        else:
            yaw_diff = float(yaw_raw) - self.yaw_smooth
            yaw_diff = (yaw_diff + 180.0) % 360.0 - 180.0

            if abs(yaw_diff) < self.deadband_deg:
                yaw_diff = 0.0

            self.yaw_smooth += self.alpha_yaw * yaw_diff
            self.yaw_smooth = (self.yaw_smooth + 180.0) % 360.0 - 180.0

        if not self.pitch_initialized:
            self.pitch_smooth = float(pitch_raw)
            self.pitch_initialized = True
        else:
            pitch_diff = float(pitch_raw) - self.pitch_smooth

            if abs(pitch_diff) < self.deadband_deg:
                pitch_diff = 0.0

            self.pitch_smooth += self.alpha_pitch * pitch_diff

        return self.yaw_smooth, self.pitch_smooth

# --------------------------------------------------
# PREVIEW HELPERS
# --------------------------------------------------

def show_loading_preview(message: str):
    """Show a simple loading screen and pump window events.

    Returns False if ESC was pressed.
    """

    frame = np.zeros((PREVIEW_WINDOW_HEIGHT, PREVIEW_WINDOW_WIDTH, 3), dtype=np.uint8)

    cv2.putText(
        frame,
        message,
        (40, PREVIEW_WINDOW_HEIGHT // 2),
        cv2.FONT_HERSHEY_SIMPLEX,
        1.2,
        (255, 255, 255),
        2,
        cv2.LINE_AA,
    )

    cv2.namedWindow("Preview", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("Preview", PREVIEW_WINDOW_WIDTH, PREVIEW_WINDOW_HEIGHT)
    cv2.imshow("Preview", frame)
    key = cv2.waitKey(1)
    return key != 27

# --------------------------------------------------
# BAG / ROS HELPERS
# --------------------------------------------------

import yaml

def get_rosbag_storage_id(self):
    """Read storage type from metadata.yaml."""
    metadata_yaml = os.path.join(BAG_PATH, "metadata.yaml")
    if not os.path.exists(metadata_yaml):
        raise FileNotFoundError(f"metadata.yaml not found: {metadata_yaml}")

    with open(metadata_yaml, "r", encoding="utf-8") as f:
        meta = yaml.safe_load(f)

    info = meta.get("rosbag2_bagfile_information", {})

    storage_id = info.get("storage_identifier") or info.get("storage_id")
    if not storage_id:
        raise RuntimeError(f"Could not determine storage type from: {metadata_yaml}")

    return storage_id


def open_reader(bag_path: str):
    """Open a rosbag sequential reader."""
    storage_id = get_rosbag_storage_id(bag_path)

    storage_options = rosbag2_py.StorageOptions(
        uri=bag_path,
        storage_id=storage_id
    )
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr",
        output_serialization_format="cdr"
    )

    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)
    return reader


def get_topic_type_map(reader) -> dict[str, str]:
    """Return a mapping from topic name to ROS message type."""
    topics_and_types = reader.get_all_topics_and_types()
    return {topic.name: topic.type for topic in topics_and_types}


def load_laser_map_from_las(las_path: str) -> np.ndarray:
    """Load the registered laser map from a LAS file."""
    if not os.path.exists(las_path):
        raise FileNotFoundError(f"Laser map not found: {las_path}")

    las = laspy.read(las_path)
    points = np.column_stack((las.x, las.y, las.z)).astype(np.float32)

    if points.shape[0] == 0:
        raise RuntimeError("Laser map contains no points.")

    print(f"[INFO] Loaded laser map: {points.shape[0]} points")
    return points


def load_all_odometry_arrays(bag_path: str):
    """Load all odometry timestamps, positions and quaternions."""
    reader = open_reader(bag_path)
    topic_type_map = get_topic_type_map(reader)

    if ODOM_TOPIC not in topic_type_map:
        raise RuntimeError(f"Odometry topic not found: {ODOM_TOPIC}")

    odom_type = get_message(topic_type_map[ODOM_TOPIC])

    times_ns = []
    positions = []
    quats = []

    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if topic != ODOM_TOPIC:
            continue

        msg = deserialize_message(data, odom_type)
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation

        times_ns.append(int(t_ns))
        positions.append((pos.x, pos.y, pos.z))
        quats.append((ori.x, ori.y, ori.z, ori.w))

    if not times_ns:
        raise RuntimeError("No odometry messages found.")

    times_ns = np.asarray(times_ns, dtype=np.int64)
    positions = np.asarray(positions, dtype=np.float32)
    quats = np.asarray(quats, dtype=np.float32)

    print(f"[INFO] Loaded odometry messages: {len(times_ns)}")
    return times_ns, positions, quats


def load_all_image_timestamps(bag_path: str) -> np.ndarray:
    """Load all image timestamps from the image topic."""
    reader = open_reader(bag_path)
    topic_type_map = get_topic_type_map(reader)

    if IMAGE_TOPIC not in topic_type_map:
        raise RuntimeError(f"Image topic not found: {IMAGE_TOPIC}")

    times_ns = []

    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if topic == IMAGE_TOPIC:
            times_ns.append(int(t_ns))

    if not times_ns:
        raise RuntimeError("No image timestamps found.")

    times_ns = np.asarray(times_ns, dtype=np.int64)
    print(f"[INFO] Loaded image timestamps: {len(times_ns)}")
    return times_ns


def compute_nearest_odom_dt_ms(
    query_times_ns: np.ndarray,
    odom_times_ns: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """Compute time difference to the nearest real odometry sample."""
    idx = np.searchsorted(odom_times_ns, query_times_ns, side="left")

    idx_right = np.clip(idx, 0, len(odom_times_ns) - 1)
    idx_left = np.clip(idx - 1, 0, len(odom_times_ns) - 1)

    dt_left = odom_times_ns[idx_left] - query_times_ns
    dt_right = odom_times_ns[idx_right] - query_times_ns

    use_left = np.abs(dt_left) <= np.abs(dt_right)
    best_dt = np.where(use_left, dt_left, dt_right)

    dt_ms_signed = best_dt.astype(np.float64) / 1e6
    dt_ms_abs = np.abs(dt_ms_signed)

    return dt_ms_abs, dt_ms_signed


def interpolate_poses_for_frames(
    image_times_ns: np.ndarray,
    odom_times_ns: np.ndarray,
    odom_positions: np.ndarray,
    odom_quats: np.ndarray,
    max_time_diff_ms: float | None = None,
):
    """Interpolate position and orientation for all image timestamps."""
    if len(odom_times_ns) < 2:
        raise RuntimeError("At least two odometry poses are required for interpolation.")

    image_times_ns = np.asarray(image_times_ns, dtype=np.int64)
    odom_times_ns = np.asarray(odom_times_ns, dtype=np.int64)
    odom_positions = np.asarray(odom_positions, dtype=np.float32)
    odom_quats = np.asarray(odom_quats, dtype=np.float32)

    image_times_s = image_times_ns.astype(np.float64) * 1e-9
    odom_times_s = odom_times_ns.astype(np.float64) * 1e-9

    valid_range_mask = (
        (image_times_ns >= odom_times_ns[0]) &
        (image_times_ns <= odom_times_ns[-1])
    )

    interp_positions = np.full((len(image_times_ns), 3), np.nan, dtype=np.float32)
    interp_quats = np.full((len(image_times_ns), 4), np.nan, dtype=np.float32)
    valid_pose_mask = np.zeros(len(image_times_ns), dtype=bool)
    dt_ms_abs_all = np.full(len(image_times_ns), np.nan, dtype=np.float64)
    dt_ms_signed_all = np.full(len(image_times_ns), np.nan, dtype=np.float64)

    valid_indices = np.where(valid_range_mask)[0]
    if len(valid_indices) == 0:
        return interp_positions, interp_quats, valid_pose_mask, dt_ms_abs_all, dt_ms_signed_all

    query_times_s = image_times_s[valid_indices]
    query_times_ns = image_times_ns[valid_indices]

    for dim in range(3):
        interp_positions[valid_indices, dim] = np.interp(
            query_times_s,
            odom_times_s,
            odom_positions[:, dim].astype(np.float64)
        ).astype(np.float32)

    odom_quats = odom_quats.astype(np.float64)
    quat_norms = np.linalg.norm(odom_quats, axis=1, keepdims=True)
    quat_norms = np.maximum(quat_norms, 1e-12)
    odom_quats = odom_quats / quat_norms

    rotations = Rotation.from_quat(odom_quats)
    slerp = Slerp(odom_times_s, rotations)
    interp_rots = slerp(query_times_s)
    interp_quats[valid_indices] = interp_rots.as_quat().astype(np.float32)

    dt_ms_abs, dt_ms_signed = compute_nearest_odom_dt_ms(query_times_ns, odom_times_ns)
    dt_ms_abs_all[valid_indices] = dt_ms_abs
    dt_ms_signed_all[valid_indices] = dt_ms_signed

    if max_time_diff_ms is None:
        valid_pose_mask[valid_indices] = True
    else:
        ok = dt_ms_abs <= max_time_diff_ms
        valid_pose_mask[valid_indices[ok]] = True

    return interp_positions, interp_quats, valid_pose_mask, dt_ms_abs_all, dt_ms_signed_all


def iter_frames_with_interpolated_poses(bag_path: str):
    """Yield decoded image frames together with interpolated poses."""
    odom_times_ns, odom_positions, odom_quats = load_all_odometry_arrays(bag_path)
    image_times_ns = load_all_image_timestamps(bag_path)

    interp_positions, interp_quats, valid_pose_mask, dt_ms_abs_all, dt_ms_signed_all = interpolate_poses_for_frames(
        image_times_ns=image_times_ns,
        odom_times_ns=odom_times_ns,
        odom_positions=odom_positions,
        odom_quats=odom_quats,
        max_time_diff_ms=MAX_TIME_DIFF_MS,
    )

    reader = open_reader(bag_path)
    topic_type_map = get_topic_type_map(reader)

    if IMAGE_TOPIC not in topic_type_map:
        raise RuntimeError(f"Image topic not found: {IMAGE_TOPIC}")

    image_type = get_message(topic_type_map[IMAGE_TOPIC])

    frame_idx = 0
    image_idx = 0
    skipped_no_pose = 0
    skipped_decode = 0

    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if topic != IMAGE_TOPIC:
            continue

        if image_idx >= len(image_times_ns):
            break

        img_msg = deserialize_message(data, image_type)

        np_arr = np.frombuffer(img_msg.data, np.uint8)
        frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
        if frame is None:
            skipped_decode += 1
            image_idx += 1
            continue

        if not valid_pose_mask[image_idx]:
            skipped_no_pose += 1
            image_idx += 1
            continue

        yield {
            "frame_idx": frame_idx,
            "image_ts_ns": int(image_times_ns[image_idx]),
            "frame": frame,
            "position_xyz": interp_positions[image_idx],
            "orientation_xyzw": interp_quats[image_idx],
            "dt_ms": float(dt_ms_abs_all[image_idx]),
            "dt_ms_signed": float(dt_ms_signed_all[image_idx]),
        }

        frame_idx += 1
        image_idx += 1

        if frame_idx % 100 == 0:
            print(
                f"[INFO] Processed frames: {frame_idx}, "
                f"skipped_no_pose={skipped_no_pose}, skipped_decode={skipped_decode}"
            )

# --------------------------------------------------
# GEOMETRY / TRANSFORMS
# --------------------------------------------------

def get_relevant_points(position_xyz: np.ndarray, laser_map: np.ndarray, laser_tree: cKDTree, radius: float):
    """Return map points within a radius around the current position."""
    idx = laser_tree.query_ball_point(position_xyz, radius)

    if not idx:
        return np.empty((0, 3), dtype=np.float32)

    return laser_map[idx]


def quat_xyzw_to_rotmat(q: np.ndarray) -> np.ndarray:
    """Convert XYZW quaternion to rotation matrix."""
    return Rotation.from_quat(q.astype(np.float64)).as_matrix().astype(np.float32)


def quat_xyzw_to_yaw_rad(q: np.ndarray) -> float:
    """Extract yaw angle in radians from XYZW quaternion."""
    rot = Rotation.from_quat(q.astype(np.float64))
    return float(rot.as_euler("zyx", degrees=False)[0])


def quat_xyzw_to_yaw_rotmat(q: np.ndarray) -> np.ndarray:
    """Build a rotation matrix that keeps yaw only."""
    yaw = quat_xyzw_to_yaw_rad(q)

    cy = np.cos(yaw).astype(np.float32)
    sy = np.sin(yaw).astype(np.float32)

    return np.array([
        [cy, -sy, 0.0],
        [sy,  cy, 0.0],
        [0.0, 0.0, 1.0],
    ], dtype=np.float32)


def world_to_lidar(
    points_world: np.ndarray,
    position_xyz: np.ndarray,
    orientation_xyzw: np.ndarray,
) -> np.ndarray:
    """Transform world points into the lidar frame."""
    if len(points_world) == 0:
        return np.empty((0, 3), dtype=np.float32)

    t_wl = position_xyz.astype(np.float32)
    R_wl = quat_xyzw_to_rotmat(orientation_xyzw)

    R_lw = R_wl.T
    t_lw = -R_lw @ t_wl

    return (points_world @ R_lw.T + t_lw).astype(np.float32)


def world_to_gravity_aligned(
    points_world: np.ndarray,
    position_xyz: np.ndarray,
    orientation_xyzw: np.ndarray,
) -> np.ndarray:
    """Transform world points into a local frame aligned only by yaw."""
    if len(points_world) == 0:
        return np.empty((0, 3), dtype=np.float32)

    t_wg = position_xyz.astype(np.float32)
    R_wg = quat_xyzw_to_yaw_rotmat(orientation_xyzw)

    R_gw = R_wg.T
    t_gw = -R_gw @ t_wg

    return (points_world @ R_wg + t_gw).astype(np.float32)


def gravity_aligned_to_world(
    points_local: np.ndarray,
    position_xyz: np.ndarray,
    orientation_xyzw: np.ndarray,
) -> np.ndarray:
    """Transform gravity-aligned local points back into the world frame."""
    if len(points_local) == 0:
        return np.empty((0, 3), dtype=np.float32)

    t_wg = position_xyz.astype(np.float32)
    R_wg = quat_xyzw_to_yaw_rotmat(orientation_xyzw)

    return (points_local @ R_wg.T + t_wg).astype(np.float32)


def lidar_to_camera(points_lidar: np.ndarray) -> np.ndarray:
    """Transform lidar points into the camera frame."""
    if len(points_lidar) == 0:
        return np.empty((0, 3), dtype=np.float32)
    return (points_lidar @ R_LC.T + t_LC).astype(np.float32)


def world_dir_to_camera(dir_world: np.ndarray, orientation_xyzw: np.ndarray) -> np.ndarray:
    """Transform a world-space direction vector into the camera frame."""
    dir_world = np.asarray(dir_world, dtype=np.float32)

    R_wl = quat_xyzw_to_rotmat(orientation_xyzw)
    R_lw = R_wl.T
    R_cw = R_LC @ R_lw

    dir_cam = R_cw @ dir_world
    n = np.linalg.norm(dir_cam)
    if n < 1e-8:
        return np.array([0.0, 0.0, 1.0], dtype=np.float32)
    return (dir_cam / n).astype(np.float32)


def project_points_equirectangular(
    points_cam: np.ndarray,
    width: int,
    height: int,
) -> np.ndarray:
    """Project camera-frame 3D points into an equirectangular image."""
    if len(points_cam) == 0:
        return np.empty((0, 2), dtype=np.float32)

    x = points_cam[:, 0]
    y = points_cam[:, 1]
    z = points_cam[:, 2]

    norm2 = x * x + y * y + z * z
    valid = norm2 > 1e-12
    if not np.any(valid):
        return np.empty((0, 2), dtype=np.float32)

    x = x[valid]
    y = y[valid]
    z = z[valid]

    azimuth = np.arctan2(x, z)
    elevation = np.arctan2(-y, np.sqrt(x * x + z * z))

    u = (0.5 + azimuth / (2.0 * np.pi)) * width
    v = (0.5 - elevation / np.pi) * height

    return np.column_stack((u, v)).astype(np.float32)


def world_points_to_image(
    points_world: np.ndarray,
    position_xyz: np.ndarray,
    orientation_xyzw: np.ndarray,
    image_width: int,
    image_height: int,
) -> np.ndarray:
    """Project world points directly into the equirectangular image."""
    if len(points_world) == 0:
        return np.empty((0, 2), dtype=np.float32)

    points_lidar = world_to_lidar(points_world, position_xyz, orientation_xyzw)
    points_cam = lidar_to_camera(points_lidar)
    return project_points_equirectangular(points_cam, image_width, image_height)

# --------------------------------------------------
# PLANE / SLOPE
# --------------------------------------------------

def select_points_in_range(
    points_local: np.ndarray,
    forward_min: float,
    forward_max: float,
    lateral_half_width: float = LATERAL_HALF_WIDTH,
    height_min: float = HEIGHT_MIN,
    height_max: float = HEIGHT_MAX,
) -> np.ndarray:
    """Select a rectangular spatial region in the local gravity-aligned frame."""
    if len(points_local) == 0:
        return np.empty((0, 3), dtype=np.float32)

    forward = points_local[:, 0]
    lateral = points_local[:, 1]
    height = points_local[:, 2]

    mask = (
        (forward >= forward_min) & (forward < forward_max) &
        (np.abs(lateral) <= lateral_half_width) &
        (height >= height_min) & (height <= height_max)
    )

    return points_local[mask]


def fit_plane_normal(points: np.ndarray):
    """Fit a plane by SVD and return centroid and normal."""
    if len(points) < 3:
        return None, None, False

    centroid = np.mean(points, axis=0)
    centered = points - centroid

    try:
        _, _, vh = np.linalg.svd(centered, full_matrices=False)
    except np.linalg.LinAlgError:
        return None, None, False

    normal = vh[-1].astype(np.float32)
    n = np.linalg.norm(normal)

    if n < 1e-8:
        return None, None, False

    normal /= n
    return centroid.astype(np.float32), normal, True


def orient_normal_up(normal: np.ndarray) -> np.ndarray:
    """Flip plane normal so that the Z component points upward."""
    normal = normal.astype(np.float32).copy()
    if normal[2] < 0:
        normal = -normal
    return normal


def compute_absolute_slope_from_normal(normal: np.ndarray):
    """Convert a plane normal into an absolute slope angle."""
    nx = float(normal[0])
    ny = float(normal[1])
    nz = float(normal[2])

    if abs(nz) < 1e-6:
        return None, None, False

    horizontal_mag = np.sqrt(nx * nx + ny * ny)
    slope = horizontal_mag / abs(nz)
    angle_deg = float(np.degrees(np.arctan(slope)))

    return float(slope), angle_deg, True


def compute_plane_slope(points_local: np.ndarray, min_points: int):
    """Estimate slope angle from local points using a plane fit."""
    if len(points_local) < min_points:
        return None, None, None, False

    centroid, normal, ok = fit_plane_normal(points_local)
    if not ok:
        return None, None, None, False

    normal = orient_normal_up(normal)

    slope, angle_deg, ok = compute_absolute_slope_from_normal(normal)
    if not ok:
        return None, None, None, False

    return centroid, normal, angle_deg, True

# --------------------------------------------------
# POINT DRAWING
# --------------------------------------------------

def draw_projected_points(
    frame: np.ndarray,
    img_points: np.ndarray,
    color=(0, 0, 255),
    radius_px: int = 1,
) -> None:
    """Draw projected points on the image."""
    if img_points.size == 0:
        return

    h, w = frame.shape[:2]
    xs = np.rint(img_points[:, 0]).astype(np.int32)
    ys = np.rint(img_points[:, 1]).astype(np.int32)

    valid = (xs >= 0) & (xs < w) & (ys >= 0) & (ys < h)
    xs = xs[valid]
    ys = ys[valid]

    if len(xs) == 0:
        return

    if POINT_RENDER_MODE == "pixel":
        frame[ys, xs] = color
        return

    if POINT_RENDER_MODE == "square":
        r = max(0, int(radius_px))
        for dy in range(-r, r + 1):
            yy = ys + dy
            valid_y = (yy >= 0) & (yy < h)
            if not np.any(valid_y):
                continue
            yy2 = yy[valid_y]
            xs2 = xs[valid_y]
            for dx in range(-r, r + 1):
                xx = xs2 + dx
                valid_x = (xx >= 0) & (xx < w)
                if np.any(valid_x):
                    frame[yy2[valid_x], xx[valid_x]] = color
        return

    for u, v in zip(xs, ys):
        cv2.circle(frame, (u, v), int(radius_px), color, -1)

# --------------------------------------------------
# EQUIRECTANGULAR -> PERSPECTIVE
# --------------------------------------------------

def rodrigues_rotation_matrix(axis: np.ndarray, angle_rad: float) -> np.ndarray:
    axis = np.asarray(axis, dtype=np.float32)
    n = np.linalg.norm(axis)
    if n < 1e-12:
        return np.eye(3, dtype=np.float32)

    axis = axis / n
    x, y, z = axis

    c = np.cos(angle_rad).astype(np.float32)
    s = np.sin(angle_rad).astype(np.float32)
    C = np.float32(1.0) - c

    return np.array([
        [c + x * x * C,     x * y * C - z * s, x * z * C + y * s],
        [y * x * C + z * s, c + y * y * C,     y * z * C - x * s],
        [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
    ], dtype=np.float32)


def build_perspective_remap_from_dirs(
    eq_w: int,
    eq_h: int,
    out_w: int,
    out_h: int,
    fov_deg: float,
    forward_cam: np.ndarray,
    up_cam: np.ndarray,
    yaw_offset_deg: float = 0.0,
    pitch_offset_deg: float = 0.0,
    roll_offset_deg: float = 0.0,
):
    fov_rad = np.deg2rad(fov_deg).astype(np.float32)
    fx = (out_w / 2.0) / np.tan(fov_rad / 2.0)
    fy = fx

    cx = (out_w - 1) / 2.0
    cy = (out_h - 1) / 2.0

    xs = np.arange(out_w, dtype=np.float32)
    ys = np.arange(out_h, dtype=np.float32)
    xx, yy = np.meshgrid(xs, ys)

    X0 = (xx - cx) / fx
    Y0 = -(yy - cy) / fy
    Z0 = np.ones_like(X0)

    rays = np.stack([X0, Y0, Z0], axis=-1)
    rays /= np.maximum(np.linalg.norm(rays, axis=-1, keepdims=True), 1e-8)

    f = np.asarray(forward_cam, dtype=np.float32)
    u = np.asarray(up_cam, dtype=np.float32)

    f /= np.maximum(np.linalg.norm(f), 1e-8)
    u /= np.maximum(np.linalg.norm(u), 1e-8)

    r = np.cross(f, u)
    r /= np.maximum(np.linalg.norm(r), 1e-8)
    u = np.cross(r, f)
    u /= np.maximum(np.linalg.norm(u), 1e-8)

    if abs(yaw_offset_deg) > 1e-6:
        R_yaw_off = rodrigues_rotation_matrix(u, np.deg2rad(yaw_offset_deg))
        f = R_yaw_off @ f
        r = R_yaw_off @ r

    if abs(pitch_offset_deg) > 1e-6:
        R_pitch_off = rodrigues_rotation_matrix(r, np.deg2rad(pitch_offset_deg))
        f = R_pitch_off @ f
        u = R_pitch_off @ u

    r = np.cross(f, u)
    r /= np.maximum(np.linalg.norm(r), 1e-8)
    u = np.cross(r, f)
    u /= np.maximum(np.linalg.norm(u), 1e-8)

    if abs(roll_offset_deg) > 1e-6:
        R_roll_off = rodrigues_rotation_matrix(f, np.deg2rad(roll_offset_deg))
        r = R_roll_off @ r
        u = R_roll_off @ u

    r = np.cross(f, u)
    r /= np.maximum(np.linalg.norm(r), 1e-8)
    u = np.cross(r, f)
    u /= np.maximum(np.linalg.norm(u), 1e-8)

    rays_flat = rays.reshape(-1, 3)

    dirs = (
        rays_flat[:, 0:1] * r[None, :] +
        rays_flat[:, 1:2] * u[None, :] +
        rays_flat[:, 2:3] * f[None, :]
    )

    X = dirs[:, 0]
    Y = dirs[:, 1]
    Z = dirs[:, 2]

    azimuth = np.arctan2(X, Z)
    elevation = np.arctan2(-Y, np.sqrt(X * X + Z * Z))

    map_x = (0.5 + azimuth / (2.0 * np.pi)) * eq_w
    map_y = (0.5 - elevation / np.pi) * eq_h

    map_x = np.mod(map_x, eq_w).reshape(out_h, out_w).astype(np.float32)
    map_y = np.clip(map_y, 0.0, eq_h - 1).reshape(out_h, out_w).astype(np.float32)

    return map_x, map_y


def equirect_to_perspective(
    eq_frame: np.ndarray,
    map_x: np.ndarray,
    map_y: np.ndarray,
) -> np.ndarray:
    """Apply the equirectangular-to-perspective remap."""
    return cv2.remap(
        eq_frame,
        map_x,
        map_y,
        interpolation=cv2.INTER_LANCZOS4,
        borderMode=cv2.BORDER_WRAP
    )


def draw_slope_text_perspective(
    frame: np.ndarray,
    slope_deg: float | None,
) -> None:
    """Draw slope text in the center of the perspective frame."""
    if slope_deg is None:
        text = "/ N/A deg"
    else:
        text = f"/ {slope_deg:.1f} deg"

    h, w = frame.shape[:2]
    cx = w // 2
    cy = h // 2 + TEXT_VERTICAL_OFFSET_PX

    (tw, th), _ = cv2.getTextSize(
        text,
        cv2.FONT_HERSHEY_SIMPLEX,
        TEXT_FONT_SCALE,
        TEXT_THICKNESS
    )

    x = int(cx - tw / 2)
    y = int(cy + th / 2)

    x = max(0, min(x, w - tw - 1))
    y = max(th + 5, min(y, h - 5))

    cv2.putText(
        frame,
        text,
        (x, y),
        cv2.FONT_HERSHEY_SIMPLEX,
        TEXT_FONT_SCALE,
        TEXT_BG_COLOR,
        TEXT_THICKNESS + 3,
        cv2.LINE_AA
    )

    cv2.putText(
        frame,
        text,
        (x, y),
        cv2.FONT_HERSHEY_SIMPLEX,
        TEXT_FONT_SCALE,
        TEXT_COLOR,
        TEXT_THICKNESS,
        cv2.LINE_AA
    )

# --------------------------------------------------
# VIDEO WRITER
# --------------------------------------------------

def start_ffmpeg_writer(output_mp4: str, width: int, height: int, fps: float):
    """Start ffmpeg process for raw-frame video writing."""
    os.makedirs(os.path.dirname(output_mp4), exist_ok=True)

    cmd = [
        "ffmpeg",
        "-y",
        "-f", "rawvideo",
        "-vcodec", "rawvideo",
        "-pix_fmt", "bgr24",
        "-s", f"{width}x{height}",
        "-r", str(fps),
        "-i", "-",
        "-an",
        "-c:v", "libx264",
        "-preset", X264_PRESET,
        "-crf", str(CRF),
        "-pix_fmt", "yuv420p",
        "-movflags", "+faststart",
        output_mp4,
    ]

    return subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=None)

# --------------------------------------------------
# MAIN PROCESSING & RENDERING
# --------------------------------------------------

def render_video_direct():
    """Render the final perspective video from the registered point cloud and bag data."""

    laser_map = load_laser_map_from_las(LASER_MAP_PATH)
    laser_tree = cKDTree(laser_map)

    tracker_transform = RuntimeTracker("TRANSFORM")
    tracker_gradient = RuntimeTracker("GRADIENT")

    stabilizer = Stabilizer(
        alpha_yaw=STAB_ALPHA_YAW,
        alpha_pitch=STAB_ALPHA_PITCH,
        deadband_deg=STAB_DEADBAND_DEG,
    )

    ffmpeg_proc = None

    if SHOW_PREVIEW:
        cv2.namedWindow("Preview", cv2.WINDOW_NORMAL)
        cv2.resizeWindow("Preview", PREVIEW_WINDOW_WIDTH, PREVIEW_WINDOW_HEIGHT)

    try:
        for item in iter_frames_with_interpolated_poses(BAG_PATH):

            eq_frame = item["frame"]
            pos = item["position_xyz"]
            quat = item["orientation_xyzw"]

            eq_h, eq_w = eq_frame.shape[:2]

            if ffmpeg_proc is None and WRITE_VIDEO:
                ffmpeg_proc = start_ffmpeg_writer(
                    PROCESSED_MP4_PATH,
                    PERSPECTIVE_WIDTH,
                    PERSPECTIVE_HEIGHT,
                    OUTPUT_FPS
                )

            # ------------------------------------------
            # Select relevant points for gradient 2D Overlay
            # ------------------------------------------

            t0 = time.perf_counter()
            points_world = get_relevant_points(pos, laser_map, laser_tree, RELEVANT_POINTS_RADIUS_M)
            points_local = world_to_gravity_aligned(points_world, pos, quat)
            points_front_local = select_points_in_range(
                points_local,
                forward_min=FORWARD_MIN,
                forward_max=FORWARD_MAX,
                lateral_half_width=LATERAL_HALF_WIDTH,
                height_min=HEIGHT_MIN,
                height_max=HEIGHT_MAX,
            )

            _, _, front_slope_deg, front_fit_ok = compute_plane_slope(
                points_front_local,
                min_points=MIN_FRONT_POINTS_FOR_PLANE
            )
            tracker_gradient.add((time.perf_counter() - t0) * 1000.0)

            current_slope_deg = front_slope_deg if front_fit_ok else None

            # ------------------------------------------
            # Project points into equirectangular frame
            # ------------------------------------------

            if SHOW_PROJECTED_POINTS:
                t0 = time.perf_counter()
                points_world = get_relevant_points(pos, laser_map, laser_tree, RELEVANT_POINTS_RADIUS_M)
                points_lidar = world_to_lidar(points_world, pos, quat)
                points_cam = lidar_to_camera(points_lidar)
                tracker_transform.add((time.perf_counter() - t0) * 1000.0)

                img_points_all = project_points_equirectangular(points_cam, eq_w, eq_h)
                draw_projected_points(
                    eq_frame,
                    img_points_all,
                    color=ALL_POINTS_COLOR,
                    radius_px=ALL_POINTS_RADIUS_PX
                )

                points_front_world = gravity_aligned_to_world(points_front_local, pos, quat)
                points_lidar = world_to_lidar(points_front_world, pos, quat)
                points_cam = lidar_to_camera(points_lidar)
                img_points_front = project_points_equirectangular(points_cam, eq_w, eq_h)
                draw_projected_points(
                    eq_frame,
                    img_points_front,
                    color=FRONT_POINTS_COLOR,
                    radius_px=FRONT_POINTS_RADIUS_PX
                )

            # ------------------------------------------
            # Compute stabilized perspective view
            # ------------------------------------------

            yaw_world_rad = quat_xyzw_to_yaw_rad(quat)

            heading_world = np.array([
                np.cos(yaw_world_rad),
                np.sin(yaw_world_rad),
                0.0
            ], dtype=np.float32)

            up_world = np.array([0.0, 0.0, 1.0], dtype=np.float32)

            forward_cam = world_dir_to_camera(heading_world, quat)
            up_cam = world_dir_to_camera(up_world, quat)

            yaw_offset_raw_deg = float(YAW_SIGN * PERSPECTIVE_YAW_OFFSET_DEG)
            pitch_offset_raw_deg = float(PERSPECTIVE_PITCH_DEG)
            roll_offset_deg = float(PERSPECTIVE_ROLL_DEG)

            if ENABLE_STABILIZATION:
                yaw_offset_deg, pitch_offset_deg = stabilizer.smooth(
                    yaw_offset_raw_deg,
                    pitch_offset_raw_deg
                )
            else:
                yaw_offset_deg, pitch_offset_deg = yaw_offset_raw_deg, pitch_offset_raw_deg

            map_x, map_y = build_perspective_remap_from_dirs(
                eq_w=eq_w,
                eq_h=eq_h,
                out_w=PERSPECTIVE_WIDTH,
                out_h=PERSPECTIVE_HEIGHT,
                fov_deg=PERSPECTIVE_FOV_DEG,
                forward_cam=forward_cam,
                up_cam=up_cam,
                yaw_offset_deg=yaw_offset_deg,
                pitch_offset_deg=pitch_offset_deg,
                roll_offset_deg=roll_offset_deg,
            )

            perspective_frame = equirect_to_perspective(eq_frame, map_x, map_y)

            if SHOW_FRONT_SLOPE:
                draw_slope_text_perspective(perspective_frame, slope_deg=current_slope_deg)

            # ------------------------------------------
            # Preview
            # ------------------------------------------

            if SHOW_PREVIEW:
                display_frame = cv2.resize(
                    perspective_frame,
                    None,
                    fx=DISPLAY_SCALE,
                    fy=DISPLAY_SCALE,
                    interpolation=cv2.INTER_AREA,
                )
                cv2.imshow("Preview", display_frame)

                key = cv2.waitKey(1)
                if key == 27:
                    print("[INFO] Aborted by ESC")
                    break

            # ------------------------------------------
            # Video export
            # ------------------------------------------

            if WRITE_VIDEO:
                if ffmpeg_proc is None or ffmpeg_proc.stdin is None:
                    raise RuntimeError("ffmpeg stdin is not available.")
                ffmpeg_proc.stdin.write(perspective_frame.tobytes())

    finally:
        cv2.destroyAllWindows()

        if ffmpeg_proc is not None:
            if ffmpeg_proc.stdin is not None:
                ffmpeg_proc.stdin.close()

            return_code = ffmpeg_proc.wait()
            if return_code != 0:
                raise RuntimeError(f"ffmpeg exited with error code {return_code}.")

    if SHOW_STATISTICS:
        tracker_transform.print_final()
        tracker_gradient.print_final()

# --------------------------------------------------
# START PROCESSING & RENDERING
# --------------------------------------------------

def main():
    render_video_direct()

# --------------------------------------------------

if __name__ == "__main__":
    main()

# --------------------------------------------------