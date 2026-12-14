"""
This script combines Pose Esimtation + Transformation Pointcloud in Camera Frame + rendering Video with Pointcloud in Equirectangular
THIS VERSION CONTAINS no gradient overlay and (Frame, Pose)- Mapping is done with nearest timestamp
SEE readme for more information!
"""

# --------------------------------------------------
# IMPORTS
# --------------------------------------------------

import os
import cv2
import bisect
import subprocess
import numpy as np
import rosbag2_py
import rclpy
import laspy

from scipy.spatial.transform import Rotation as R
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


# --------------------------------------------------
# INPUT / OUTPUT
# --------------------------------------------------

BAG_PATH = "/home/jakoblesny/Dokumente/Bachelorarbeit/outdoar/ar-visualization-pipeline/1_Camera_Pointcloud_Alignment/Insta360_SIM/OUTPUT/total_bag"
LASER_MAP_PATH = "/home/jakoblesny/Dokumente/Bachelorarbeit/outdoar/ar-visualization-pipeline/1_Camera_Pointcloud_Alignment/Insta360_SIM/OUTPUT/laser_map.las"

IMAGE_TOPIC = "/video/image/compressed"
ODOM_TOPIC = "/Odometry"

OUTPUT_DIR = "/home/jakoblesny/Dokumente/Bachelorarbeit/outdoar/ar-visualization-pipeline/1_Camera_Pointcloud_Alignment/Insta360_SIM/OUTPUT"
RAW_MP4_PATH = os.path.join(OUTPUT_DIR, "projected_output_raw.mp4")
FINAL_360_MP4_PATH = os.path.join(OUTPUT_DIR, "projected_output_360.mp4")


# --------------------------------------------------
# SETTINGS
# --------------------------------------------------
SHOW_PREVIEW = True

OUTPUT_FPS = 30.0
CRF = 18
X264_PRESET = "slow"

# maximales erlaubtes Zeitdelta zwischen Frame und Pose
MAX_TIME_DIFF_MS = 100.0

# nur Punkte im Umkreis der aktuellen Pose verwenden
RELEVANT_POINTS_RADIUS_M = 15.0

DISPLAY_SCALE = 0.35
POINT_RADIUS_PX = 4

PREVIEW_WINDOW_NAME = "preview"
PREVIEW_WINDOW_WIDTH = 1400
PREVIEW_WINDOW_HEIGHT = 700


def get_rosbag_storage_id(bag_path: str) -> str:
    """Liest aus metadata.yaml das Storage-Format der Bag."""
    metadata_yaml = os.path.join(bag_path, "metadata.yaml")
    if not os.path.exists(metadata_yaml):
        raise FileNotFoundError(f"Keine metadata.yaml gefunden: {metadata_yaml}")

    with open(metadata_yaml, "r", encoding="utf-8") as f:
        content = f.read()

    if "storage_id: mcap" in content:
        return "mcap"
    if "storage_id: sqlite3" in content:
        return "sqlite3"
    return "sqlite3"


def open_reader(bag_path: str):
    """Öffnet die ROS2-Bag für sequentielles Lesen."""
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


def get_topic_type_map(reader):
    """Gibt ein Mapping topic_name -> msg_type zurück."""
    topics_and_types = reader.get_all_topics_and_types()
    return {topic.name: topic.type for topic in topics_and_types}


def load_laser_map_from_las(las_path: str) -> np.ndarray:
    """Lädt die globale Punktwolke aus der .las-Datei."""
    if not os.path.exists(las_path):
        raise FileNotFoundError(f"Laser-Map nicht gefunden: {las_path}")

    las = laspy.read(las_path)
    points = np.column_stack((las.x, las.y, las.z)).astype(np.float32)

    if points.shape[0] == 0:
        raise RuntimeError("Laser-Map enthält keine Punkte.")

    print(f"[INFO] Laser-Map geladen: {points.shape[0]} Punkte")
    return points


def load_all_odometry(bag_path: str):
    """
    Lädt alle Pose-Schätzungen aus /Odometry.
    Gespeichert werden Timestamp, Position und Orientierung.
    """
    reader = open_reader(bag_path)
    topic_type_map = get_topic_type_map(reader)

    if ODOM_TOPIC not in topic_type_map:
        raise RuntimeError(f"Odom-Topic nicht gefunden: {ODOM_TOPIC}")

    odom_type = get_message(topic_type_map[ODOM_TOPIC])

    odom_times_ns = []
    odom_entries = []

    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if topic != ODOM_TOPIC:
            continue

        msg = deserialize_message(data, odom_type)
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation

        odom_times_ns.append(int(t_ns))
        odom_entries.append({
            "odom_ts_ns": int(t_ns),
            "position_xyz": np.array([pos.x, pos.y, pos.z], dtype=np.float32),
            "orientation_xyzw": np.array([ori.x, ori.y, ori.z, ori.w], dtype=np.float32),
        })

    if not odom_times_ns:
        raise RuntimeError("Keine Odom-Nachrichten gefunden.")

    print(f"[INFO] Odom geladen: {len(odom_entries)}")
    return odom_times_ns, odom_entries


def find_closest_odom(image_ts_ns: int, odom_times_ns, odom_entries, max_time_diff_ms=None):
    """
    Findet die Pose mit dem kleinsten Zeitabstand zum Videoframe.
    Es werden nur der linke und rechte Nachbar geprüft, da die Timestamps sortiert sind.
    """
    idx = bisect.bisect_left(odom_times_ns, image_ts_ns)

    candidates = []
    if idx < len(odom_times_ns):
        candidates.append(idx)
    if idx > 0:
        candidates.append(idx - 1)

    if not candidates:
        return None

    best_idx = min(candidates, key=lambda i: abs(odom_times_ns[i] - image_ts_ns))
    best = odom_entries[best_idx]

    dt_ns_signed = best["odom_ts_ns"] - image_ts_ns
    dt_ms_signed = dt_ns_signed / 1e6
    dt_ms_abs = abs(dt_ms_signed)

    if max_time_diff_ms is not None and dt_ms_abs > max_time_diff_ms:
        return None

    return {
        "odom_ts_ns": best["odom_ts_ns"],
        "position_xyz": best["position_xyz"],
        "orientation_xyzw": best["orientation_xyzw"],
        "dt_ms": float(dt_ms_abs),
        "dt_ms_signed": float(dt_ms_signed),
    }


def iter_frames_with_matching_odom(bag_path: str):
    """
    Iteriert über alle Videoframes und ordnet jedem Frame
    die zeitlich nächste Pose aus /Odometry zu.
    """
    odom_times_ns, odom_entries = load_all_odometry(bag_path)

    reader = open_reader(bag_path)
    topic_type_map = get_topic_type_map(reader)

    if IMAGE_TOPIC not in topic_type_map:
        raise RuntimeError(f"Image-Topic nicht gefunden: {IMAGE_TOPIC}")

    image_type = get_message(topic_type_map[IMAGE_TOPIC])

    frame_idx = 0
    skipped_no_match = 0
    skipped_decode = 0

    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if topic != IMAGE_TOPIC:
            continue

        img_msg = deserialize_message(data, image_type)

        np_arr = np.frombuffer(img_msg.data, np.uint8)
        frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
        if frame is None:
            skipped_decode += 1
            continue

        match = find_closest_odom(
            image_ts_ns=int(t_ns),
            odom_times_ns=odom_times_ns,
            odom_entries=odom_entries,
            max_time_diff_ms=MAX_TIME_DIFF_MS
        )

        if match is None:
            skipped_no_match += 1
            continue

        yield {
            "frame_idx": frame_idx,
            "image_ts_ns": int(t_ns),
            "frame": frame,
            "position_xyz": match["position_xyz"],
            "orientation_xyzw": match["orientation_xyzw"],
            "odom_ts_ns": match["odom_ts_ns"],
            "dt_ms": match["dt_ms"],
            "dt_ms_signed": match["dt_ms_signed"],
        }

        frame_idx += 1

        if frame_idx % 100 == 0:
            print(
                f"[INFO] Frames verarbeitet: {frame_idx}, "
                f"skipped_no_match={skipped_no_match}, skipped_decode={skipped_decode}"
            )


def get_relevant_points(position_xyz: np.ndarray, laser_map: np.ndarray, radius=50.0):
    """Filtert nur die Punkte im Radius um die aktuelle Pose."""
    if position_xyz is None:
        return np.empty((0, 3), dtype=np.float32)

    px = np.float32(position_xyz[0])
    py = np.float32(position_xyz[1])
    pz = np.float32(position_xyz[2])

    dx = laser_map[:, 0] - px
    dy = laser_map[:, 1] - py
    dz = laser_map[:, 2] - pz

    dist2 = dx * dx + dy * dy + dz * dz
    mask = dist2 <= radius * radius

    return laser_map[mask]


def get_relevant_points_in_lidar_frame(
    points_world: np.ndarray,
    position_xyz: np.ndarray,
    orientation_xyzw: np.ndarray
):
    """Transformiert Punkte vom world-Frame in den LiDAR-Frame."""
    if len(points_world) == 0:
        return np.empty((0, 3), dtype=np.float32)

    t_wl = np.asarray(position_xyz, dtype=np.float32)
    R_wl = R.from_quat(np.asarray(orientation_xyzw, dtype=np.float32)).as_matrix().astype(np.float32)

    # Inverse Pose: world -> lidar
    R_lw = R_wl.T
    t_lw = -R_lw @ t_wl

    points_lidar = points_world @ R_lw.T + t_lw
    return points_lidar.astype(np.float32)


def get_relevant_points_in_camera_frame(points_lidar: np.ndarray):
    """Transformiert Punkte vom LiDAR-Frame in den Kamera-Frame."""
    if len(points_lidar) == 0:
        return np.empty((0, 3), dtype=np.float32)

    R_LC = np.array([
        [0.0, 0.0, 1.0],
        [-1.0, 0.0, 0.0],
        [0.0, -1.0, 0.0],
    ], dtype=np.float32)

    t_LC = np.array([-0.061, 0.056, 0.00], dtype=np.float32)

    points_camera = points_lidar @ R_LC.T + t_LC
    return points_camera.astype(np.float32)


def project_points_equirectangular(points_cam: np.ndarray, width: int, height: int):
    """Projiziert 3D-Punkte auf ein equirectangular Panoramabild."""
    if len(points_cam) == 0:
        return np.empty((0, 2), dtype=np.float32)

    x = points_cam[:, 0]
    y = points_cam[:, 1]
    z = points_cam[:, 2]

    norm = np.linalg.norm(points_cam, axis=1)
    valid = norm > 1e-6
    if not np.any(valid):
        return np.empty((0, 2), dtype=np.float32)

    x = x[valid]
    y = y[valid]
    z = z[valid]

    azimuth = np.arctan2(x, z)
    elevation = np.arctan2(-y, np.sqrt(x * x + z * z))

    u = (0.5 + azimuth / (2.0 * np.pi)) * width
    v = (0.5 - elevation / np.pi) * height

    return np.stack([u, v], axis=1).astype(np.float32)


def draw_projected_points(frame: np.ndarray, img_points: np.ndarray):
    """Zeichnet die projizierten 2D-Punkte auf das Bild."""
    if img_points.size == 0:
        return

    h, w = frame.shape[:2]
    xs = np.round(img_points[:, 0]).astype(np.int32)
    ys = np.round(img_points[:, 1]).astype(np.int32)

    valid = (xs >= 0) & (xs < w) & (ys >= 0) & (ys < h)
    xs = xs[valid]
    ys = ys[valid]

    for u, v in zip(xs, ys):
        cv2.circle(frame, (u, v), POINT_RADIUS_PX, (0, 0, 255), -1)


def start_ffmpeg_writer(output_mp4: str, width: int, height: int, fps: float):
    """Startet ffmpeg und nimmt rohe Frames über stdin entgegen."""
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

    print("[CMD]", " ".join(cmd))
    return subprocess.Popen(cmd, stdin=subprocess.PIPE)


def render_video_direct(output_mp4: str):
    """
    Hauptpipeline:
    1. Frame laden
    2. zeitlich nächste Pose suchen
    3. world -> lidar -> camera transformieren
    4. auf das 360°-Bild projizieren
    5. Video direkt mit ffmpeg schreiben
    """
    laser_map = load_laser_map_from_las(LASER_MAP_PATH)

    if SHOW_PREVIEW:
        cv2.namedWindow(PREVIEW_WINDOW_NAME, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(PREVIEW_WINDOW_NAME, PREVIEW_WINDOW_WIDTH, PREVIEW_WINDOW_HEIGHT)

    frame_count = 0
    ffmpeg_proc = None
    out_w = None
    out_h = None

    try:
        for item in iter_frames_with_matching_odom(BAG_PATH):
            frame = item["frame"]
            pos = item["position_xyz"]
            quat = item["orientation_xyzw"]
            frame_idx = item["frame_idx"]
            image_ts_ns = item["image_ts_ns"]
            odom_ts_ns = item["odom_ts_ns"]
            dt_ms = item["dt_ms"]
            dt_ms_signed = item["dt_ms_signed"]

            # nur Punkte in der Nähe der aktuellen Pose verwenden
            points_nearby = get_relevant_points(pos, laser_map, radius=RELEVANT_POINTS_RADIUS_M)

            # Transformationskette: world -> lidar -> camera
            points_nearby_lidar = get_relevant_points_in_lidar_frame(points_nearby, pos, quat)
            pts_ros_cam = get_relevant_points_in_camera_frame(points_nearby_lidar)

            h, w = frame.shape[:2]
            out_w, out_h = w, h

            if ffmpeg_proc is None:
                ffmpeg_proc = start_ffmpeg_writer(output_mp4, w, h, OUTPUT_FPS)

            img_points = project_points_equirectangular(pts_ros_cam, w, h)
            draw_projected_points(frame, img_points)

            print(
                f"[FRAME {frame_idx:06d}] "
                f"image_ts={image_ts_ns} | "
                f"odom_ts={odom_ts_ns} | "
                f"dt_signed={dt_ms_signed:+8.3f} ms | "
                f"|dt|={dt_ms:8.3f} ms | "
                f"nearby_pts={points_nearby.shape[0]} | "
                f"cam_pts={pts_ros_cam.shape[0]} | "
                f"drawn_pts={img_points.shape[0]}"
            )

            if SHOW_PREVIEW:
                display_frame = cv2.resize(
                    frame,
                    None,
                    fx=DISPLAY_SCALE,
                    fy=DISPLAY_SCALE,
                    interpolation=cv2.INTER_AREA
                )
                cv2.imshow(PREVIEW_WINDOW_NAME, display_frame)
                key = cv2.waitKey(1)
                if key == 27:
                    print("[INFO] Abbruch durch ESC")
                    break

            if ffmpeg_proc.stdin is None:
                raise RuntimeError("ffmpeg stdin ist nicht verfügbar.")

            ffmpeg_proc.stdin.write(frame.tobytes())
            frame_count += 1

            if frame_count % 100 == 0:
                print(f"[INFO] Frames an ffmpeg gestreamt: {frame_count}")

    finally:
        cv2.destroyAllWindows()

        if ffmpeg_proc is not None:
            if ffmpeg_proc.stdin is not None:
                ffmpeg_proc.stdin.close()
            return_code = ffmpeg_proc.wait()
            if return_code != 0:
                raise RuntimeError(f"ffmpeg wurde mit Fehlercode {return_code} beendet.")

    if frame_count == 0 or out_w is None or out_h is None:
        raise RuntimeError("Keine Frames exportiert.")

    return frame_count, out_w, out_h


def inject_360_metadata(input_mp4: str, output_mp4: str):
    """Fügt dem MP4 360°-Metadaten hinzu."""
    cmd = [
        "python3",
        "-m",
        "spatialmedia",
        "-i",
        "--stereo=none",
        input_mp4,
        output_mp4,
    ]
    subprocess.run(cmd, check=True)


def main():
    rclpy.init(args=None)

    try:
        os.makedirs(OUTPUT_DIR, exist_ok=True)

        if os.path.exists(RAW_MP4_PATH):
            os.remove(RAW_MP4_PATH)

        if os.path.exists(FINAL_360_MP4_PATH):
            os.remove(FINAL_360_MP4_PATH)

        render_video_direct(RAW_MP4_PATH)
        inject_360_metadata(RAW_MP4_PATH, FINAL_360_MP4_PATH)

    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()