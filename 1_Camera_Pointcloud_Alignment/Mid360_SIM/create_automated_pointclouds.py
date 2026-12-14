"""
Automated point cloud generation pipeline for Mid360 rawlogs. Works if you want one pointcloud, but also for more than one.

0. Prerequisites: 
    - adjust paths in the script
    - adapt the constant ENABLE_RVIZ 

1. Input:
    - Rawlog folders containing segments must be placed in: "./Mid360_SIM/INPUT_rawlog"
    - The rawlogs can be downloaded from: https://vapor.cg.tuwien.ac.at/index.php/apps/files/files/2556745?dir=/Lidar
    - See "./Mid360_SIM/INPUT_rawlog/README.md" for details on the expected folder structure and how the rawlogs need to be placed.

2. Run:
    cd "/home/jakoblesny/Documents/Bachelorarbeit/outdoar/ar-visualization-pipeline/1_Camera_Pointcloud_Alignment/Mid360_SIM"
    source /opt/ros/jazzy/setup.bash
    source ~/ws_livox/install/setup.bash
    source ~/fastlio_ws/install/setup.bash
    python3 create_automated_pointclouds.py

3. Output:
    - One registered point cloud (.las) is generated for each rawlog folder.
    - The output files are stored in: "./Mid360_SIM/OUTPUT_Pointclouds"

"""

from __future__ import annotations

import argparse
import os
import re
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import laspy
import rclpy
from rclpy.node import Node
from rclpy.serialization import serialize_message

import rosbag2_py
import sensor_msgs_py.point_cloud2 as pc2

from geometry_msgs.msg import Quaternion, Vector3
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from sensor_msgs.msg import Imu, PointCloud2
from std_msgs.msg import Header

ENABLE_RVIZ = False

# ============================================================
# PFAD-AUFLÖSUNG
# ============================================================

def resolve_existing_path(candidates: list[Path]) -> Path:
    for p in candidates:
        if p.exists():
            return p
    raise FileNotFoundError(
        "Keiner der erwarteten Pfade existiert:\n" +
        "\n".join(str(p) for p in candidates)
    )


BASE_DIR = resolve_existing_path([
    Path("/home/jakoblesny/Documents/Bachelorarbeit/outdoar/ar-visualization-pipeline/1_Camera_Pointcloud_Alignment"),
    Path("/home/jakoblesny/Dokumente/Bachelorarbeit/outdoar/ar-visualization-pipeline/1_Camera_Pointcloud_Alignment"),
])

MID360_DIR = BASE_DIR / "Mid360_SIM"

INPUT_ROOT = resolve_existing_path([
    MID360_DIR / "INPUT_rawlog",
    MID360_DIR / "Input_rawlog",
    MID360_DIR / "INPUT_rawlogs",
    MID360_DIR / "Input_rawlogs",
])

OUTPUT_LAS_DIR = MID360_DIR / "OUTPUT_Pointclouds"
TEMP_BAG_PATH = MID360_DIR / "mid360_bag"

ROS_SETUP = "/opt/ros/jazzy/setup.bash"
LIVOX_SETUP = str(Path.home() / "ws_livox/install/setup.bash")
FASTLIO_SETUP = str(Path.home() / "fastlio_ws/install/setup.bash")

LASER_MAP_TOPIC = "/Laser_map"


# ============================================================
# ALLGEMEINE HELPERS
# ============================================================

def natural_sort_key(path: Path):
    parts = re.split(r"(\d+)", path.name)
    return [int(p) if p.isdigit() else p.lower() for p in parts]


def sanitize_output_name(folder_name: str) -> str:
    if folder_name.startswith("rawlog_"):
        return folder_name[len("rawlog_"):]
    return folder_name


def run_bash(cmd: str, check: bool = True) -> int:
    print(f"\n[RUN]\n{cmd}\n", flush=True)
    result = subprocess.run(cmd, shell=True, executable="/bin/bash")
    if check and result.returncode != 0:
        raise RuntimeError(f"Command failed with return code {result.returncode}")
    return result.returncode


def popen_bash(cmd: str) -> subprocess.Popen:
    print(f"\n[POPEN]\n{cmd}\n", flush=True)
    return subprocess.Popen(
        cmd,
        shell=True,
        executable="/bin/bash",
        preexec_fn=os.setsid,
    )


def stop_process(proc: subprocess.Popen | None, name: str):
    if proc is None:
        return
    if proc.poll() is not None:
        return

    print(f"[INFO] Stopping {name} (pid={proc.pid})", flush=True)

    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        proc.wait(timeout=10)
        return
    except Exception:
        pass

    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
        proc.wait(timeout=5)
        return
    except Exception:
        pass

    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
    except Exception:
        pass


def wait_for_file(path: Path, timeout_sec: int = 20) -> bool:
    start = time.time()
    while time.time() - start < timeout_sec:
        if path.exists():
            return True
        time.sleep(1)
    return False


# ============================================================
# ROHBAG -> ROSBAG TEIL
# (aus deinem Script übernommen / integriert)
# ============================================================

class InertialEntry:
    def __init__(self, timestamp: int, gyro, acceleration):
        self.timestamp = int(timestamp)
        self.gyro = gyro
        self.acceleration = acceleration


class TimedPoint:
    def __init__(self, timestamp: int, point_xyz_m, reflectivity, tag):
        self.timestamp = int(timestamp)
        self.point_xyz_m = point_xyz_m
        self.reflectivity = reflectivity
        self.tag = tag


def iter_raw_file_entries(raw_file: Path):
    """
    Erwartet parser_points_imu.py im selben Workspace wie dein bisheriges Script.
    Wir importieren dynamisch, damit das Master-Script alleine bleibt.
    """
    parser_module_dir = MID360_DIR
    if str(parser_module_dir) not in sys.path:
        sys.path.insert(0, str(parser_module_dir))

    from parser_points_imu import iter_raw_file_entries as _iter_raw_file_entries
    for item in _iter_raw_file_entries(raw_file):
        yield item


def sensor_topic_type():
    return {
        "imu": "sensor_msgs/msg/Imu",
        "lidar": "livox_ros_driver2/msg/CustomMsg",
    }


def ns_to_stamp(ns: int) -> tuple[int, int]:
    sec = int(ns // 1_000_000_000)
    nanosec = int(ns % 1_000_000_000)
    return sec, nanosec


def build_imu_msg(entry: InertialEntry, frame_id: str = "livox_imu") -> Imu:
    msg = Imu()
    msg.header = Header()
    msg.header.frame_id = frame_id

    sec, nanosec = ns_to_stamp(entry.timestamp)
    msg.header.stamp.sec = sec
    msg.header.stamp.nanosec = nanosec

    msg.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
    msg.angular_velocity = Vector3(
        x=float(entry.gyro[0]),
        y=float(entry.gyro[1]),
        z=float(entry.gyro[2]),
    )
    msg.linear_acceleration = Vector3(
        x=float(entry.acceleration[0]),
        y=float(entry.acceleration[1]),
        z=float(entry.acceleration[2]),
    )
    return msg


def build_lidar_msg(
    points: list[TimedPoint],
    frame_id: str = "livox_lidar",
    lidar_id: int = 0,
) -> CustomMsg:
    if not points:
        raise ValueError("build_lidar_msg() got empty points")

    points = sorted(points, key=lambda p: p.timestamp)
    base_ts = int(points[0].timestamp)

    if base_ts < 0:
        raise ValueError(f"Negative LiDAR timebase not allowed: {base_ts}")

    msg = CustomMsg()
    msg.header = Header()
    msg.header.frame_id = frame_id

    sec, nanosec = ns_to_stamp(base_ts)
    msg.header.stamp.sec = sec
    msg.header.stamp.nanosec = nanosec

    msg.timebase = base_ts
    msg.lidar_id = int(lidar_id)
    msg.point_num = len(points)

    for p in points:
        cp = CustomPoint()
        cp.x = float(p.point_xyz_m[0])
        cp.y = float(p.point_xyz_m[1])
        cp.z = float(p.point_xyz_m[2])
        cp.reflectivity = int(p.reflectivity)
        cp.tag = int(p.tag)
        cp.line = 0

        offset = int(p.timestamp - base_ts)
        if offset < 0:
            offset = 0
        elif offset > 0xFFFFFFFF:
            offset = 0xFFFFFFFF

        cp.offset_time = offset
        msg.points.append(cp)

    return msg


class BagWriter:
    def __init__(
        self,
        rawlog_path: Path,
        output_bag: Path,
        imu_topic: str,
        lidar_topic: str,
        imu_frame_id: str,
        lidar_frame_id: str,
        lidar_hz: float,
        lidar_id: int,
        lidar_imu_offset_ns: int,
    ):
        self.rawlog_path = rawlog_path
        self.output_bag = output_bag
        self.imu_topic = imu_topic
        self.lidar_topic = lidar_topic
        self.imu_frame_id = imu_frame_id
        self.lidar_frame_id = lidar_frame_id
        self.lidar_hz = float(lidar_hz)
        self.lidar_id = int(lidar_id)
        self.lidar_imu_offset_ns = int(lidar_imu_offset_ns)
        self.scan_ns = int(1e9 / self.lidar_hz)

        if not self.rawlog_path.exists():
            raise FileNotFoundError(f"Pfad nicht gefunden: {self.rawlog_path}")

        if self.rawlog_path.is_file():
            self.raw_files = [self.rawlog_path]
        elif self.rawlog_path.is_dir():
            self.raw_files = sorted(self.rawlog_path.glob("*.lrec"), key=natural_sort_key)
            if not self.raw_files:
                raise FileNotFoundError(f"No .lrec-files found in: {self.rawlog_path}")
        else:
            raise ValueError(f"Invalid Path: {self.rawlog_path}")

    def write(self):
        writer = rosbag2_py.SequentialWriter()

        storage_options = rosbag2_py.StorageOptions(
            uri=str(self.output_bag),
            storage_id="sqlite3",
        )
        converter_options = rosbag2_py.ConverterOptions(
            input_serialization_format="cdr",
            output_serialization_format="cdr",
        )

        writer.open(storage_options, converter_options)

        writer.create_topic(
            rosbag2_py.TopicMetadata(
                id=0,
                name=self.imu_topic,
                type=sensor_topic_type()["imu"],
                serialization_format="cdr",
            )
        )
        writer.create_topic(
            rosbag2_py.TopicMetadata(
                id=1,
                name=self.lidar_topic,
                type=sensor_topic_type()["lidar"],
                serialization_format="cdr",
            )
        )

        total_imu = 0
        total_scans = 0
        total_points = 0

        for idx, rf in enumerate(self.raw_files, start=1):
            print(f"[INFO] [{idx}/{len(self.raw_files)}] Parse+Write: {rf.name}", flush=True)

            current_scan: list[TimedPoint] = []
            current_scan_start_ts: int | None = None
            imu_count = 0
            scan_count = 0
            point_count = 0

            for kind, entry in iter_raw_file_entries(rf):
                if kind == "imu":
                    imu = InertialEntry(
                        timestamp=int(entry.timestamp),
                        gyro=entry.gyro,
                        acceleration=entry.acceleration,
                    )

                    msg = build_imu_msg(imu, frame_id=self.imu_frame_id)
                    writer.write(
                        self.imu_topic,
                        serialize_message(msg),
                        int(imu.timestamp),
                    )
                    imu_count += 1
                    total_imu += 1

                elif kind == "point":
                    p = TimedPoint(
                        timestamp=int(entry.timestamp) + self.lidar_imu_offset_ns,
                        point_xyz_m=entry.point_xyz_m,
                        reflectivity=entry.reflectivity,
                        tag=entry.tag,
                    )

                    if current_scan_start_ts is None:
                        current_scan_start_ts = p.timestamp
                        current_scan = [p]
                    elif p.timestamp - current_scan_start_ts < self.scan_ns:
                        current_scan.append(p)
                    else:
                        msg = build_lidar_msg(
                            points=current_scan,
                            frame_id=self.lidar_frame_id,
                            lidar_id=self.lidar_id,
                        )
                        writer.write(
                            self.lidar_topic,
                            serialize_message(msg),
                            int(msg.timebase),
                        )
                        scan_count += 1
                        total_scans += 1

                        current_scan = [p]
                        current_scan_start_ts = p.timestamp

                    point_count += 1
                    total_points += 1

            if current_scan:
                msg = build_lidar_msg(
                    points=current_scan,
                    frame_id=self.lidar_frame_id,
                    lidar_id=self.lidar_id,
                )
                writer.write(
                    self.lidar_topic,
                    serialize_message(msg),
                    int(msg.timebase),
                )
                scan_count += 1
                total_scans += 1

            print(
                f"[INFO] [{idx}/{len(self.raw_files)}] Finished: {rf.name} | "
                f"IMU={imu_count} Points={point_count} Scans={scan_count}",
                flush=True,
            )

        print(
            f"[INFO] Bag written: {self.output_bag} | "
            f"IMU={total_imu} Points={total_points} Scans={total_scans}",
            flush=True,
        )


def create_rosbag_for_folder(rawlog_folder: Path):
    if TEMP_BAG_PATH.exists():
        shutil.rmtree(TEMP_BAG_PATH)

    writer = BagWriter(
        rawlog_path=rawlog_folder,
        output_bag=TEMP_BAG_PATH,
        imu_topic="/livox/imu",
        lidar_topic="/livox/lidar",
        imu_frame_id="livox_imu",
        lidar_frame_id="livox_lidar",
        lidar_hz=10.0,
        lidar_id=0,
        lidar_imu_offset_ns=0,
    )
    writer.write()

    if not TEMP_BAG_PATH.exists():
        raise RuntimeError(f"Bag was not created: {TEMP_BAG_PATH}")


# ============================================================
# MAP SAVER TEIL
# (aus deinem Script integriert)
# ============================================================

def read_xyz_points_from_cloud(msg: PointCloud2) -> np.ndarray:
    points_iter = pc2.read_points(
        msg,
        field_names=("x", "y", "z"),
        skip_nans=True
    )

    points_list = list(points_iter)

    if len(points_list) == 0:
        return np.empty((0, 3), dtype=np.float32)

    first = points_list[0]

    if hasattr(first, "dtype") and getattr(first.dtype, "names", None) is not None:
        points = np.array(
            [[p["x"], p["y"], p["z"]] for p in points_list],
            dtype=np.float32
        )
    else:
        points = np.array(
            [(p[0], p[1], p[2]) for p in points_list],
            dtype=np.float32
        )

    return points


class MapSaver(Node):
    def __init__(self, output_map_path: Path):
        super().__init__("map_saver")
        self.output_map_path = output_map_path
        self.latest_points = np.empty((0, 3), dtype=np.float32)

        self.subscription = self.create_subscription(
            PointCloud2,
            LASER_MAP_TOPIC,
            self.callback,
            10
        )

        self.get_logger().info(f"Warte auf Topic: {LASER_MAP_TOPIC}")
        self.get_logger().info(f"Zielpfad: {self.output_map_path}")

    def callback(self, msg: PointCloud2):
        points = read_xyz_points_from_cloud(msg)
        if len(points) == 0:
            return

        self.latest_points = points
        self.get_logger().info(f"Map Update empfangen: {len(points)} Punkte")

    def save_map(self) -> bool:
        if len(self.latest_points) == 0:
            self.get_logger().warn("Keine Map empfangen – nichts gespeichert.")
            return False

        self.output_map_path.parent.mkdir(parents=True, exist_ok=True)

        points = self.latest_points.astype(np.float64)

        header = laspy.LasHeader(point_format=3, version="1.2")
        header.x_scale = 0.001
        header.y_scale = 0.001
        header.z_scale = 0.001

        las = laspy.LasData(header)
        las.x = points[:, 0]
        las.y = points[:, 1]
        las.z = points[:, 2]
        las.write(self.output_map_path)

        self.get_logger().info(
            f"Map gespeichert: {self.output_map_path} ({len(points)} Punkte)"
        )
        return True


def run_mapsaver_subprocess(output_las_path: Path):
    rclpy.init()
    node = MapSaver(output_las_path)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\nCtrl+C erkannt – speichere letzte Map ...", flush=True)
    finally:
        node.save_map()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


# ============================================================
# FASTLIO / BAG PLAY
# ============================================================

def start_fastlio() -> subprocess.Popen:
    if ENABLE_RVIZ:
        cmd = (
            f"source '{ROS_SETUP}' && "
            f"source '{LIVOX_SETUP}' && "
            f"source '{FASTLIO_SETUP}' && "
            f"ros2 launch fast_lio mapping.launch.py"
        )
    else:
        cmd = (
            f"source '{ROS_SETUP}' && "
            f"source '{LIVOX_SETUP}' && "
            f"source '{FASTLIO_SETUP}' && "
            f"ros2 launch fast_lio mapping.launch.py rviz:=false"
        )
    return popen_bash(cmd)

def start_mapsaver_process(output_las_path: Path) -> subprocess.Popen:
    return subprocess.Popen(
        [
            sys.executable,
            str(Path(__file__).resolve()),
            "--mode", "mapsaver",
            "--output_las", str(output_las_path),
        ],
        preexec_fn=os.setsid,
    )


def play_bag():
    cmd = (
        f"source '{ROS_SETUP}' && "
        f"source '{LIVOX_SETUP}' && "
        f"ros2 bag play '{TEMP_BAG_PATH}'"
    )
    run_bash(cmd)


# ============================================================
# MASTER PIPELINE
# ============================================================

def process_one_folder(rawlog_folder: Path):
    folder_name = rawlog_folder.name
    output_name = sanitize_output_name(folder_name) + ".las"
    output_las_path = OUTPUT_LAS_DIR / output_name

    print("\n" + "=" * 80, flush=True)
    print(f"[INFO] Processing folder: {rawlog_folder}", flush=True)
    print(f"[INFO] Output LAS: {output_las_path}", flush=True)
    print("=" * 80 + "\n", flush=True)

    fastlio_proc = None
    mapsaver_proc = None

    try:
        print("[STEP 1] Create rosbag", flush=True)
        create_rosbag_for_folder(rawlog_folder)

        print("[STEP 2] Start FastLIO", flush=True)
        fastlio_proc = start_fastlio()
        time.sleep(8)

        print("[STEP 3] Start MapSaver", flush=True)
        mapsaver_proc = start_mapsaver_process(output_las_path)
        time.sleep(3)

        print("[STEP 4] Play rosbag", flush=True)
        play_bag()

        print("[STEP 5] Wait for final map updates", flush=True)
        time.sleep(5)

    finally:
        print("[STEP 6] Stop MapSaver", flush=True)
        stop_process(mapsaver_proc, "MapSaver")

        print("[STEP 7] Stop FastLIO", flush=True)
        stop_process(fastlio_proc, "FastLIO")

    if wait_for_file(output_las_path, timeout_sec=15):
        print(f"[SUCCESS] Created: {output_las_path}", flush=True)
    else:
        print(f"[WARNING] No LAS file found: {output_las_path}", flush=True)


def run_master():
    OUTPUT_LAS_DIR.mkdir(parents=True, exist_ok=True)

    rawlog_folders = sorted(
        [p for p in INPUT_ROOT.iterdir() if p.is_dir()],
        key=natural_sort_key
    )

    if not rawlog_folders:
        raise FileNotFoundError(f"No rawlog folders found in: {INPUT_ROOT}")

    print(f"[INFO] Found {len(rawlog_folders)} rawlog folders.", flush=True)

    for folder in rawlog_folders:
        process_one_folder(folder)

    print("\n[INFO] Finished all folders.", flush=True)


# ============================================================
# MAIN
# ============================================================

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=["master", "mapsaver"], default="master")
    parser.add_argument("--output_las", type=str, default="")
    args = parser.parse_args()

    if args.mode == "mapsaver":
        if not args.output_las:
            raise ValueError("--output_las is required in mapsaver mode")
        run_mapsaver_subprocess(Path(args.output_las))
        return

    run_master()


if __name__ == "__main__":
    main()