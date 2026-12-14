"""
Automated rosbag generation pipeline for Mid360 rawlog.

1. Input:
    - Rawlog folders containing segments must be placed in: "./Mid360_SIM/INPUT_rawlog"
    - The rawlogs can be downloaded from: https://vapor.cg.tuwien.ac.at/index.php/apps/files/files/2556745?dir=/Lidar
    - See "./Mid360_SIM/INPUT_rawlog/README.md" for details on the expected folder structure and how the rawlogs need to be placed.

2. Run:
    cd "/home/jakoblesny/Documents/Bachelorarbeit/outdoar/ar-visualization-pipeline/1_Camera_Pointcloud_Alignment"
    source /opt/ros/jazzy/setup.bash
    source ~/ws_livox/install/setup.bash
    source ~/fastlio_ws/install/setup.bash
    python3 "./Mid360_SIM/create_rosbag.py"

3. Output:
    - the generated rosbag can be found in here: "./Mid360_SIM/mid360_bag"

4. Visualize:
    - Terminal1:
        source /opt/ros/humble/setup.bash
        source ~/ws_livox/install/setup.bash
        source ~/fastlio_ws/install/setup.bash
        ros2 launch fast_lio mapping.launch.py

    - Terminal2:
        ros2 bag play ./Mid360_SIM/mid360_bag --start-offset 5
"""

# ------------------------------------------------------------------
# IMPORTS
# ------------------------------------------------------------------
# Future annotations allow using modern type hints more flexibly.
from __future__ import annotations

# Standard library imports
import argparse
import re
import shutil
from pathlib import Path

# ROS2 bag writing backend
import rosbag2_py

# ROS message types used to build IMU and LiDAR messages
from geometry_msgs.msg import Quaternion, Vector3
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from rclpy.serialization import serialize_message
from sensor_msgs.msg import Imu
from std_msgs.msg import Header

# Custom parser utilities for reading raw log entries
from parser_points_imu import InertialEntry, TimedPoint, iter_raw_file_entries


# ------------------------------------------------------------------
# HELPER FUNCTIONS
# ------------------------------------------------------------------
def sensor_topic_type():
    """
    Return the ROS2 message type names for the supported sensor topics.

    This keeps topic type definitions centralized so they are not
    duplicated across the writer setup.
    """
    return {
        "imu": "sensor_msgs/msg/Imu",
        "lidar": "livox_ros_driver2/msg/CustomMsg",
    }


def ns_to_stamp(ns: int) -> tuple[int, int]:
    """
    Convert a timestamp in nanoseconds into ROS-style seconds + nanoseconds.

    ROS message headers store time in two fields, so this helper performs
    the split once in a reusable way.
    """
    sec = int(ns // 1_000_000_000)
    nanosec = int(ns % 1_000_000_000)
    return sec, nanosec


def natural_sort_key(path: Path):
    """
    Build a natural sorting key for filenames.

    This ensures files like:
        file2.lrec, file10.lrec
    are sorted in human order instead of pure lexicographic order.
    """
    parts = re.split(r"(\d+)", path.name)
    return [int(p) if p.isdigit() else p.lower() for p in parts]


def build_imu_msg(entry: InertialEntry, frame_id: str = "livox_imu") -> Imu:
    """
    Convert one parsed inertial entry into a ROS2 IMU message.

    The function maps raw gyro and acceleration values into the standard
    sensor_msgs/Imu format and assigns a timestamp + frame ID.
    Orientation is set to identity because no orientation estimate is
    provided by the raw input.
    """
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
    """
    Convert a list of time-stamped LiDAR points into one Livox CustomMsg scan.

    The points are first sorted by time, then grouped under a common scan
    timebase defined by the first point timestamp. Each point stores only
    its offset relative to that base time, which matches the expected
    Livox message format.
    """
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

        # Store per-point time relative to the scan start.
        # Clamp the value into the valid uint32 range expected by the message.
        offset = int(p.timestamp - base_ts)
        if offset < 0:
            offset = 0
        elif offset > 0xFFFFFFFF:
            offset = 0xFFFFFFFF

        cp.offset_time = offset
        msg.points.append(cp)

    return msg


# ------------------------------------------------------------------
# BAG WRITER
# ------------------------------------------------------------------
class BagWriter:
    """
    High-level pipeline for converting raw sensor log files into a ROS2 bag.

    Responsibilities:
    1. Discover input files
    2. Configure the ROS2 bag writer
    3. Parse IMU and LiDAR entries from raw logs
    4. Convert parsed entries into ROS messages
    5. Write the messages into the output bag
    """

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
        # Store all runtime configuration for the conversion.
        self.rawlog_path = rawlog_path
        self.output_bag = output_bag
        self.imu_topic = imu_topic
        self.lidar_topic = lidar_topic
        self.imu_frame_id = imu_frame_id
        self.lidar_frame_id = lidar_frame_id
        self.lidar_hz = float(lidar_hz)
        self.lidar_id = int(lidar_id)
        self.lidar_imu_offset_ns = int(lidar_imu_offset_ns)

        # Convert LiDAR frequency into a scan duration in nanoseconds.
        # This duration is later used to group raw points into scans.
        self.scan_ns = int(1e9 / self.lidar_hz)

        # Validate the input path and collect all raw files to process.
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
        """
        Execute the full conversion process and write all messages into the ROS2 bag.

        For each input file:
        - IMU entries are written immediately as individual IMU messages.
        - LiDAR points are accumulated into time windows representing scans.
        - Each completed scan is converted into one Livox CustomMsg and written out.
        """
        writer = rosbag2_py.SequentialWriter()

        # Configure the output bag storage and serialization format.
        storage_options = rosbag2_py.StorageOptions(
            uri=str(self.output_bag),
            storage_id="sqlite3",
        )
        converter_options = rosbag2_py.ConverterOptions(
            input_serialization_format="cdr",
            output_serialization_format="cdr",
        )

        writer.open(storage_options, converter_options)

        # Create the output topics inside the bag before writing any data.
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

        # Global statistics across all processed files.
        total_imu = 0
        total_scans = 0
        total_points = 0

        for idx, rf in enumerate(self.raw_files, start=1):
            print(f"[INFO] [{idx}/{len(self.raw_files)}] Parse+Write: {rf.name}", flush=True)

            # Per-file state and counters.
            current_scan: list[TimedPoint] = []
            current_scan_start_ts: int | None = None
            imu_count = 0
            scan_count = 0
            point_count = 0

            # Stream through all parsed entries from the current raw file.
            for kind, entry in iter_raw_file_entries(rf):
                if kind == "imu":
                    # IMU samples are converted 1:1 into ROS IMU messages.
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
                    # LiDAR points may optionally be shifted in time to compensate
                    # for a known IMU/LiDAR timing offset.
                    p = TimedPoint(
                        timestamp=int(entry.timestamp) + self.lidar_imu_offset_ns,
                        point_xyz_m=entry.point_xyz_m,
                        reflectivity=entry.reflectivity,
                        tag=entry.tag,
                    )

                    # Group points into scans based on the configured scan duration.
                    if current_scan_start_ts is None:
                        current_scan_start_ts = p.timestamp
                        current_scan = [p]
                    elif p.timestamp - current_scan_start_ts < self.scan_ns:
                        current_scan.append(p)
                    else:
                        # Once the time window is exceeded, finalize the current scan
                        # and start a new one with the current point.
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

            # Flush the final unfinished scan after reaching end-of-file.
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

        # Print final summary for the whole conversion run.
        print(
            f"[INFO] Bag written: {self.output_bag} | "
            f"IMU={total_imu} Points={total_points} Scans={total_scans}",
            flush=True,
        )


# ------------------------------------------------------------------
# ENTRY POINT
# ------------------------------------------------------------------
def main():
    """
    Define the conversion configuration and run the raw-log-to-bag pipeline.
    """
    rawlog_path = Path("./Mid360_SIM/INPUT_rawlog")
    output_bag = Path("./Mid360_SIM/mid360_bag")

    imu_topic = "/livox/imu"
    lidar_topic = "/livox/lidar"
    imu_frame_id = "livox_imu"
    lidar_frame_id = "livox_lidar"
    lidar_hz = 10.0
    lidar_id = 0
    lidar_imu_offset_ns = 0

    # Remove an existing output bag so the conversion starts from a clean state.
    if output_bag.exists():
        shutil.rmtree(output_bag)

    writer = BagWriter(
        rawlog_path=rawlog_path,
        output_bag=output_bag,
        imu_topic=imu_topic,
        lidar_topic=lidar_topic,
        imu_frame_id=imu_frame_id,
        lidar_frame_id=lidar_frame_id,
        lidar_hz=lidar_hz,
        lidar_id=lidar_id,
        lidar_imu_offset_ns=lidar_imu_offset_ns,
    )
    writer.write()


if __name__ == "__main__":
    main()