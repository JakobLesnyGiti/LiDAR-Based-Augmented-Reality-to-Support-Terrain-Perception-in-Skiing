# -------------------------------------------------------------------------------------
# IMPORTS
# -------------------------------------------------------------------------------------

import os
import laspy
import numpy as np
import rosbag2_py
import cv2
import yaml

from scipy.spatial.transform import Rotation, Slerp
from rosidl_runtime_py.utilities import get_message
from rclpy.serialization import deserialize_message


# -------------------------------------------------------------------------------------
# ODOMETRY CLASS DEFINITION
# -------------------------------------------------------------------------------------

class Odometry:

    # ---------------------------------------------------------------------------------

    def __init__(self, path_laser_map: str, path_rosbag: str, image_topic: str, odom_topic: str):
        self.laser_map = self.load_laser_map_from_las(path_laser_map)
        self.path_rosbag = path_rosbag
        self.image_topic = image_topic
        self.odom_topic = odom_topic

    # ---------------------------------------------------------------------------------



    def get_laser_map(self):
        return self.laser_map

    def load_laser_map_from_las(self, path_laser_map: str):
        """Load the registered laser map from a LAS file."""

        if not os.path.exists(path_laser_map):
            raise FileNotFoundError(f"Laser map not found: {path_laser_map}")

        las = laspy.read(path_laser_map)
        points = np.column_stack((las.x, las.y, las.z)).astype(np.float32)

        if points.shape[0] == 0:
            raise RuntimeError("Laser map contains no points.")

        print(f"[INFO] Loaded laser map: {points.shape[0]} points")
        return points

    # ---------------------------------------------------------------------------------

    def get_rosbag_storage_id(self):
        """Read storage type from metadata.yaml."""
        metadata_yaml = os.path.join(self.path_rosbag, "metadata.yaml")
        if not os.path.exists(metadata_yaml):
            raise FileNotFoundError(f"metadata.yaml not found: {metadata_yaml}")

        with open(metadata_yaml, "r", encoding="utf-8") as f:
            meta = yaml.safe_load(f)

        info = meta.get("rosbag2_bagfile_information", {})

        storage_id = info.get("storage_identifier") or info.get("storage_id")
        if not storage_id:
            raise RuntimeError(f"Could not determine storage type from: {metadata_yaml}")

        return storage_id

    # ---------------------------------------------------------------------------------

    def stamp_to_ns(self, msg, fallback_ns: int) -> int:
        """Return header timestamp in ns if available, otherwise fallback bag timestamp."""
        try:
            return int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        except Exception:
            return int(fallback_ns)
    
    # ---------------------------------------------------------------------------------


    def open_reader(self):
        """Open a rosbag sequential reader."""

        storage_id = self.get_rosbag_storage_id()

        storage_options = rosbag2_py.StorageOptions(
            uri=self.path_rosbag,
            storage_id=storage_id
        )
        converter_options = rosbag2_py.ConverterOptions(
            input_serialization_format="cdr",
            output_serialization_format="cdr"
        )

        reader = rosbag2_py.SequentialReader()
        reader.open(storage_options, converter_options)
        return reader

    # ---------------------------------------------------------------------------------

    def get_topic_type_map(self, reader):
        """Return a mapping from topic name to ROS message type."""

        topics_and_types = reader.get_all_topics_and_types()
        return {topic.name: topic.type for topic in topics_and_types}

    # ---------------------------------------------------------------------------------

    def load_all_odometry_arrays(self):
        """Load all odometry timestamps, positions and quaternions."""

        reader = self.open_reader()
        topic_type_map = self.get_topic_type_map(reader)

        if self.odom_topic not in topic_type_map:
            raise RuntimeError(f"Odometry topic not found: {self.odom_topic}")

        odom_type = get_message(topic_type_map[self.odom_topic])

        times_ns = []
        positions = []
        quats = []

        while reader.has_next():
            topic, data, t_ns = reader.read_next()

            if topic != self.odom_topic:
                continue

            msg = deserialize_message(data, odom_type)

            stamp_ns = self.stamp_to_ns(msg, t_ns)

            pos = msg.pose.pose.position
            ori = msg.pose.pose.orientation

            times_ns.append(stamp_ns)
            positions.append((pos.x, pos.y, pos.z))
            quats.append((ori.x, ori.y, ori.z, ori.w))

        if not times_ns:
            raise RuntimeError("No odometry messages found.")

        times_ns = np.asarray(times_ns, dtype=np.int64)
        positions = np.asarray(positions, dtype=np.float32)
        quats = np.asarray(quats, dtype=np.float32)

        # sort by time
        sort_idx = np.argsort(times_ns)
        times_ns = times_ns[sort_idx]
        positions = positions[sort_idx]
        quats = quats[sort_idx]

        # remove duplicate timestamps
        _, unique_idx = np.unique(times_ns, return_index=True)
        times_ns = times_ns[unique_idx]
        positions = positions[unique_idx]
        quats = quats[unique_idx]

        print(f"[INFO] Loaded odometry messages: {len(times_ns)}")
        return times_ns, positions, quats

    # ---------------------------------------------------------------------------------

    def load_all_image_timestamps(self):
        """Load all image timestamps from the image topic."""

        reader = self.open_reader()
        topic_type_map = self.get_topic_type_map(reader)

        if self.image_topic not in topic_type_map:
            raise RuntimeError(f"Image topic not found: {self.image_topic}")

        image_type = get_message(topic_type_map[self.image_topic])
        times_ns = []

        while reader.has_next():
            topic, data, t_ns = reader.read_next()
            if topic != self.image_topic:
                continue

            msg = deserialize_message(data, image_type)
            stamp_ns = self.stamp_to_ns(msg, t_ns)
            times_ns.append(stamp_ns)

        if not times_ns:
            raise RuntimeError("No image timestamps found.")

        times_ns = np.asarray(times_ns, dtype=np.int64)
        print(f"[INFO] Loaded image timestamps: {len(times_ns)}")
        return times_ns

    # ---------------------------------------------------------------------------------

    def compute_nearest_odom_dt_ms(
        self,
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

    # ---------------------------------------------------------------------------------

    def interpolate_poses_for_frames(
        self,
        image_times_ns: np.ndarray,
        odom_times_ns: np.ndarray,
        odom_positions: np.ndarray,
        odom_quats: np.ndarray,
        max_time_diff_ms: float | None = None
    ):
        """Interpolate position and orientation for all image timestamps."""

        if len(odom_times_ns) < 2:
            raise RuntimeError("At least two odometry poses are required for interpolation.")

        image_times_ns = np.asarray(image_times_ns, dtype=np.int64)
        odom_times_ns = np.asarray(odom_times_ns, dtype=np.int64)
        odom_positions = np.asarray(odom_positions, dtype=np.float32)
        odom_quats = np.asarray(odom_quats, dtype=np.float32)

        time_origin_ns = odom_times_ns[0]
        odom_times_s = (odom_times_ns - time_origin_ns).astype(np.float64) * 1e-9
        image_times_s = (image_times_ns - time_origin_ns).astype(np.float64) * 1e-9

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
        query_times_ns_valid = image_times_ns[valid_indices]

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

        # sort odometry by time
        sort_idx = np.argsort(odom_times_ns)
        odom_times_ns = odom_times_ns[sort_idx]
        odom_times_s = odom_times_s[sort_idx]
        odom_positions = odom_positions[sort_idx]
        odom_quats = odom_quats[sort_idx]

        # remove duplicate timestamps, keep first occurrence
        unique_times_ns, unique_idx = np.unique(odom_times_ns, return_index=True)
        odom_times_ns = odom_times_ns[unique_idx]
        odom_times_s = odom_times_s[unique_idx]
        odom_positions = odom_positions[unique_idx]
        odom_quats = odom_quats[unique_idx]

        if len(odom_times_s) < 2:
            raise RuntimeError("Not enough unique odometry timestamps for SLERP.")

        rotations = Rotation.from_quat(odom_quats)
        slerp = Slerp(odom_times_s, rotations)
        interp_rots = slerp(query_times_s)
        interp_quats[valid_indices] = interp_rots.as_quat().astype(np.float32)

        dt_ms_abs, dt_ms_signed = self.compute_nearest_odom_dt_ms(
            query_times_ns_valid,
            odom_times_ns
        )
        dt_ms_abs_all[valid_indices] = dt_ms_abs
        dt_ms_signed_all[valid_indices] = dt_ms_signed

        if max_time_diff_ms is None:
            valid_pose_mask[valid_indices] = True
        else:
            ok = dt_ms_abs <= max_time_diff_ms
            valid_pose_mask[valid_indices[ok]] = True

        return interp_positions, interp_quats, valid_pose_mask, dt_ms_abs_all, dt_ms_signed_all

    # ---------------------------------------------------------------------------------

    def get_iter_frame_odom_mapping(self):
        """Yield decoded image frames together with interpolated poses."""

        odom_times_ns, odom_positions, odom_quats = self.load_all_odometry_arrays()
        image_times_ns = self.load_all_image_timestamps()

        interp_positions, interp_quats, valid_pose_mask, dt_ms_abs_all, dt_ms_signed_all = self.interpolate_poses_for_frames(
            image_times_ns=image_times_ns,
            odom_times_ns=odom_times_ns,
            odom_positions=odom_positions,
            odom_quats=odom_quats,
            max_time_diff_ms=100,
        )

        reader = self.open_reader()
        topic_type_map = self.get_topic_type_map(reader)

        if self.image_topic not in topic_type_map:
            raise RuntimeError(f"Image topic not found: {self.image_topic}")

        image_type = get_message(topic_type_map[self.image_topic])

        frame_idx = 0
        image_idx = 0
        skipped_no_pose = 0
        skipped_decode = 0

        while reader.has_next():
            topic, data, t_ns = reader.read_next()

            if topic != self.image_topic:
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

    # ---------------------------------------------------------------------------------