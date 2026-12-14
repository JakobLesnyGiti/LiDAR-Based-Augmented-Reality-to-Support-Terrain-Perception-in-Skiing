# --------------------------------------------------
# IMPORTS
# --------------------------------------------------

from __future__ import annotations

import logging
import socket
import struct
import subprocess
import threading
import time
import uuid

import numpy as np
import orjson
import sys
import rclpy

from fps_counter import FPS_Counter
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import Imu, PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from state_manager import State_Manager
from std_msgs.msg import Header, String
from system_status_manager import System_Status_Manager
from udp_discovery_manager import UDP_Discovery_Manager
from pose_extrapolator import Pose_Extrapolator
from gravity_alignment import GravityAlignment
from transformation import Transformation
from visualization_msgs.msg import Marker, MarkerArray
from digital_terrain_model import LeafNode



# --------------------------------------------------
# SETUP
# --------------------------------------------------

logger = logging.getLogger(__name__)

# --------------------------------------------------
# UDP CONFIG
# --------------------------------------------------

# udp discovery
MAC_ADDRESS_RASPI = "XXX" # unity and raspi need to have same value
UDP_DISCOVERY_PORT = 50000

# flow visualization
FLOW_UDP_PORT = 50010

# trajectory visualization
TRAJECTORY_UDP_PORT = 50011

# odometry
ODOMETRY_UDP_PORT = 50001

# beam pro ip:
# 1. unity debug: "ipconfig getifaddr en0" --> DEBUG_MODE = True
# 2. beam pro with wifi connection: always "10.0.0.39" 
# 3. beam pro without wifi: "route -n get default" after connected to hotspot on macos 
BEAM_PRO_IP_DEBUG = "10.52.17.108"

# --------------------------------------------------
# COMMUNICATION MIDDLEWARE
# --------------------------------------------------

class Communication_Middelware(Node):
    """

        Provides the central communication interface between the processing system, 
        ROS 2, and the Unity visualization client. Can be seen as backend endpoint api.

        Communication with Unity is performed primarily via UDP, while ROS 2 is used
        for sensor input, system control, and debugging or visualization topics.

    """

    def __init__(
        self,
        transformation: Transformation,
        state_manager: State_Manager,
        DEBUG_MODE: bool,
        LOGGING_E2E: bool,
        fps_counter: FPS_Counter,
        system_manager,
        system_status_manager: System_Status_Manager,
        udp_discovery_manager: UDP_Discovery_Manager,
        gravity_alignment_manager: GravityAlignment,
        pose_extrapolator: Pose_Extrapolator,
        EXTRAPOLATE_POSE: bool

    ):
        """ 
            Initializes the Communication Middelware.
        """


        # --------------------------------------------------
        # APPLICATION COMPONENTS
        # --------------------------------------------------

        self.DEBUG_MODE = DEBUG_MODE
        self.LOGGING_E2E= LOGGING_E2E
        self.EXTRAPOLATE_POSE = EXTRAPOLATE_POSE
        self.state_manager = state_manager
        self.system_manager = system_manager
        self.fps_counter = fps_counter
        self.transformation = transformation
        self.gravity_alignment_manager = gravity_alignment_manager
        self.system_status_manager = system_status_manager
        self.udp_discovery_manager = udp_discovery_manager
        self.pose_extrapolator = pose_extrapolator


        self.pointcloud_dtype = None

        if not rclpy.ok():
            rclpy.init(args=None)

        self.boot_id = str(uuid.uuid4())

        super().__init__("communication_middleware")

        # --------------------------------------------------
        # QOS
        # --------------------------------------------------

        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

        visualization_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        control_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        # --------------------------------------------------
        # UDP / TIMER / ROS / VARIABLES
        # --------------------------------------------------
        
        # udp discovery
        self.discovery_udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.discovery_timer = self.create_timer(0.5, self.discovery_callback)

        # run mode
        self.selected_run_mode = "0"
        self.run_mode_subscription = self.create_subscription(String, "/run_mode", self.run_mode_callback, control_qos)

        # run raspi
        self.raspi_ready_timer = self.create_timer(1.0, self.publish_raspi_ready)
        self.run_system_publisher = self.create_publisher(String, "/run_system", control_qos)
        self.run_system_subscription = self.create_subscription(String, "/run_system", self.run_system_callback, control_qos)

        # system status
        self.system_status_timer = self.create_timer(1.0, self.system_status_callback)
        self.status_publisher = self.create_publisher(String, "/system_status", control_qos)

        # imu
        self.imu_subscription = self.create_subscription(Imu, "/livox/imu", self.imu_callback, sensor_qos)

        # pointcloud
        self.laser_map_subscription = self.create_subscription(PointCloud2, "/cloud_registered", self.cloud_registered_callback, sensor_qos)
        self.ground_cloud_publisher = self.create_publisher(PointCloud2, "/ground_segmented", visualization_qos)

        # odometry
        self.odometry_subscription = self.create_subscription(Odometry, "/Odometry", self.odometry_callback, sensor_qos)
        self.odometry_udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        # flow visualization
        self.flow_udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        # trajectory visualization
        self.trajectory_udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        # link mode
        self.link_mode_subscription = self.create_subscription(String,"/link_mode", self.link_mode_callback, control_qos)
        self.current_link_mode_publisher = self.create_publisher(String,"/current_link_mode", control_qos)

        
        if self.DEBUG_MODE:
            # sensing range visualization
            self.sensing_range_publisher = self.create_publisher(MarkerArray, "/sensing_range_debug", visualization_qos)

        if self.LOGGING_E2E:
            # e2e latency with RRT
            self.create_subscription(String, "/visualization_ack", self.visualization_ack_callback, 10)
            self.e2e_frame_counter = 0
            self.e2e_start_times = {}
            self.e2e_mutex = threading.Lock()


        logger.info("Communication_Middelware initialized")

    # --------------------------------------------------
    # UDP DISCOVERY >>
    # --------------------------------------------------
    def discovery_callback(self):
        """
            Sends the Raspberry Pi discovery message to the Beam Pro.
        """

        beam_pro_ip = self.udp_discovery_manager.get_beam_pro_ip()

        if beam_pro_ip is None:
            return

        try:
            discovery_message = MAC_ADDRESS_RASPI.encode()

            self.discovery_udp_socket.sendto(
                discovery_message,
                (beam_pro_ip, UDP_DISCOVERY_PORT),
            )

        except OSError:
            logger.exception("Failed to send UDP discovery message.")


    # -----------------------------------------------------------------
    # ROS TCP ENDPOINT >>
    # -----------------------------------------------------------------

    def start_ros2_tcp_endpoint(self):
        """
            Starts the ROS-TCP-Endpoint server used for communication with the Unity application.
            Sources the required ROS 2 and workspace environments and starts the
            default_server_endpoint process.    

        """

        command = (
            "source /opt/ros/jazzy/setup.bash && "
            "source ~/unity_ros2_ws/install/setup.bash && "
            "ros2 run ros_tcp_endpoint "
            "default_server_endpoint"
        )

        try:

            subprocess.run(
                [
                    "bash",
                    "-lc",
                    command,
                ],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                check=True
            )

        except Exception:
            logger.exception("ROS2 TCP Endpoint failed.")
            sys.exit(1)

    # --------------------------------------------------
    # ROS EXECUTOR >>
    # --------------------------------------------------

    def start_topic_subscription(self):
        """
            Starts the ROS 2 executor and keeps the node active for callbacks.
            Calls rclpy.spin() so that subscriptions, timers, and other ROS callbacks can be
            processed continuously. 
        """

        try:
            rclpy.spin(self)

        except Exception:
            logger.exception("ROS2 executor stopped unexpectedly.")
            sys.exit(1)

    # --------------------------------------------------
    # SYSTEM STATUS >>
    # --------------------------------------------------

    def publish_status(self, ethernet_connected, beam_pro_connected,
                       tcp_established, fps_pipe):
        """
            Publishes the system status to the ros topic.
        """

        status = {
            "lidar": bool(ethernet_connected),
            "hotspot": bool(beam_pro_connected),
            "tcp": bool(tcp_established),
            "fps": float(fps_pipe),
        }

        message = String()
        message.data = orjson.dumps(status).decode("utf-8")
        self.status_publisher.publish(message)

    # --------------------------------------------------

    def system_status_callback(self):
        """
            Checks the system status  
                - lidar is connected?
                - raspi is with beam pro hotspot connected?
                - beam pro is connected with the raspi via tcp?
                - the frames per seconds of the running loop
        """

        
        lidar_connected, beam_pro_connected, tcp_established = self.system_status_manager.get_status()

        # beam_pro_connected has to be mocked in debugging, 
        # because working in development enviroment on vm no
        # wifi card available therefore command fails
        self.publish_status(lidar_connected, 
                            True if self.DEBUG_MODE else beam_pro_connected, 
                            tcp_established, 
                            self.fps_counter.fps_pipe())

        # Tell Unity which link is actually active.
        self.publish_current_link_mode()

    # --------------------------------------------------
    # RUN MODE >>
    # --------------------------------------------------

    def run_mode_callback(self, msg: String):
        """
            Receives the current run mode that the user choose in the unity application.
        """

        mode = msg.data.strip()
        self.selected_run_mode = mode

    # --------------------------------------------------

    def get_selected_run_mode(self):
        """
            Returns the current selected run mode.
        """

        return self.selected_run_mode

    # --------------------------------------------------
    # RUN RASPI COMMUNICATION >>
    # --------------------------------------------------

    def publish_raspi_ready(self):
        """
            After raspi reboots, this callback sends the unity application
            the signal that it has to change to the start panel.
        """

        message = String()
        message.data = f"RASPI_READY:{self.boot_id}"
        self.run_system_publisher.publish(message)

    # --------------------------------------------------

    def run_system_callback(self, msg: String):
        """
            Handles incoming commands received on the /run_system topic.
            If a START_REQUEST command is received, a separate background thread is started
            to restart the Livox and FastLIO system without blocking the ROS callback execution.
        """

        command = msg.data.strip()

        if command == "START_REQUEST":

            livox_fast_lio_restart_thread = threading.Thread(
                target=self.system_manager.restart_fast_lio_system,
                daemon=True,
                name="livox_fast_lio_restart_thread",
            )

            livox_fast_lio_restart_thread.start()

    # --------------------------------------------------

    def publish_run_system_state(self, state: str):
        """
            Publishes the current system state on the /run_system topic.
            Used for sending FASTLIO_READY to the Unity application for 
            starting the ROS-Unity alignment onUnity Side.
        """

        message = String()
        message.data = str(state)

        self.run_system_publisher.publish(message)
        logger.info("Published /run_system state: %s", state)


    # --------------------------------------------------
    # IMU CALLBACK >>
    # --------------------------------------------------

    def imu_callback(self, msg: Imu):
        """
            Processes a received ROS IMU message.

            Extracts linear acceleration, angular velocity, and the ROS timestamp
            from the message and forwards the measurement to the state manager.
        """

        acceleration = [
            msg.linear_acceleration.x,
            msg.linear_acceleration.y,
            msg.linear_acceleration.z,
        ]

        angular_velocity = [
            msg.angular_velocity.x,
            msg.angular_velocity.y,
            msg.angular_velocity.z,
        ]

        timestamp = {
            "sec": msg.header.stamp.sec,
            "nanosec": msg.header.stamp.nanosec,
        }

        self.state_manager.set_imu_measurement(acceleration,angular_velocity, timestamp)


    # --------------------------------------------------
    # POINTCLOUD CALLBACK >>
    # --------------------------------------------------

    def extract_xyz_from_pointcloud2(self, msg: PointCloud2):
        """
            Extracts valid XYZ coordinates from a PointCloud2 message.
            The PointCloud2 field layout is determined once and cached as a NumPy dtype.
            Invalid points containing NaN or infinite coordinate values are removed.
        """

        num_points = msg.width * msg.height
        

        if num_points <= 0:
            return np.empty(
                (0, 3),
                dtype=np.float32,
            )

        if self.pointcloud_dtype is None:

            x_offset = -1
            y_offset = -1
            z_offset = -1

            for field in msg.fields:

                if field.name == "x":
                    x_offset = field.offset

                elif field.name == "y":
                    y_offset = field.offset

                elif field.name == "z":
                    z_offset = field.offset

            if (
                x_offset < 0
                or y_offset < 0
                or z_offset < 0
            ):
                logger.warning(
                    "PointCloud2 message has no x/y/z fields."
                )

                return np.empty(
                    (0, 3),
                    dtype=np.float32,
                )

            self.pointcloud_dtype = np.dtype(
                {
                    "names": [
                        "x",
                        "y",
                        "z",
                    ],
                    "formats": [
                        np.float32,
                        np.float32,
                        np.float32,
                    ],
                    "offsets": [
                        x_offset,
                        y_offset,
                        z_offset,
                    ],
                    "itemsize": msg.point_step,
                }
            )

        structured = np.frombuffer(
            msg.data,
            dtype=self.pointcloud_dtype,
            count=num_points,
        )

        valid_mask = (
            np.isfinite(structured["x"])
            & np.isfinite(structured["y"])
            & np.isfinite(structured["z"])
        )

        valid_count = int(
            valid_mask.sum()
        )

        points = np.empty(
            (valid_count, 3),
            dtype=np.float32,
        )

        points[:, 0] = (
            structured["x"][valid_mask]
        )

        points[:, 1] = (
            structured["y"][valid_mask]
        )

        points[:, 2] = (
            structured["z"][valid_mask]
        )

        return points

    # --------------------------------------------------

    def cloud_registered_callback(self, msg: PointCloud2):
        """
            Processes incoming registered point cloud messages.
            Extracts valid XYZ coordinates and forwards the point cloud together
            with its ROS timestamp to the state manager.
        """

        # e2e start
        if self.LOGGING_E2E:
            with self.e2e_mutex:
                frame_id = self.e2e_frame_counter
                self.e2e_frame_counter += 1
                self.e2e_start_times[frame_id] = time.perf_counter()
        else:
            frame_id = None

        # --------------------------------------------------

        points = self.extract_xyz_from_pointcloud2(msg)
        
        if len(points) == 0:
            return

        timestamp = {
            "sec": msg.header.stamp.sec,
            "nanosec": msg.header.stamp.nanosec,
        }

        self.state_manager.set_pointcloud(points, timestamp, frame_id)

    # --------------------------------------------------

    def publish_ground_pointcloud(self, points: np.ndarray, frame_id: str):
        """
            Publishes the ground segmented pointcloud. Only used in rviz visualization.
            Therefore, this publisher is off when running DEBUG = FALSE.
        """

        if (points is None or len(points) == 0):
            return

        points_xyz = points[:, :3]

        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = frame_id

        fields = [
            PointField(
                name="x",
                offset=0,
                datatype=PointField.FLOAT32,
                count=1,
            ),
            PointField(
                name="y",
                offset=4,
                datatype=PointField.FLOAT32,
                count=1,
            ),
            PointField(
                name="z",
                offset=8,
                datatype=PointField.FLOAT32,
                count=1,
            ),
        ]

        message = point_cloud2.create_cloud(header, fields, points_xyz)

        self.ground_cloud_publisher.publish(message)


    # --------------------------------------------------
    # ODOMETRY CALLBACK >>
    # --------------------------------------------------

    def odometry_callback(self, msg: Odometry):
        """
            Processes a received ROS odometry message.

            Extracts the current position, orientation, and ROS timestamp from the
            message, stores the measurement in the state manager, and triggers the
            gravity-aligned odometry processing.
        """

        pose = [
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            msg.pose.pose.position.z,
        ]

        orientation = [
            msg.pose.pose.orientation.x,
            msg.pose.pose.orientation.y,
            msg.pose.pose.orientation.z,
            msg.pose.pose.orientation.w,
        ]

        timestamp = {
            "sec": msg.header.stamp.sec,
            "nanosec": msg.header.stamp.nanosec,
        }

        self.state_manager.set_current_odom(pose, orientation, timestamp)

        if self.DEBUG_MODE:
            self.publish_sensing_range_markers(msg)

        self.gravity_odometry_callback()
    

    # --------------------------------------------------

    def gravity_odometry_callback(self):
        """
            Processes the latest odometry measurement in the gravity-aligned frame.
            The current pose is transformed into the gravity-aligned coordinate system.

            Without pose extrapolation, the transformed pose is sent directly to Unity.

            With extrapolation enabled, the measurement is added to the pose extrapolator
            and later transmitted by the dedicated odometry sender thread.
        """

        if (
            not self.system_manager.has_fast_lio_started()
            or not self.gravity_alignment_manager.getInitStatus()
        ):
            return

        # get odom
        current_odom = self.state_manager.get_current_odom()

        # transform odom
        pose = current_odom["pose"]
        orientation = current_odom["orientation"]
        pose_gravity, orientation_gravity = self.transformation.transform_pose_camera_init_to_gravity_world(pose, orientation, self.gravity_alignment_manager.get_rotation())

        timestamp = current_odom["timestamp"]
        ros_seconds = float(timestamp["sec"]) + float(timestamp["nanosec"]) * 1e-9

        # without extrapolation
        if not self.EXTRAPOLATE_POSE:
            self.send_odometry_packet(pose_gravity, orientation_gravity, ros_seconds)
            self.fps_counter.tick_receiving_odom()
            return

        # with extrapolation
        self.pose_extrapolator.add_odometry(ros_seconds, pose_gravity, orientation_gravity) # save last odometries
        self.system_manager.set_odometry_time(ros_seconds)
        self.fps_counter.tick_receiving_odom()


    # --------------------------------------------------

    def send_odometry_packet(self, pose, orientation, timestamp_seconds):
        """
            Sends an odometry measurement to the Unity client via UDP.
        """

        beam_pro_ip = None

        if self.DEBUG_MODE:
            beam_pro_ip = BEAM_PRO_IP_DEBUG
        else:
            beam_pro_ip = self.udp_discovery_manager.get_beam_pro_ip()

        if beam_pro_ip is None:
            return

        try:

            packet = struct.pack(
                "<7fd",
                float(pose[0]),
                float(pose[1]),
                float(pose[2]),
                float(orientation[0]),
                float(orientation[1]),
                float(orientation[2]),
                float(orientation[3]),
                float(timestamp_seconds),
            )

            self.odometry_udp_socket.sendto(packet,(beam_pro_ip, ODOMETRY_UDP_PORT))

        except OSError as exception:

            logger.warning("Failed to send odometry via UDP: %s", exception)


    # --------------------------------------------------
    # FLOW VISUALIZATION PUBLISH
    # --------------------------------------------------

    def publish_grid(self, leaves: LeafNode, frame_id):
        """
            Sends the terrain grid and downhill flow directions to the Unity client 
            in the ros gravity-aligned world frame.

            Converts the generated terrain cells into a compact JSON payload containing
            cell positions and normalized downhill directions, then transmits the data
            to the Beam Pro via UDP.
        """

        if leaves is None or len(leaves) == 0:
            return

        cells_payload = []

        # create grid
        for leaf in leaves:
            if leaf is None:
                continue

            # get values
            gradient_x = float(leaf.gradient_x)
            gradient_y = float(leaf.gradient_y)

            if not np.isfinite(gradient_x):
                gradient_x = 0.0

            if not np.isfinite(gradient_y):
                gradient_y = 0.0

            # calculate normalized direction
            horizontal_length = float(np.hypot(gradient_x, gradient_y))

            if horizontal_length <= 1e-6:
                direction = np.zeros(3, dtype=np.float32)
            else:
                downhill_x = -gradient_x / horizontal_length
                downhill_y = -gradient_y / horizontal_length
                downhill_z = gradient_x * downhill_x + gradient_y * downhill_y
                direction = np.array([downhill_x, downhill_y, downhill_z], dtype=np.float32)
                direction_length = float(np.linalg.norm(direction))

                if direction_length > 1e-6:
                    direction /= direction_length
                else:
                    direction[:] = 0.0

            # create dict
            cells_payload.append(
                {
                    "id": str(leaf.cell_id),
                    "x_pose": float(leaf.center_x),
                    "y_pose": float(leaf.center_y),
                    "z_pose": float(leaf.center_z),

                    "direction_x": float(direction[0]),
                    "direction_y": float(direction[1]),
                    "direction_z": float(direction[2]),
                }
            )

        payload = {
            "frame_id": frame_id,
            "cells": cells_payload
            }
        data = orjson.dumps(payload)


        # find ip address beam pro
        beam_pro_ip = None

        if self.DEBUG_MODE:
            beam_pro_ip = BEAM_PRO_IP_DEBUG
        else:
            beam_pro_ip = self.udp_discovery_manager.get_beam_pro_ip()

        if beam_pro_ip is None:
            return
    
        # send grid vis
        try:
            self.flow_udp_socket.sendto(data, (beam_pro_ip, FLOW_UDP_PORT))

        except OSError:
            logger.exception("Failed to send flow visualization via UDP.")



    # --------------------------------------------------
    # TRAJECTORY VISUALIZATION PUBLISH
    # --------------------------------------------------

    def publish_path(self, candidates, frame_id):
        """
            Sends all valid path candidates to Unity in the ros gravity-aligned world frame.

            Each candidate contains its path points together with flags indicating
            whether it is currently the best or active path. Invalid candidates and
            paths with insufficient points are ignored before the resulting data is
            serialized and transmitted via UDP.

            candidate looks like this:

            candidate = {
                "index": candidate_index,
                "goal_leaf": goal_leaf,
                "goal_position": candidate_position,
                "path_leaves": path_leaves,

                "total_cost": float(metric_score),
                "score": float(metric_score),
                "path_cost": float(path_cost),

                "cost_parts": debug_cost_parts,
                "metrics": metrics,

                "is_best": False,
                "is_active": False,
                "active_distance_to_path": float("inf"),
                "valid": True,
                "reason": "ok",
                "angle_deg": float(np.degrees(angle_rad)),
                "goal_drop": float(goal_drop),
                "goal_snap_distance": float(goal_snap_distance),
                "total_downhill_drop": float(total_downhill_drop),
                "total_uphill_climb": float(total_uphill_climb),
            }
        """

        if not candidates:
            return

        candidates_payload = []

        # create candidates
        for candidate in candidates:

            if not candidate["valid"]:
                continue

            path_leaves = candidate["path_leaves"]

            if (
                path_leaves is None
                or len(path_leaves) < 2
            ):
                continue

            path_payload = []

            # create path per candidate 
            for leaf in path_leaves:

                if leaf is None:
                    continue

                path_payload.append(
                    {
                        "index": int(leaf.index),
                        "x_pose": float(leaf.center_x),
                        "y_pose": float(leaf.center_y),
                        "z_pose": float(leaf.center_z),
                    }
                )

            if len(path_payload) < 2:
                continue

            candidates_payload.append(
                {
                    "is_best": bool(candidate["is_best"]),
                    "is_active": bool(candidate["is_active"]),
                    "path": path_payload,
                }
            )

        if len(candidates_payload) == 0:
            return

        payload = {
            "frame_id": frame_id,
            "timestamp_ms": (time.time_ns() // 1_000_000),
            "candidates": candidates_payload,
        }

        data = orjson.dumps(payload)

        
        # find ip address beam pro
        beam_pro_ip = None

        if self.DEBUG_MODE:
            beam_pro_ip = BEAM_PRO_IP_DEBUG
        else:
            beam_pro_ip = self.udp_discovery_manager.get_beam_pro_ip()

        if beam_pro_ip is None:
            return

        # send path vis
        try:
            self.trajectory_udp_socket.sendto(data, (beam_pro_ip, TRAJECTORY_UDP_PORT))

        except OSError:
            logger.exception("Failed to send trajectory debug visualization via UDP.")


    # --------------------------------------------------

    def publish_sensing_range_markers(self, odom_msg: Odometry):
        """
        Publishes gravity-aligned sensing-range circles around the
        current position.

        The circles are created in gravity_world so that they are
        always horizontal with respect to gravity. Before publishing
        to RViz, they are transformed back into camera_init.
        """

        # Gravity alignment not available yet
        if not self.gravity_alignment_manager.getInitStatus():
            return

        marker_array = MarkerArray()

        # --------------------------------------------------
        # 1. GET GRAVITY ALIGNMENT
        # --------------------------------------------------

        rotation_camera_init_to_gravity = (
            self.gravity_alignment_manager.get_rotation()
        )

        # Current position in FastLIO camera_init
        center_camera_init = np.array(
            [
                odom_msg.pose.pose.position.x,
                odom_msg.pose.pose.position.y,
                odom_msg.pose.pose.position.z,
            ],
            dtype=np.float32,
        )

        # --------------------------------------------------
        # 2. TRANSFORM CENTER: camera_init -> gravity_world
        # --------------------------------------------------

        center_gravity = (
            self.transformation.transform_points_camera_init_to_gravity_world(
                center_camera_init.reshape(1, 3),
                rotation_camera_init_to_gravity,
            )[0]
        )

        # radius, marker id, R, G, B
        circles = [
            (10.0, 0, 0.0, 1.0, 0.0),   # green
            (15.0, 1, 0.0, 1.0, 1.0),   # cyan
            (20.0, 2, 0.0, 0.0, 1.0),   # blue
            (25.0, 3, 1.0, 0.5, 0.0),   # orange
            (30.0, 4, 1.0, 0.0, 0.0),   # red
        ]

        num_points = 150

        # --------------------------------------------------
        # 3. CREATE CIRCLES IN GRAVITY WORLD
        # --------------------------------------------------

        for radius, marker_id, r, g, b in circles:

            angles = np.linspace(
                0.0,
                2.0 * np.pi,
                num_points + 1,
                dtype=np.float32,
            )

            # Important:
            # z is CONSTANT in gravity_world.
            # Therefore the circle is always horizontal to gravity.
            points_gravity = np.empty(
                (num_points + 1, 3),
                dtype=np.float32,
            )

            points_gravity[:, 0] = (
                center_gravity[0]
                + radius * np.cos(angles)
            )

            points_gravity[:, 1] = (
                center_gravity[1]
                + radius * np.sin(angles)
            )

            points_gravity[:, 2] = center_gravity[2]

            # --------------------------------------------------
            # 4. TRANSFORM BACK:
            #    gravity_world -> camera_init
            # --------------------------------------------------

            points_camera_init = (
                self.transformation.transform_points_gravity_world_to_camera_init(
                    points_gravity,
                    rotation_camera_init_to_gravity,
                )
            )

            # --------------------------------------------------
            # 5. CIRCLE MARKER
            # --------------------------------------------------

            circle_marker = Marker()

            circle_marker.header.frame_id = "camera_init"
            circle_marker.header.stamp = self.get_clock().now().to_msg()

            circle_marker.ns = "sensing_range_circles"
            circle_marker.id = marker_id

            circle_marker.type = Marker.LINE_STRIP
            circle_marker.action = Marker.ADD

            # Points are already transformed.
            # DO NOT apply another rotation here.
            circle_marker.pose.orientation.x = 0.0
            circle_marker.pose.orientation.y = 0.0
            circle_marker.pose.orientation.z = 0.0
            circle_marker.pose.orientation.w = 1.0

            circle_marker.scale.x = 0.12

            circle_marker.color.r = r
            circle_marker.color.g = g
            circle_marker.color.b = b
            circle_marker.color.a = 1.0

            for xyz in points_camera_init:

                point = Point()

                point.x = float(xyz[0])
                point.y = float(xyz[1])
                point.z = float(xyz[2])

                circle_marker.points.append(point)

            marker_array.markers.append(circle_marker)

            # --------------------------------------------------
            # 6. LABEL POSITION IN GRAVITY WORLD
            # --------------------------------------------------

            label_gravity = np.array(
                [
                    [
                        center_gravity[0] + radius,
                        center_gravity[1],
                        center_gravity[2] + 0.5,
                    ]
                ],
                dtype=np.float32,
            )

            # Same transformation as circle
            label_camera_init = (
                self.transformation.transform_points_gravity_world_to_camera_init(
                    label_gravity,
                    rotation_camera_init_to_gravity,
                )[0]
            )

            # --------------------------------------------------
            # 7. TEXT MARKER
            # --------------------------------------------------

            text_marker = Marker()

            text_marker.header.frame_id = "camera_init"
            text_marker.header.stamp = self.get_clock().now().to_msg()

            text_marker.ns = "sensing_range_labels"
            text_marker.id = marker_id

            text_marker.type = Marker.TEXT_VIEW_FACING
            text_marker.action = Marker.ADD

            text_marker.pose.position.x = float(label_camera_init[0])
            text_marker.pose.position.y = float(label_camera_init[1])
            text_marker.pose.position.z = float(label_camera_init[2])

            text_marker.pose.orientation.w = 1.0

            text_marker.scale.z = 2.0

            text_marker.color.r = r
            text_marker.color.g = g
            text_marker.color.b = b
            text_marker.color.a = 1.0

            text_marker.text = f"{int(radius)} m"

            marker_array.markers.append(text_marker)

        # --------------------------------------------------
        # 8. PUBLISH
        # --------------------------------------------------

        self.sensing_range_publisher.publish(marker_array)

    # --------------------------------------------------

    def visualization_ack_callback(self, msg: String):

        try:
            frame_id = int(msg.data)
        except ValueError:
            return

        t_end = time.perf_counter()

        with self.e2e_mutex:
            t_start = self.e2e_start_times.pop(frame_id, None)

        if t_start is None:
            return

        latency_ms = (t_end - t_start) * 1000.0

        logger.info("E2E frame %d: %.2f ms", frame_id,latency_ms)


    # --------------------------------------------------

    def link_mode_callback(self, msg: String):
        """
            Receives the current link mode: hotspot, ethernet
            in order to work: beam pro needs to be connected via
            ethernet and hotspot needs to be turned on

            Current connection: Ethernet

            Protocol:
            1. User presses HOTSPOT.
            2. Toggle/button is disabled.
            3. Unity sends /link_mode = HOTSPOT using the existing Ethernet TCP connection.
            4. Raspberry Pi internally switches to HOTSPOT.
            5. Raspberry Pi searches for the Beam Pro via wlan0.
            6. Raspberry Pi sends UDP discovery messages over the new connection.

            7a. Unity receives a discovery message from a new Raspberry Pi IP within, for example, 3 seconds:
            - Switch successful
            - Disconnect the old TCP connection
            - Connect to the new IP
            - Enable the toggle/button again

            7b. No discovery message is received within 3 seconds:
            - Switch failed
            - Do not disconnect the old TCP connection
            - Send /link_mode = ETHERNET back to the Raspberry Pi
            - Raspberry Pi switches back to Ethernet
            - Reset the toggle to ETHERNET
        """

        mode = msg.data.strip().upper()

        self.system_manager.set_connection_mode(mode)

    # --------------------------------------------------

    def publish_current_link_mode(self):
        """
            Publishes the currently active Beam Pro connection mode
            so that Unity can synchronize its link mode UI.
        """

        mode = self.udp_discovery_manager.get_connection_mode()

        if mode not in ("ETHERNET", "HOTSPOT"):
            return

        message = String()
        message.data = mode

        self.current_link_mode_publisher.publish(message)