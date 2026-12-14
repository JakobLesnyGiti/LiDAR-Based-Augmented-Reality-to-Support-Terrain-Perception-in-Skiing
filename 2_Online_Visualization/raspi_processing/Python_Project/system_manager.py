# --------------------------------------------------
# IMPORTS
# --------------------------------------------------

from __future__ import annotations

import logging
import os
import signal
import subprocess
import threading
import time
import uuid

from system_status_manager import System_Status_Manager

from fps_counter import FPS_Counter
from state_manager import State_Manager
from commmunication_middelware import Communication_Middelware
from pipeline_manager import Pipeline_Manager
from udp_discovery_manager import UDP_Discovery_Manager
from gravity_alignment import GravityAlignment
from transformation import Transformation
from pose_extrapolator import Pose_Extrapolator


# --------------------------------------------------
# SETUP
# --------------------------------------------------

logger = logging.getLogger(__name__)

# --------------------------------------------------
# CONFIG
# --------------------------------------------------

ODOMETRY_SEND_HZ = 100.0
EXTRAPOLATE_POSE = True


# --------------------------------------------------
# SYSTEM MANAGER
# --------------------------------------------------

class System_Manager:
    """
        Coordinates the main runtime components of the application.

        1. The System Manager initializes and controls the communication middleware,
        processing pipeline, sensor services, FastLIO, Livox driver, system status
        monitoring, UDP discovery, and optional high-frequency pose extrapolation.

        2. It is also responsible for starting permanent background threads and
        restarting the Livox/FastLIO system when a new session is requested.
    """

    def __init__(self, DEBUG_MODE: bool, LOGGING_PERFORMANCE_DATA: bool, LOGGING_E2E: bool):
        """
            Initializes all application components, runtime state, process handles,
            synchronization primitives, and odometry timing information.
        """

        self.DEBUG_MODE = DEBUG_MODE

        # --------------------------------------------------
        # APPLICATION COMPONENTS
        # --------------------------------------------------


        self.fps_counter = FPS_Counter()
        self.system_status_manager = System_Status_Manager()
        self.udp_discovery_manager = UDP_Discovery_Manager(self.system_status_manager)
        self.transformation = Transformation()
        self.gravity_alignment_manager = GravityAlignment()
        
        self.state_manager = State_Manager(self.fps_counter, self.DEBUG_MODE, LOGGING_E2E)
        self.pose_extrapolator = Pose_Extrapolator(self.transformation)


        self.communication_middelware = Communication_Middelware(self.transformation, 
                                                                 self.state_manager, 
                                                                 self.DEBUG_MODE, 
                                                                 LOGGING_E2E, 
                                                                 self.fps_counter, 
                                                                 self, 
                                                                 self.system_status_manager, 
                                                                 self.udp_discovery_manager, 
                                                                 self.gravity_alignment_manager,
                                                                 self.pose_extrapolator,
                                                                 EXTRAPOLATE_POSE)


        self.pipeline_Manager = Pipeline_Manager(self.state_manager, 
                                                 self.communication_middelware,
                                                 self.fps_counter, 
                                                 self.DEBUG_MODE, 
                                                 LOGGING_PERFORMANCE_DATA,
                                                 LOGGING_E2E,
                                                 self, 
                                                 self.gravity_alignment_manager, 
                                                 self.transformation)

        


        # permanent threads for processes - ros endpoint, processing pipeline
        self.permanent_threads = []

        # restartable ros processes
        self.livox_process = None
        self.fast_lio_process = None

        # restart flags and ids
        self.fast_lio_has_started = False
        self.fast_lio_session_id = None

        # odometry thread
        self.last_odom_ros_seconds = None
        self.last_odom_monotonic = None
        self.odometry_time_lock = threading.Lock()


        logger.info("System_Manager initialized.")


    # --------------------------------------------------
    # PERMANENT THREADS - Wake up Routine
    # --------------------------------------------------

    def create_threads(self):
        """
            Creates all permanent application threads.
            Returns: List containing all created threads.
        """
    

        ros_tcp_endpoint_thread = threading.Thread(
            target=self.communication_middelware.start_ros2_tcp_endpoint,
            daemon=True,
            name="ros_tcp_endpoint_thread",
        )

        ros_subscription_thread = threading.Thread(
            target=self.communication_middelware.start_topic_subscription,
            daemon=True,
            name="ros_subscription_thread",
        )

        processing_pipeline_thread = threading.Thread(
            target=self.pipeline_Manager.run_processing_pipeline,
            daemon=True,
            name="processing_pipeline_thread",
        )

        system_status_thread = threading.Thread(
            target=self.system_status_manager.run_system_status,
            daemon=True,
            name="system_status_thread",
        )

        udp_discovery_thread = threading.Thread(
            target=self.udp_discovery_manager.run_udp_discovery,
            daemon=True,
            name="udp_discovery_thread",
        )

        threads = [
                    ros_tcp_endpoint_thread,
                    ros_subscription_thread,
                    processing_pipeline_thread,
                    system_status_thread,
                    udp_discovery_thread,
                ]

        # if pose is extrapolated > 10Hz, otherwise 1:1 fastlio odometry 10Hz
        if EXTRAPOLATE_POSE:
            odometry_send_thread = threading.Thread(
                target=self.odometry_send_loop,
                daemon=True,
                name="odometry_udp_sender",
            )
            threads.append(odometry_send_thread)

        return threads


    # --------------------------------------------------

    def start_threads(self, threads):
        """
            Starts all provided threads and stores references to them.
        """

        # processes that have own class
        for thread in threads:

            thread.start()
            self.permanent_threads.append(thread)
            logger.info("Started thread: %s", thread.name)


    # --------------------------------------------------

    def start_wake_up_routine(self):
        """
            Starts the permanent background components of the system.
        """

        logger.info("==================================== START WAKE-UP ROUTINE ====================================")

        self.start_threads(self.create_threads())

    # --------------------------------------------------
    # ODOMETRY THREAD FOR POSE PREDICTION
    # --------------------------------------------------

    def set_odometry_time(self, ros_seconds):
        """
            Stores the ROS timestamp of the latest FastLIO odometry measurement
            together with the local monotonic receive time.
        """

        with self.odometry_time_lock:
            self.last_odom_ros_seconds = float(ros_seconds)
            self.last_odom_monotonic = time.monotonic()

    # --------------------------------------------------

    def odometry_send_loop(self):
        """
            Continuously predicts and sends extrapolated odometry at a fixed frequency.
        """
    
        interval = 1.0 / float(ODOMETRY_SEND_HZ)
        next_send_time = time.monotonic()
    
        while True:
    
                try:
                    now_monotonic = time.monotonic()
    
                    with self.odometry_time_lock:
    
                        last_ros_seconds = self.last_odom_ros_seconds
                        last_monotonic = self.last_odom_monotonic
                        
    
                    if (
                        last_ros_seconds is not None
                        and last_monotonic is not None
                    ):
    
                        elapsed_since_real_pose = now_monotonic - last_monotonic
                        

                        target_ros_seconds = last_ros_seconds + elapsed_since_real_pose
                        pose, orientation = self.pose_extrapolator.predict(target_ros_seconds)
    
                        if (pose is not None and orientation is not None):
                            self.communication_middelware.send_odometry_packet(pose, orientation, target_ros_seconds)
    
                except Exception:
                    logger.exception("Odometry sender loop error.")
    
                # ----------------------------------------------
                # Fixed 100 Hz
                # ----------------------------------------------
    
                next_send_time += interval
                sleep_time = next_send_time - time.monotonic()
                
    
                if sleep_time > 0.0:
                    time.sleep(sleep_time)
    
                else:
                    # Nicht versuchen, verlorene Pakete nachzuholen.
                    next_send_time = time.monotonic()


    # --------------------------------------------------
    # Fast LIO - RESTARTABLE PROCESS
    # --------------------------------------------------

    def start_fast_lio_process(self):
        """
            Starts FastLIO2 as an external ROS 2 process.
        """

        # In debug mode, the default launch configuration is used.
        # Otherwise RViz is disabled to reduce unnecessary resource usage.
        if self.DEBUG_MODE:
            command = (
                "source /opt/ros/jazzy/setup.bash && "
                "source ~/ws_livox/install/setup.bash && "
                "source ~/fastlio_ws/install/setup.bash && "
                "ros2 launch fast_lio mapping.launch.py"
            )

        else:
            command = (
                "source /opt/ros/jazzy/setup.bash && "
                "source ~/ws_livox/install/setup.bash && "
                "source ~/fastlio_ws/install/setup.bash && "
                "ros2 launch fast_lio mapping.launch.py "
                "rviz:=false"
            )

        logger.info("Starting FastLIO2. DEBUG_MODE=%s", self.DEBUG_MODE)

        return subprocess.Popen(
            [
                "bash",
                "-lc",
                command,
            ],
            start_new_session=True,
        )

    # --------------------------------------------------

    def has_fast_lio_started(self):
        """
            This method returns if fastlio was already started.
        """
        return self.fast_lio_has_started

    
    # --------------------------------------------------
    # Livox Lidar - RESTARTABLE PROCESS
    # --------------------------------------------------

    def start_livox_process(self):
        """
            Starts the Livox ROS 2 driver as an external subprocess.
        """

        command = (
            "source /opt/ros/jazzy/setup.bash && "
            "source ~/ws_livox/install/setup.bash && "
            "ros2 launch livox_ros_driver2 "
            "msg_MID360_launch.py"
        )

        logger.info("Starting Livox Driver.")

        return subprocess.Popen(
            [
                "bash",
                "-lc",
                command,
            ],
            start_new_session=True,
        )


    # --------------------------------------------------
    # FastLio RESTART
    # --------------------------------------------------

    def wait_for_new_odometry(self, generation_before_start):
        """
            Waits until a new FastLIO odometry measurement is received.
        """

        max_timeout = 20
        start_time = time.monotonic()

        while time.monotonic() - start_time < max_timeout:

            if (self.state_manager.get_odometry_generation() > generation_before_start):
                return True

            time.sleep(0.05)

        return False

    # --------------------------------------------------

    def stop_process(self, process, process_name):
        """
            Stops an external process by sending SIGINT to its complete process group.
        """

        # in the beginning processes are none, return otherwise error
        if process is None:
            return

        logger.info("Stopping %s. PID=%s", process_name, process.pid)

        # stop with SIGINT
        try:
            process_group_id = os.getpgid(process.pid)
            os.killpg(process_group_id,signal.SIGINT)
            process.wait(timeout=5)

            logger.info("%s stopped after SIGINT.", process_name)
            

        except Exception:
            logger.exception("SIGINT failed for %s.", process_name)


    # --------------------------------------------------

    def stop_fast_lio_system(self):
        """
            Stops the Livox and FastLio System completely.
        """

        logger.info("Stopping Livox/FastLIO system.")
        self.fast_lio_has_started = False

        # stop fastlio process
        self.stop_process(self.fast_lio_process, "FastLIO2/RViz")
        self.fast_lio_process = None
        self.fast_lio_has_started = False

        # stop livox process
        self.stop_process(self.livox_process, "Livox Driver")
        self.livox_process = None

        logger.info("Livox/FastLIO system stopped.")

    # --------------------------------------------------

    def restart_fast_lio_system(self):
        """
            If Unity sends START_REQUEST, raspi will restart fastlio and livox.
            Raspi sends FASTLIO_READY:session_id to the Unity application. 
        """

        session_id = str(uuid.uuid4())
        self.fast_lio_session_id = session_id

        try:

            logger.info("Starting new FastLIO session: %s", session_id)

            # stop old session and wait for delayed messages
            self.stop_fast_lio_system()
            time.sleep(2.0)

            # remove data from old buffer
            self.state_manager.reset_sensor_state()
            self.pipeline_Manager.reset_processing_state()

            self.communication_middelware.pose_extrapolator.reset()
            self.reset_odometry_time()

            # restart livox and wait until started
            self.livox_process = self.start_livox_process()

            # restart fastlio and wait until started
            self.fast_lio_process = self.start_fast_lio_process()

            # wait for odometry
            if not self.wait_for_new_odometry(self.state_manager.get_odometry_generation()):
                raise RuntimeError("FastLIO produced no fresh odometry.")

            # everything started
            self.fast_lio_has_started = True
            self.communication_middelware.publish_run_system_state(f"FASTLIO_READY:{session_id}")
            logger.info("FastLIO session ready: %s", session_id)

        except Exception:
            logger.exception("FastLIO restart failed. Session=%s", session_id)

            self.fast_lio_has_started = False
            #self.restart_fast_lio_system()


    # --------------------------------------------------

    def reset_odometry_time(self):
        """
            Resets the odometry times in this class.
        """

        with self.odometry_time_lock:
            self.last_odom_ros_seconds = None
            self.last_odom_monotonic = None

    # --------------------------------------------------

    def set_connection_mode(self, mode: str):

        mode = mode.strip().upper()

        self.system_status_manager.set_connection_mode(mode)
        self.udp_discovery_manager.set_connection_mode(mode)

        logger.info("Connection mode changed to %s", mode)