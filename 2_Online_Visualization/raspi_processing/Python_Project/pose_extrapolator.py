# --------------------------------------------------
# IMPORTS
# --------------------------------------------------

import threading
import numpy as np
from transformation import Transformation
from scipy.spatial.transform import Rotation

# --------------------------------------------------
# POSE EXTRAPOLATOR
# --------------------------------------------------

class Pose_Extrapolator:
    """
        Extrapolates FastLIO odometry to provide pose estimates at a higher frequency.

        FastLIO provides odometry at approximately 10 Hz, which can cause visible
        jitter in the visualization. This extrapolator predicts intermediate poses
        using the estimated linear and angular velocities, resulting in smoother
        visualizations through a higher odometry update rate.

        The variable ODOMETRY_SEND_HZ in system_manager controls the odometry prediction frequency.
    """

    def __init__(self, transformation: Transformation):
        """ 
            Initializes the pose extrapolator, 
            stores the required transformation component, 
            and initializes the odometry and velocity state.
        """

        # --------------------------------------------------
        # APPLICATION COMPONENTS
        # --------------------------------------------------
        self.transformation = transformation


        # thread safety
        self.lock = threading.Lock()

        # fastlio odometry
        self.last_timestamp = None
        self.last_pose = None
        self.last_orientation = None
        
        # estimated linear velocity [m/s]
        self.linear_velocity = np.zeros(3, dtype=np.float64)
        
        # estimated angular velocity [rad/s]
        self.angular_velocity = np.zeros(3, dtype=np.float64)
        

    # --------------------------------------------------

    def add_odometry(self, timestamp, pose, orientation):
        """
            Updates the extrapolator with a new FastLIO odometry measurement.
            The linear and angular velocities are estimated from the current and previous odometry poses.
        """

        orientation = Rotation.from_quat(orientation).as_quat()

        with self.lock:


            if (
                self.last_timestamp is not None
                and self.last_pose is not None
                and self.last_orientation is not None
            ):

                dt = timestamp - self.last_timestamp
                

                if 0.001 < dt < 1.0:

                    # calculate linear velocity 
                    # dv = ds / dt
                    self.linear_velocity = (pose - self.last_pose) / dt

                    # calculate angular velocity
                    # dω = dθ / dt
                    previous_rotation = Rotation.from_quat(self.last_orientation)
                    current_rotation = Rotation.from_quat(orientation)
                    relative_rotation = current_rotation * previous_rotation.inv()
                    rotation_vector = relative_rotation.as_rotvec()

                    self.angular_velocity = rotation_vector / dt

   
            # save latest odometry
            self.last_timestamp = timestamp
            self.last_pose = pose.copy()
            self.last_orientation = orientation.copy()
            

    # --------------------------------------------------

    def predict(self, timestamp):
        """
            Predicts the pose and orientation for the given timestamp using the 
            latest FastLIO odometry and the estimated linear and angular velocities.
        """

        timestamp = float(timestamp)

        with self.lock:

            if (
                self.last_timestamp is None
                or self.last_pose is None
                or self.last_orientation is None
            ):
                return None, None

            dt = timestamp - self.last_timestamp
            

            if dt < 0.0:
                dt = 0.0

            # position integration
            # p_t5 = p_t4 + dv * (t5-t4)
            predicted_pose = self.last_pose + self.linear_velocity * dt
            
            # rotation integration
            # θ_t5 = θ_t4 * (ω * (t5-t4))
            current_rotation = Rotation.from_quat(self.last_orientation)
            delta_rotation = Rotation.from_rotvec(self.angular_velocity * dt)
            predicted_rotation = delta_rotation * current_rotation

            predicted_orientation = predicted_rotation.as_quat()
            

            return predicted_pose.tolist(), predicted_orientation.tolist()
            

    # --------------------------------------------------
    # RESET
    # --------------------------------------------------

    def reset(self):
        """
            Resets the extrapolator state by clearing the latest FastLIO 
            odometry and setting the estimated linear and angular velocities to zero.
        """

        with self.lock:

            # fastlio odometry
            self.last_timestamp = None
            self.last_pose = None
            self.last_orientation = None

            # estimated linear velocity [m/s]
            self.linear_velocity = np.zeros(3, dtype=np.float64)

            # estimated angular velocity [rad/s]
            self.angular_velocity = np.zeros(3, dtype=np.float64)

