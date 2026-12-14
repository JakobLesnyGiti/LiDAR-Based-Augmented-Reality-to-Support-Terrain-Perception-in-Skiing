"""
    This transformation class is responsible for transforming point clouds between the init world
    coordinate system, a gravity-aligned AR glasses coordinate system, and a full head-aligned
    AR glasses coordinate system.

    Two transformation modes are supported:

        1. Gravity-aligned AR glasses frame:
            - Uses only the current position and yaw angle.
            - Ignores pitch and roll.
            - Keeps the output frame aligned with gravity.
            - Used for ground segmentation
        
        2. Head-aligned AR glasses frame:
            - Uses the full orientation quaternion.
            - Considers yaw, pitch, and roll.
            - Used for AR visualization where the point cloud should follow the actual head orientation.
"""
# --------------------------------------------------
# IMPORTS
# --------------------------------------------------

import logging
import numpy as np
from scipy.spatial.transform import Rotation as R

# --------------------------------------------------
# SETUP
# --------------------------------------------------

logger = logging.getLogger(__name__)

# --------------------------------------------------
# CONFIG EXTRINSICS
# --------------------------------------------------

# Translation represents the position of the AR glasses origin
# expressed in the LiDAR coordinate frame:
#
# x = +0.10 m
# y =  0.00 m
# z = -0.20 m
# The rotational extrinsic is igonred because not necessary with gravity alignment.
T_static_lidar_arglasses = np.array(
    [
        [1.0, 0.0, 0.0,  0.10],
        [0.0, 1.0, 0.0,  0.00],
        [0.0, 0.0, 1.0, -0.20],
        [0.0, 0.0, 0.0,  1.00],
    ],
    dtype=np.float32
)

# --------------------------------------------------
# TRANSFORMATION
# --------------------------------------------------

class Transformation:
    """
        Provides coordinate transformations between the coordinate systems used in the processing pipeline.
        Forward and inverse transformations are provided where required by the processing pipeline.

        TARGET CHAIN: FASTLIO_INIT -> GRAVITY ALIGNED FASTLIO_INIT -> LIDAR -> AR GLASSES
    

        The class handles transformations between:

            1. FastLIO camera_init and gravity-aligned world:
                - Applies the gravity alignment rotation to positions, orientations, and point clouds.
                - Converts FastLIO output into the gravity-aligned world coordinate system used by the system.

            2. Gravity-aligned init world and gravity-aligned AR glasses:
                - !!!! Gravity-alignment if and only if points come from a Gravity-aligned coord (gravity alignment)!!!
                - Uses the current position and yaw angle.
                - Ignores pitch and roll.
                - Keeps the resulting AR glasses frame aligned with gravity.
                - Applies the static LiDAR-to-AR-glasses translation.
                - Primarily used for ground segmentation and path processing.

            3. Gravity-aligned init world and fully head-aligned AR glasses:
                - !!!! Gravity-alignment if and only if points come from a Gravity-aligned coord (gravity alignment)!!!
                - Uses the complete orientation quaternion.
                - Considers yaw, pitch, and roll.
                - Produces a coordinate frame that follows the actual head orientation.
                - Primarily intended for AR visualization (currently not in use).


    """

    # --------------------------------------------------
    # 1. FASTLIO INIT / CAMERA_INIT <-> GRAVITY INIT WORLD
    # --------------------------------------------------

    def transform_points_camera_init_to_gravity_world(self, points_camera_init, rotation_camera_init_to_gravity):
        """
            Rotates points from FastLIO camera_init into the
            gravity-aligned world coordinate system.
        """

        return points_camera_init @ rotation_camera_init_to_gravity.T
    

    # --------------------------------------------------

    def transform_points_gravity_world_to_camera_init(self, points_gravity_world, rotation_camera_init_to_gravity):
        """
            Rotates points from gravity-aligned world back into
            the FastLIO camera_init coordinate system.

            Reverse transformation of transform_points_camera_init_to_gravity_world().
        """

        return points_gravity_world @ rotation_camera_init_to_gravity


    # --------------------------------------------------

    def transform_pose_camera_init_to_gravity_world(self, pose_camera_init, orientation_camera_init, rotation_camera_init_to_gravity):
        """
            Rotates a position and orientation from FastLIO camera_init
            into the gravity-aligned world coordinate system.
        """

        # Rotate position into gravity-aligned world.
        pose_gravity_world = pose_camera_init @ rotation_camera_init_to_gravity.T
        

        # 1. quat -> rotations matrix
        rotation_body_to_camera_init = R.from_quat(orientation_camera_init).as_matrix()
        # 2. camera_init -> gravity world 
        rotation_body_to_gravity_world = rotation_camera_init_to_gravity @ rotation_body_to_camera_init # R1*R2
        # 3. rotations matrix -> quat
        orientation_gravity_world = R.from_matrix(rotation_body_to_gravity_world).as_quat().astype(np.float32)
        

        return pose_gravity_world, orientation_gravity_world,
        

    # -----------------------------------------------------------------------
    # 2. TRANSFORMATION INIT WORLD <-> GRAVITY ALIGNED AR GLASSES
    # -----------------------------------------------------------------------

    def transform_pointcloud_gravity_world_to_gravity_glasses(self, pose, orientation, points_world):
        """
            Transforms points from world frame into current gravity glasses frame.
            !!!! Gravity-alignment if and only if points come from a Gravity-aligned coord (gravity alignment)!!!
            If not, then need to be transformed beforehand with self.transform_points_camera_init_to_gravity_world()


            - Yaw is considered.
            - Roll and pitch are ignored, so the output frame stays aligned with gravity 
              if and only if before gravity aligned. Otherwise aligned like the coord before.
            - This assumes that the world/init coordinate system is already gravity-aligned.

            Input:
                pose: Current position [x, y, z] in world frame.
                orientation: Current orientation quaternion [x, y, z, w].
                points_world: Nx3 points in world frame.

            Output:
                Nx3 points in gravity aligned glasses frame.
        """
        
        # create rotation matrix that only considers yaw
        _, _, yaw = R.from_quat(orientation).as_euler("xyz", degrees=False)
        c = float(np.cos(yaw))
        s = float(np.sin(yaw))

        R_world_to_local_T = np.array([
            [ c, -s, 0.0],
            [ s,  c, 0.0],
            [0.0, 0.0, 1.0],
        ], dtype=np.float32)

        # firstly, make dynamic rigid transformation to lidar frame
        points_lidar_gravity = (points_world[:, :3] - pose[:3]) @ R_world_to_local_T
       
        # secondly, make static rigid transformation to glasses frame
        return points_lidar_gravity - T_static_lidar_arglasses[:3, 3]

    # ----------------------------------------------

    def transform_pointcloud_gravity_glasses_to_gravity_world(self, pose, orientation, points_arglasses):
        """
            Reverse transformation of transform_pointcloud_world_to_gravity_glasses_frame().
            Returns points in the init/world coordinate system.
        """

        # Inverse of points_arglasses = points_lidar + t_lidar_to_arglasses:
        points_lidar_gravity = points_arglasses[:, :3] + T_static_lidar_arglasses[:3, 3]

        # Create rotation matrix that only considers yaw
        _, _, yaw = R.from_quat(orientation).as_euler("xyz", degrees=False)
        c = float(np.cos(yaw))
        s = float(np.sin(yaw))

        # Inverse of make dynamic rigid transformation to lidar frame
        # rotations matrix around z-axis
        R_local_to_world = np.array([
            [ c, -s, 0.0],
            [ s,  c, 0.0],
            [0.0, 0.0, 1.0],
        ], dtype=np.float32)

        points_world = points_lidar_gravity @ R_local_to_world.T + pose[:3]

        return points_world
    
    # -----------------------------------------------------------------------
    # 3. TRANSFORMATION INIT WORLD <-> NOT GRAVITY (fully head-aligned) ALIGNED AR GLASSES
    # -----------------------------------------------------------------------

    def transform_pointcloud_world_to_head_arglasses_frame(self, pose, orientation, points_world):
        """
            Transforms points from init world frame into full head aligned frame.
            !!!! Gravity-alignment if and only if points come from a Gravity-aligned coord (gravity alignment)!!!
            If not, then need to be transformed beforehand with self.transform_points_camera_init_to_gravity_world()

            This uses full quaternion orientation: yaw, pitch, roll

            Input:
                pose: Current position [x, y, z] in world frame.
                orientation: Current orientation quaternion [x, y, z, w].
                points_world: Nx3 points in world frame.

            Output:
                Nx3 points in head aligned glasses frame.
        """
        
        # Create rotation matrix with full yaw, pitch and roll orientation.
        rotation_arglasses_to_world = R.from_quat(orientation).as_matrix().astype(np.float32)

        # Inverse dynamic rigid transformation: world -> AR glasses.
        translated = points_world[:, :3] - pose[:3]

        return translated @ rotation_arglasses_to_world

    # ----------------------------------------------

    def transform_pointcloud_head_arglasses_to_world_frame(self, pose, orientation, points_arglasses):
        """
            Reverse transformation of transform_pointcloud_world_to_head_arglasses_frame().
            Returns points in the init world coordinate system.

            - not needed right now but might be in the further development of the project
        """

        # create rotationsmatrix with full yaw pitch roll orientation
        rotation_arglasses_to_world = R.from_quat(orientation).as_matrix().astype(np.float32)

        # make rigid transformation
        points_world = points_arglasses[:, :3] @ rotation_arglasses_to_world.T
        points_world += pose[:3]

        return points_world
    
