import numpy as np
from scipy.spatial.transform import Rotation


R_LC = np.array([
    [0.0, 0.0, 1.0],
    [-1.0, 0.0, 0.0],
    [0.0, -1.0, 0.0],
], dtype=np.float32)

t_LC = np.array([-0.060153, 0.057200, 0.00], dtype=np.float32)


class Transform:
    def __init__(self):
        self.R_LC = R_LC
        self.t_LC = t_LC

    def quat_xyzw_to_rotmat(self, q: np.ndarray) -> np.ndarray:
        return Rotation.from_quat(q.astype(np.float64)).as_matrix().astype(np.float32)

    def quat_xyzw_to_yaw_rad(self, q: np.ndarray) -> float:
        rot = Rotation.from_quat(q.astype(np.float64))
        return float(rot.as_euler("zyx", degrees=False)[0])

    def quat_xyzw_to_yaw_rotmat(self, q: np.ndarray) -> np.ndarray:
        yaw = self.quat_xyzw_to_yaw_rad(q)
        cy = np.cos(yaw).astype(np.float32)
        sy = np.sin(yaw).astype(np.float32)

        return np.array([
            [cy, -sy, 0.0],
            [sy,  cy, 0.0],
            [0.0, 0.0, 1.0],
        ], dtype=np.float32)

    def world_to_local_yaw_aligned(
        self,
        points_world: np.ndarray,
        position_xyz: np.ndarray,
        orientation_xyzw: np.ndarray,
    ) -> np.ndarray:
        """
        world -> local yaw gravity aligned
        yaw is used, pitch/roll ignored
        """
        if len(points_world) == 0:
            return np.empty((0, 3), dtype=np.float32)

        t = position_xyz.astype(np.float32)
        R = self.quat_xyzw_to_yaw_rotmat(orientation_xyzw)
        return ((points_world - t) @ R).astype(np.float32)

    def local_yaw_aligned_to_world(
        self,
        points_local_yaw: np.ndarray,
        position_xyz: np.ndarray,
        orientation_xyzw: np.ndarray,
    ) -> np.ndarray:
        """
        local yaw gravity aligned -> world
        """
        if len(points_local_yaw) == 0:
            return np.empty((0, 3), dtype=np.float32)

        t = position_xyz.astype(np.float32)
        R = self.quat_xyzw_to_yaw_rotmat(orientation_xyzw)
        return (points_local_yaw @ R.T + t).astype(np.float32)

    def world_to_lidar(
        self,
        points_world: np.ndarray,
        lidar_position_world: np.ndarray,
        lidar_orientation_world_xyzw: np.ndarray,
    ) -> np.ndarray:
        if len(points_world) == 0:
            return np.empty((0, 3), dtype=np.float32)

        t = lidar_position_world.astype(np.float32)
        R = self.quat_xyzw_to_rotmat(lidar_orientation_world_xyzw)
        return ((points_world - t) @ R).astype(np.float32)

    def lidar_to_camera(self, points_lidar: np.ndarray) -> np.ndarray:
        if len(points_lidar) == 0:
            return np.empty((0, 3), dtype=np.float32)

        return (points_lidar @ self.R_LC.T + self.t_LC).astype(np.float32)

    def world_to_camera(
        self,
        points_world: np.ndarray,
        lidar_position_world: np.ndarray,
        lidar_orientation_world_xyzw: np.ndarray,
    ) -> np.ndarray:
        points_lidar = self.world_to_lidar(
            points_world,
            lidar_position_world,
            lidar_orientation_world_xyzw,
        )
        return self.lidar_to_camera(points_lidar)
    
    def quat_to_rotmat(self, quat: np.ndarray) -> np.ndarray:

        """

        Quaternion [x, y, z, w] -> Rotationsmatrix 3x3

        """

        q = np.asarray(quat, dtype=np.float32).reshape(4,)

        x, y, z, w = q

        xx, yy, zz = x * x, y * y, z * z

        xy, xz, yz = x * y, x * z, y * z

        wx, wy, wz = w * x, w * y, w * z

        R = np.array([

            [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz),       2.0 * (xz + wy)],

            [2.0 * (xy + wz),       1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],

            [2.0 * (xz - wy),       2.0 * (yz + wx),       1.0 - 2.0 * (xx + yy)],

        ], dtype=np.float32)

        return R

    def normalize(self, v: np.ndarray, eps: float = 1e-8) -> np.ndarray:

        v = np.asarray(v, dtype=np.float32)

        n = np.linalg.norm(v)

        if n < eps:

            return np.zeros_like(v, dtype=np.float32)

        return (v / n).astype(np.float32)

    def world_to_gravity_aligned(

        self,

        points_world: np.ndarray,

        pos: np.ndarray,

        quat: np.ndarray,

    ) -> np.ndarray:

        """

        Fester gravity-aligned Frame:

        - Ursprung liegt bei pos

        - Achsen bleiben weltfest

        - keine Yaw/Pitch/Roll-Ausrichtung

        Wenn World bereits gravity-aligned ist, ist das nur eine Translation.

        """

        points_world = np.asarray(points_world, dtype=np.float32)

        pos = np.asarray(pos, dtype=np.float32).reshape(1, 3)

        return (points_world - pos).astype(np.float32)

    def gravity_aligned_to_world(

        self,

        points_gravity: np.ndarray,

        pos: np.ndarray,

        quat: np.ndarray,

    ) -> np.ndarray:

        """

        Invers zu world_to_gravity_aligned.

        """

        points_gravity = np.asarray(points_gravity, dtype=np.float32)

        pos = np.asarray(pos, dtype=np.float32).reshape(1, 3)

        return (points_gravity + pos).astype(np.float32)

    def position_to_gravity_frame(self, pos: np.ndarray) -> np.ndarray:

        """

        Da der gravity-frame hier relativ zu pos definiert ist,

        ist die aktuelle Position im gravity-frame immer [0, 0, 0].

        """

        return np.zeros(3, dtype=np.float32)

    def get_heading_direction_in_gravity_frame(self, quat: np.ndarray) -> np.ndarray:

        """

        Vorwärtsrichtung des Sensors/Bodys im festen gravity-frame.

        Annahme:

        - lokale Vorwärtsachse ist +X = [1, 0, 0]

        - quat rotiert body -> world

        Ergebnis:

        - Heading als horizontaler 3D-Vektor [hx, hy, 0]

        """

        R = self.quat_to_rotmat(quat)

        body_forward = np.array([1.0, 0.0, 0.0], dtype=np.float32)

        forward_world = R @ body_forward

        heading = np.array([forward_world[0], forward_world[1], 0.0], dtype=np.float32)

        heading = self.normalize(heading)

        # Fallback falls forward fast vertikal oder numerisch kaputt

        if np.linalg.norm(heading) < 1e-6:

            heading = np.array([1.0, 0.0, 0.0], dtype=np.float32)

        return heading.astype(np.float32)