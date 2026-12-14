import os
import cv2
import numpy as np
import subprocess

from transform import Transform


OUTPUT_FPS = 30.0
CRF = 10
X264_PRESET = "veryslow"

PERSPECTIVE_FOV_DEG = 135.0
PERSPECTIVE_WIDTH = 1920
PERSPECTIVE_HEIGHT = 1080

PERSPECTIVE_YAW_OFFSET_DEG = 0.0
PERSPECTIVE_PITCH_DEG = -20.0
PERSPECTIVE_ROLL_DEG = 10.0

YAW_SIGN = -1.0

ENABLE_POINTCLOUD = False
ENABLE_ARROWS = True

POINTCLOUD_COLOR = (0, 0, 255)
ARROW_COLOR = (0, 0, 0)
TIP_COLOR = (255, 0, 255)

POINTCLOUD_RADIUS_PX = 2
ARROW_RADIUS_PX = 2
TIP_RADIUS_PX = 3


class Projection:
    def __init__(self, transform: Transform):
        self.transform = transform

    def project_points_equirectangular(
        self,
        points_cam: np.ndarray,
        width: int,
        height: int,
    ) -> np.ndarray:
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

    def draw_projected_points(
        self,
        frame: np.ndarray,
        img_points: np.ndarray,
        color=(0, 0, 255),
        radius_px: int = 2,
    ) -> np.ndarray:
        if img_points.size == 0:
            return frame

        h, w = frame.shape[:2]
        xs = np.rint(img_points[:, 0]).astype(np.int32)
        ys = np.rint(img_points[:, 1]).astype(np.int32)

        valid = (xs >= 0) & (xs < w) & (ys >= 0) & (ys < h)
        xs = xs[valid]
        ys = ys[valid]

        if len(xs) == 0:
            return frame

        for u, v in zip(xs, ys):
            cv2.circle(frame, (u, v), radius_px, color, -1)

        return frame

    def rodrigues_rotation_matrix(self, axis: np.ndarray, angle_rad: float) -> np.ndarray:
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
        self,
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
            R_yaw_off = self.rodrigues_rotation_matrix(u, np.deg2rad(yaw_offset_deg))
            f = R_yaw_off @ f
            r = R_yaw_off @ r

        if abs(pitch_offset_deg) > 1e-6:
            R_pitch_off = self.rodrigues_rotation_matrix(r, np.deg2rad(pitch_offset_deg))
            f = R_pitch_off @ f
            u = R_pitch_off @ u

        r = np.cross(f, u)
        r /= np.maximum(np.linalg.norm(r), 1e-8)
        u = np.cross(r, f)
        u /= np.maximum(np.linalg.norm(u), 1e-8)

        if abs(roll_offset_deg) > 1e-6:
            R_roll_off = self.rodrigues_rotation_matrix(f, np.deg2rad(roll_offset_deg))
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
        self,
        eq_frame: np.ndarray,
        map_x: np.ndarray,
        map_y: np.ndarray,
    ) -> np.ndarray:
        return cv2.remap(
            eq_frame,
            map_x,
            map_y,
            interpolation=cv2.INTER_LANCZOS4,
            borderMode=cv2.BORDER_WRAP
        )

    def world_dir_to_camera(self, dir_world: np.ndarray, orientation_xyzw: np.ndarray) -> np.ndarray:
        dir_world = np.asarray(dir_world, dtype=np.float32)

        R_wl = self.transform.quat_xyzw_to_rotmat(orientation_xyzw)
        R_lw = R_wl.T
        R_cw = self.transform.R_LC @ R_lw

        dir_cam = R_cw @ dir_world
        n = np.linalg.norm(dir_cam)

        if n < 1e-8:
            return np.array([0.0, 0.0, 1.0], dtype=np.float32)

        return (dir_cam / n).astype(np.float32)

    def render_perspective_frame(
        self,
        eq_frame: np.ndarray,
        quat: np.ndarray,
    ) -> np.ndarray:
        eq_h, eq_w = eq_frame.shape[:2]

        yaw_world_rad = self.transform.quat_xyzw_to_yaw_rad(quat)

        heading_world = np.array([
            np.cos(yaw_world_rad),
            np.sin(yaw_world_rad),
            0.0
        ], dtype=np.float32)

        up_world = np.array([0.0, 0.0, 1.0], dtype=np.float32)

        forward_cam = self.world_dir_to_camera(heading_world, quat)
        up_cam = self.world_dir_to_camera(up_world, quat)

        yaw_offset_deg = float(YAW_SIGN * PERSPECTIVE_YAW_OFFSET_DEG)
        pitch_offset_deg = float(PERSPECTIVE_PITCH_DEG)
        roll_offset_deg = float(PERSPECTIVE_ROLL_DEG)

        map_x, map_y = self.build_perspective_remap_from_dirs(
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

        return self.equirect_to_perspective(eq_frame, map_x, map_y)

    def render_projected_perspective_frame(
        self,
        eq_frame: np.ndarray,
        pointcloud_cam: np.ndarray,
        arrows_cam: np.ndarray,
        tip_cam: np.ndarray,
        quat: np.ndarray,
    ) -> np.ndarray:
        eq_h, eq_w = eq_frame.shape[:2]
        eq_overlay = eq_frame.copy()

        if ENABLE_POINTCLOUD and len(pointcloud_cam) > 0:
            img_points_cloud = self.project_points_equirectangular(
                points_cam=pointcloud_cam,
                width=eq_w,
                height=eq_h,
            )
            eq_overlay = self.draw_projected_points(
                frame=eq_overlay,
                img_points=img_points_cloud,
                color=POINTCLOUD_COLOR,
                radius_px=POINTCLOUD_RADIUS_PX,
            )

        if ENABLE_ARROWS and len(arrows_cam) > 0:
            img_points_arrows = self.project_points_equirectangular(
                points_cam=arrows_cam,
                width=eq_w,
                height=eq_h,
            )
            eq_overlay = self.draw_projected_points(
                frame=eq_overlay,
                img_points=img_points_arrows,
                color=ARROW_COLOR,
                radius_px=ARROW_RADIUS_PX,
            )

        if ENABLE_ARROWS and len(tip_cam) > 0:
            img_points_tip = self.project_points_equirectangular(
                points_cam=tip_cam,
                width=eq_w,
                height=eq_h,
            )
            eq_overlay = self.draw_projected_points(
                frame=eq_overlay,
                img_points=img_points_tip,
                color=TIP_COLOR,
                radius_px=TIP_RADIUS_PX,
            )

        perspective_frame = self.render_perspective_frame(
            eq_frame=eq_overlay,
            quat=quat,
        )

        return perspective_frame

    def start_ffmpeg_writer(self, output_mp4: str, width: int, height: int, fps: float):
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

        return subprocess.Popen(
            cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.DEVNULL,
            stderr=None,
        )