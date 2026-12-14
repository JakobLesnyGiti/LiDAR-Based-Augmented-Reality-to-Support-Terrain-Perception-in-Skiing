import numpy as np
import cv2
import open3d as o3d

import cv2
from PIL import Image, ImageDraw, ImageFont

VERTICAL_OFFSET = 0.0



class Visualizer:
    def __init__(self):
        pass


    def show_points(
        self,
        points: np.ndarray,
        colors: np.ndarray | None = None,
        window_name: str = "Points",
        point_size: float = 5.0,
    ) -> None:
        points = np.asarray(points, dtype=np.float32)

        if points.ndim != 2 or points.shape[1] != 3:
            raise ValueError("points must have shape (N, 3)")

        if len(points) == 0:
            print("No points to display.")
            return

        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points)

        if colors is not None:
            colors = np.asarray(colors, dtype=np.float32)
            if colors.shape != points.shape:
                raise ValueError("colors must have shape (N, 3)")
            pcd.colors = o3d.utility.Vector3dVector(colors)

        vis = o3d.visualization.Visualizer()
        vis.create_window(window_name=window_name)
        vis.add_geometry(pcd)

        opt = vis.get_render_option()
        opt.point_size = point_size
        opt.background_color = np.array([0.05, 0.05, 0.05], dtype=np.float32)

        vis.run()
        vis.destroy_window()

    def show_grid_as_pointcloud(
        self,
        grid_world: dict,
        window_name: str = "Grid Cells",
        point_size: float = 8.0,
    ) -> None:
        """
        Zeigt pro Grid-Zelle einen Punkt am center_world an.
        Farbe wird aus slope_deg abgeleitet.
        """
        entities = grid_world.get("entities", [])

        if not entities:
            print("Grid is empty.")
            return

        points = []
        colors = []

        for cell in entities:
            center = np.asarray(cell["center_world"], dtype=np.float32)
            slope = float(cell["slope_deg"])

            points.append(center)

            # Farbe nach slope
            if slope < 10.0:
                color = [0.0, 1.0, 0.0]      # grün
            elif slope < 20.0:
                color = [1.0, 1.0, 0.0]      # gelb
            elif slope < 30.0:
                color = [1.0, 0.0, 0.0]      # rot
            else:
                color = [0.0, 0.0, 0.0]      # schwarz

            colors.append(color)

        points = np.asarray(points, dtype=np.float32)
        colors = np.asarray(colors, dtype=np.float32)

        self.show_points(
            points=points,
            colors=colors,
            window_name=window_name,
            point_size=point_size,
        )

        import numpy as np
    import open3d as o3d


    def show_grid_with_corridor(
        self,
        grid_world: dict,
        corridor_mask: np.ndarray,
        pos_world: np.ndarray | None = None,
        heading_dir_world: np.ndarray | None = None,
        corridor_length_2: float = 15.0,
        window_name: str = "Grid with Corridor",
        point_size: float = 8.0,
    ) -> None:
        """
        Zeigt das Grid als Punktwolke an und hebt die ausgewählten Corridor-Zellen hervor.

        - normale Grid-Zellen: grau
        - Corridor-Zellen: rot
        - optionale Position: blau
        - optionale Heading-Richtung: grüne Linie
        """
        entities = grid_world.get("entities", [])
        if len(entities) == 0:
            print("Grid is empty.")
            return

        corridor_mask = np.asarray(corridor_mask, dtype=bool)
        if len(corridor_mask) != len(entities):
            raise ValueError("corridor_mask must have same length as grid_world['entities'].")

        points = []
        colors = []

        for i, cell in enumerate(entities):
            center = np.asarray(cell["center_world"], dtype=np.float32).reshape(3,)
            points.append(center)

            if corridor_mask[i]:
                colors.append([1.0, 0.0, 0.0])   # rot = ausgewählt
            else:
                colors.append([0.65, 0.65, 0.65])  # grau = nicht ausgewählt

        points = np.asarray(points, dtype=np.float32)
        colors = np.asarray(colors, dtype=np.float32)

        geometries = []

        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points)
        pcd.colors = o3d.utility.Vector3dVector(colors)
        geometries.append(pcd)

        # Position als einzelner Punkt
        if pos_world is not None:
            pos_world = np.asarray(pos_world, dtype=np.float32).reshape(3,)
            pos_pcd = o3d.geometry.PointCloud()
            pos_pcd.points = o3d.utility.Vector3dVector(pos_world.reshape(1, 3))
            pos_pcd.colors = o3d.utility.Vector3dVector(
                np.array([[0.0, 0.0, 1.0]], dtype=np.float32)
            )
            geometries.append(pos_pcd)

        # Heading als Linie
        if pos_world is not None and heading_dir_world is not None:
            pos_world = np.asarray(pos_world, dtype=np.float32).reshape(3,)
            heading_dir_world = np.asarray(heading_dir_world, dtype=np.float32).reshape(3,)

            heading_xy = heading_dir_world[:2]
            norm = np.linalg.norm(heading_xy)
            if norm > 1e-8:
                heading_xy = heading_xy / norm
                end = pos_world.copy()
                end[0] += heading_xy[0] * corridor_length_2
                end[1] += heading_xy[1] * corridor_length_2

                line_points = np.array([pos_world, end], dtype=np.float32)
                line_indices = np.array([[0, 1]], dtype=np.int32)

                line_set = o3d.geometry.LineSet()
                line_set.points = o3d.utility.Vector3dVector(line_points)
                line_set.lines = o3d.utility.Vector2iVector(line_indices)
                line_set.colors = o3d.utility.Vector3dVector(
                    np.array([[0.0, 1.0, 0.0]], dtype=np.float32)
                )
                geometries.append(line_set)

        coord = o3d.geometry.TriangleMesh.create_coordinate_frame(size=1.0)
        geometries.append(coord)

        vis = o3d.visualization.Visualizer()
        vis.create_window(window_name=window_name, width=1280, height=720)

        for geom in geometries:
            vis.add_geometry(geom)

        opt = vis.get_render_option()
        opt.point_size = point_size
        opt.background_color = np.array([0.05, 0.05, 0.05], dtype=np.float32)

        vis.run()
        vis.destroy_window()

    def show_points_and_grid(
        self,
        points_world: np.ndarray,
        grid_world: dict,
        window_name: str = "Points + Grid",
    ) -> None:
        geometries = []

        # Originalpunkte
        points_world = np.asarray(points_world, dtype=np.float32)
        if len(points_world) > 0:
            pcd_points = o3d.geometry.PointCloud()
            pcd_points.points = o3d.utility.Vector3dVector(points_world)

            base_colors = np.tile(
                np.array([[0.7, 0.7, 0.7]], dtype=np.float32),
                (len(points_world), 1),
            )
            pcd_points.colors = o3d.utility.Vector3dVector(base_colors)
            geometries.append(pcd_points)

        # Grid-Zentren
        entities = grid_world.get("entities", [])
        if entities:
            grid_pts = []
            grid_cols = []

            for cell in entities:
                center = np.asarray(cell["center_world"], dtype=np.float32)
                slope = float(cell["slope_deg"])

                grid_pts.append(center)

                if slope < 10.0:
                    color = [0.0, 1.0, 0.0]
                elif slope < 20.0:
                    color = [1.0, 1.0, 0.0]
                elif slope < 30.0:
                    color = [1.0, 0.0, 0.0]
                else:
                    color = [0.0, 0.0, 0.0]

                grid_cols.append(color)

            grid_pts = np.asarray(grid_pts, dtype=np.float32)
            grid_cols = np.asarray(grid_cols, dtype=np.float32)

            pcd_grid = o3d.geometry.PointCloud()
            pcd_grid.points = o3d.utility.Vector3dVector(grid_pts)
            pcd_grid.colors = o3d.utility.Vector3dVector(grid_cols)
            geometries.append(pcd_grid)

        if not geometries:
            print("Nothing to display.")
            return

        vis = o3d.visualization.Visualizer()
        vis.create_window(window_name=window_name)

        for geom in geometries:
            vis.add_geometry(geom)

        opt = vis.get_render_option()
        opt.point_size = 6.0
        opt.background_color = np.array([0.05, 0.05, 0.05], dtype=np.float32)

        vis.run()
        vis.destroy_window()
        
    def create_arrow_points(
        self,
        start: np.ndarray,
        direction: np.ndarray,
        shaft_length: float = 1.0,
        n_shaft: int = 40,
    ) -> tuple[np.ndarray, np.ndarray]:
        start = np.asarray(start, dtype=np.float32)
        direction = np.asarray(direction, dtype=np.float32)

        norm = np.linalg.norm(direction)
        if norm < 1e-8:
            return (
                np.empty((0, 3), dtype=np.float32),
                np.empty((0, 3), dtype=np.float32),
            )

        direction = direction / norm

        t = np.linspace(0.0, shaft_length, n_shaft, dtype=np.float32)
        shaft = start[None, :] + t[:, None] * direction[None, :]
        tip = (start + shaft_length * direction).reshape(1, 3).astype(np.float32)

        return shaft.astype(np.float32), tip

    def build_arrow_pointcloud_from_world_grid(
        self,
        grid_world: dict,
    ) -> tuple[np.ndarray, np.ndarray]:
        all_shaft_points = []
        all_tip_points = []

        for cell in grid_world["entities"]:
            center_world = np.asarray(cell["center_world"], dtype=np.float32).copy()
            center_world[2] += VERTICAL_OFFSET

            downhill_xy = np.asarray(cell["downhill_dir_world_xy"], dtype=np.float32)
            direction = np.array([downhill_xy[0], downhill_xy[1], 0.0], dtype=np.float32)

            shaft_points, tip_point = self.create_arrow_points(
                start=center_world,
                direction=direction,
                shaft_length=0.5,
                n_shaft=20,
            )

            if len(shaft_points) > 0:
                all_shaft_points.append(shaft_points)

            if len(tip_point) > 0:
                all_tip_points.append(tip_point)

        shaft = np.vstack(all_shaft_points).astype(np.float32) if all_shaft_points else np.empty((0, 3), dtype=np.float32)
        tip = np.vstack(all_tip_points).astype(np.float32) if all_tip_points else np.empty((0, 3), dtype=np.float32)

        return shaft, tip

    def get_color_for_value(self, deg: float) -> tuple[int, int, int]:
        deg = round(deg)
        if deg >= 28:
            return (0, 0, 0)        # schwarz
        if deg >= 18:
            return (0, 0, 255)      # rot
        if deg >= 8:
            return (0, 255, 255)    # gelb
        return (0, 255, 0)          # grün
    
    def get_color_for_value_piste(self, deg: float) -> tuple[int, int, int]:
        if round(deg) < 5.0:
            return (90, 140, 220)    # angenehmes blau
        if round(deg) < 14.0:
            return (220, 100, 100)   # angenehmes rot
        return (35, 35, 35)          # weiches schwarz / dunkelgrau

    def get_risk_for_value(self, deg: float) -> str:
        if round(deg) < 10.0:
            return "LOW"
        if round(deg) < 20.0:
            return "MEDIUM"
        if round(deg) < 30.0:
            return "HIGH"
        return "EXTREME"

    def inject_HUD(
        self,
        averaged_slope_in_korridor: float,
        perspective_frame: np.ndarray,
        enable_warn_signal: bool = True,
        enable_arrow_visualization: bool = True,
    ) -> np.ndarray:
        frame = perspective_frame.copy()

        if not enable_warn_signal or not enable_arrow_visualization:
            return frame

        safe_slope = float(averaged_slope_in_korridor)
        if np.isnan(safe_slope) or np.isinf(safe_slope):
            safe_slope = 0.0

        color_bgr = self.get_color_for_value(safe_slope)
        risk = self.get_risk_for_value(safe_slope)

        slope_int = int(round(safe_slope))
        slope_text = f"{slope_int:02d}°"

        line1 = "Slope Ahead"
        line2 = f"{slope_text} {risk}"

        h, w = frame.shape[:2]

        # OpenCV BGR -> PIL RGB
        frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        img_pil = Image.fromarray(frame_rgb)
        draw = ImageDraw.Draw(img_pil)

        # Font laden
        font1 = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 24)
        font2 = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 42)

        # Textgröße bestimmen
        bbox1 = draw.textbbox((0, 0), line1, font=font1)
        bbox2 = draw.textbbox((0, 0), line2, font=font2)

        tw1 = bbox1[2] - bbox1[0]
        tw2 = bbox2[2] - bbox2[0]

        x1 = (w - tw1) // 2
        x2 = (w - tw2) // 2

        y1 = 30
        y2 = 70

        # BGR -> RGB für PIL
        color_rgb = (color_bgr[2], color_bgr[1], color_bgr[0])

        draw.text((x1, y1), line1, font=font1, fill=(189, 189, 189))
        draw.text((x2, y2), line2, font=font2, fill=color_rgb)

        # PIL RGB -> OpenCV BGR
        frame = cv2.cvtColor(np.array(img_pil), cv2.COLOR_RGB2BGR)

        return frame
    
    def show_pointcloud(

        self,

        points: np.ndarray,

        colors: np.ndarray | None = None,

        window_name: str = "Point Cloud",

        point_size: float = 2.0,

    ) -> None:

        """

        Zeigt eine Punktwolke in Open3D an.

        Args:

            points: Nx3 Punktwolke

            colors: optional Nx3 Farben im Bereich [0, 1]

            window_name: Fenstertitel

            point_size: Punktgröße in der Anzeige

        """

        points = np.asarray(points, dtype=np.float32)

        if points.ndim != 2 or points.shape[1] != 3:

            raise ValueError("points muss Shape (N, 3) haben.")

        if len(points) == 0:

            print("Leere Punktwolke, nichts anzuzeigen.")

            return

        pcd = o3d.geometry.PointCloud()

        pcd.points = o3d.utility.Vector3dVector(points)

        if colors is not None:

            colors = np.asarray(colors, dtype=np.float32)

            if colors.shape != points.shape:

                raise ValueError("colors muss dieselbe Shape wie points haben: (N, 3)")

            pcd.colors = o3d.utility.Vector3dVector(colors)

        vis = o3d.visualization.Visualizer()

        vis.create_window(window_name=window_name)

        vis.add_geometry(pcd)

        render_option = vis.get_render_option()

        render_option.point_size = point_size

        render_option.background_color = np.array([0.05, 0.05, 0.05], dtype=np.float32)

        vis.run()

        vis.destroy_window()