import numpy as np
from scipy.spatial import cKDTree
import open3d as o3d


K_NEIGHBORS = 20
MAX_SLOPE_DEG = 35.0
MAX_SMALLEST_EIGENVALUE = 0.5
MIN_PLANARITY = 0.05
MIN_GROUND_NEIGHBORS = 12

CELL_SIZE = 4.0
HEIGHT_TOLERANCE = 2.0

POINT_SIZE = 2
SHOW_GRID = True

# corridor for one global averaged slope value
#KORRIDOR_WIDTH = 4
#KORRIDOR_LENGTH_1 = 10.0
#KORRIDOR_LENGTH_2 = 14.0


class GroundSegmentation:
    def __init__(self):
        self._seg_vis = None
        self._seg_vis_initialized = False
        self._seg_pcd = None
        self._seg_coord = None
        self.filtered_slope = None

    def smooth_slope(self, slope: float, alpha: float = 0.2) -> float:
        if self.filtered_slope is None:
            self.filtered_slope = float(slope)
        else:
            self.filtered_slope = alpha * float(slope) + (1.0 - alpha) * self.filtered_slope

        return self.filtered_slope

    def pca_normal_and_planarity(self, neighborhood: np.ndarray):
        centroid = neighborhood.mean(axis=0)
        centered = neighborhood - centroid
        cov = centered.T @ centered / max(len(neighborhood) - 1, 1)

        eigenvalues, eigenvectors = np.linalg.eigh(cov)
        idx = np.argsort(eigenvalues)
        eigenvalues = eigenvalues[idx]
        eigenvectors = eigenvectors[:, idx]

        normal = eigenvectors[:, 0]
        normal = normal / (np.linalg.norm(normal) + 1e-12)

        lam0, lam1, lam2 = eigenvalues
        planarity = (lam1 - lam0) / (lam2 + 1e-12)

        return normal, eigenvalues, planarity

    def ground_segmentation(
        self,
        points: np.ndarray,
        k: int = K_NEIGHBORS,
        vertical_axis: np.ndarray = np.array([0.0, 0.0, 1.0]),
        max_slope_deg: float = MAX_SLOPE_DEG,
        max_smallest_eigenvalue: float = MAX_SMALLEST_EIGENVALUE,
        min_planarity: float = MIN_PLANARITY,
        min_ground_neighbors: int = MIN_GROUND_NEIGHBORS,
    ):
        if points is None or len(points) == 0:
            return np.empty((0, 3)), np.array([], dtype=bool)

        points = np.asarray(points, dtype=np.float64)
        vertical_axis = np.asarray(vertical_axis, dtype=np.float64)
        vertical_axis = vertical_axis / (np.linalg.norm(vertical_axis) + 1e-12)

        n_points = len(points)
        tree = cKDTree(points)

        preliminary_ground = np.zeros(n_points, dtype=bool)

        for i in range(n_points):
            _, idx = tree.query(points[i], k=min(k, n_points))
            neighborhood = points[idx]

            normal, eigenvalues, planarity = self.pca_normal_and_planarity(neighborhood)

            if np.dot(normal, vertical_axis) < 0:
                normal = -normal

            angle_to_vertical = np.degrees(
                np.arccos(np.clip(np.dot(normal, vertical_axis), -1.0, 1.0))
            )

            is_planar = eigenvalues[0] < max_smallest_eigenvalue
            has_ground_like_orientation = angle_to_vertical < max_slope_deg
            has_good_planarity = planarity > min_planarity

            preliminary_ground[i] = (
                is_planar and has_ground_like_orientation and has_good_planarity
            )

        final_ground = np.zeros(n_points, dtype=bool)

        for i in range(n_points):
            if not preliminary_ground[i]:
                continue

            _, idx = tree.query(points[i], k=min(k, n_points))
            n_inlier_neighbors = np.count_nonzero(preliminary_ground[idx])

            if n_inlier_neighbors >= min_ground_neighbors:
                final_ground[i] = True

        return points[final_ground], final_ground

    def keep_lowest_ground_points_per_xy_cell(
        self,
        ground_points: np.ndarray,
        cell_size: float,
        height_tolerance: float,
    ) -> np.ndarray:
        if ground_points is None or len(ground_points) == 0:
            return np.empty((0, 3), dtype=np.float64)

        ground_points = np.asarray(ground_points, dtype=np.float64)
        cell_coords = np.floor(ground_points[:, :2] / cell_size).astype(np.int32)

        cell_to_indices: dict[tuple[int, int], list[int]] = {}
        for idx, cell in enumerate(cell_coords):
            key = (int(cell[0]), int(cell[1]))
            if key not in cell_to_indices:
                cell_to_indices[key] = []
            cell_to_indices[key].append(idx)

        keep_mask = np.zeros(len(ground_points), dtype=bool)

        for indices in cell_to_indices.values():
            indices = np.asarray(indices, dtype=np.int32)
            z_vals = ground_points[indices, 2]
            z_min = np.min(z_vals)
            keep = z_vals <= (z_min + height_tolerance)
            keep_mask[indices[keep]] = True

        return ground_points[keep_mask]

    def build_world_grid(self, points_world: np.ndarray, cell_size: float = 0.5) -> dict:
        """
        Split a point cloud into XY grid cells and compute per-cell statistics.

        points_world must already be in a world-fixed gravity aligned frame.
        This class does not transform coordinates.
        """
        if points_world is None or len(points_world) == 0:
            return {
                "frame_id": "world",
                "cell_size": float(cell_size),
                "entities": [],
            }

        points_world = np.asarray(points_world, dtype=np.float64)
        grid = {}

        # -------------------------------------------------------------------------
        # 1) assign points to XY cells
        # -------------------------------------------------------------------------
        for p in points_world:
            x, y, z = p
            cell_x = int(np.floor(x / cell_size))
            cell_y = int(np.floor(y / cell_size))
            key = (cell_x, cell_y)

            if key not in grid:
                grid[key] = {
                    "points": [],
                    "z_values": [],
                }

            grid[key]["points"].append(p)
            grid[key]["z_values"].append(z)

        # -------------------------------------------------------------------------
        # 2) convert lists to arrays and compute per-cell mean height
        # -------------------------------------------------------------------------
        for key in grid:
            grid[key]["points"] = np.asarray(grid[key]["points"], dtype=np.float64)
            grid[key]["z_values"] = np.asarray(grid[key]["z_values"], dtype=np.float64)
            grid[key]["z_mean"] = float(np.median(grid[key]["z_values"]))

        # -------------------------------------------------------------------------
        # 3) compute simple heightmap approximation + gradient from neighboring cells
        # -------------------------------------------------------------------------
        for key in grid:
            cx, cy = key
            zc = grid[key]["z_mean"]

            left_key = (cx - 1, cy)
            right_key = (cx + 1, cy)
            down_key = (cx, cy - 1)
            up_key = (cx, cy + 1)

            # ----- dz/dx -----
            if left_key in grid and right_key in grid:
                z_left = grid[left_key]["z_mean"]
                z_right = grid[right_key]["z_mean"]
                dz_dx = (z_right - z_left) / (2.0 * cell_size)
            elif right_key in grid:
                z_right = grid[right_key]["z_mean"]
                dz_dx = (z_right - zc) / cell_size
            elif left_key in grid:
                z_left = grid[left_key]["z_mean"]
                dz_dx = (zc - z_left) / cell_size
            else:
                dz_dx = 0.0

            # ----- dz/dy -----
            if down_key in grid and up_key in grid:
                z_down = grid[down_key]["z_mean"]
                z_up = grid[up_key]["z_mean"]
                dz_dy = (z_up - z_down) / (2.0 * cell_size)
            elif up_key in grid:
                z_up = grid[up_key]["z_mean"]
                dz_dy = (z_up - zc) / cell_size
            elif down_key in grid:
                z_down = grid[down_key]["z_mean"]
                dz_dy = (zc - z_down) / cell_size
            else:
                dz_dy = 0.0

            gradient = np.array([dz_dx, dz_dy], dtype=np.float64)
            gradient_magnitude = float(np.linalg.norm(gradient))

            # slope angle in degrees
            slope_deg = float(np.degrees(np.arctan(gradient_magnitude)))

            # optional downhill direction in XY
            if gradient_magnitude > 1e-12:
                downhill_dir = -gradient / gradient_magnitude
            else:
                downhill_dir = np.array([0.0, 0.0], dtype=np.float64)

            # cell center in world coordinates
            center_x = (cx + 0.5) * cell_size
            center_y = (cy + 0.5) * cell_size

            grid[key]["center_world"] = np.array([center_x, center_y, zc], dtype=np.float64)
            grid[key]["gradient_world_xy"] = gradient
            grid[key]["gradient_magnitude"] = gradient_magnitude
            grid[key]["slope_deg"] = slope_deg
            grid[key]["downhill_dir_world_xy"] = downhill_dir

        # -------------------------------------------------------------------------
        # 4.) better format
        # -------------------------------------------------------------------------
        cells = []

        for (_, _), cell_data in grid.items():
            cells.append({
                "center_world": cell_data["center_world"],
                "z_mean": float(cell_data["z_mean"]),
                "slope_deg": float(cell_data["slope_deg"]),
                "downhill_dir_world_xy": cell_data["downhill_dir_world_xy"],
            })

        grid_out = {
            "frame_id": "world",
            "cell_size": float(cell_size),
            "entities": cells,
        }

        return grid_out

    def compute_corridor_slope_from_local_yaw_grid(
        self,
        grid_local_yaw: dict,
        korridor_width: float = 3.0,
        korridor_length_1: float = 3.0,
        korridor_length_2: float = 10.0,
    ) -> float:
        if "entities" not in grid_local_yaw or len(grid_local_yaw["entities"]) == 0:
            return 0.0

        slopes_in_korridor = []
        half_width = korridor_width * 0.5

        for cell in grid_local_yaw["entities"]:
            center_x = float(cell["center_world"][0])
            center_y = float(cell["center_world"][1])

            inside_width = abs(center_x) <= half_width
            inside_forward = (center_y >= korridor_length_1) and (center_y <= korridor_length_2)

            if inside_width and inside_forward:
                slopes_in_korridor.append(float(cell["slope_deg"]))

        if len(slopes_in_korridor) > 0:
            return float(np.mean(slopes_in_korridor))

        return 0.0
    
    def get_corridor_cell_mask_from_gravity_grid(
        self,
        grid_gravity: dict,
        pos_gravity: np.ndarray,
        heading_dir_gravity: np.ndarray,
        corridor_width: float = 4.0,
        corridor_length_1: float = 7.0,
        corridor_length_2: float = 15.0,
    ) -> np.ndarray:
        """
        Gibt für jede Grid-Zelle eine Bool-Maske zurück:
        True = Zelle liegt im Korridor
        """
        entities = grid_gravity.get("entities", [])
        if len(entities) == 0:
            return np.zeros((0,), dtype=bool)

        pos_gravity = np.asarray(pos_gravity, dtype=np.float32).reshape(3,)
        heading_dir_gravity = np.asarray(heading_dir_gravity, dtype=np.float32).reshape(3,)

        heading_xy = heading_dir_gravity[:2]
        heading_norm = np.linalg.norm(heading_xy)
        if heading_norm < 1e-8:
            return np.zeros((len(entities),), dtype=bool)

        heading_xy = heading_xy / heading_norm
        side_xy = np.array([-heading_xy[1], heading_xy[0]], dtype=np.float32)
        half_width = 0.5 * corridor_width

        mask = np.zeros((len(entities),), dtype=bool)

        for i, cell in enumerate(entities):
            center = np.asarray(cell["center_world"], dtype=np.float32).reshape(3,)
            rel_xy = center[:2] - pos_gravity[:2]

            forward = float(np.dot(rel_xy, heading_xy))
            side = float(np.dot(rel_xy, side_xy))

            inside_forward = corridor_length_1 <= forward <= corridor_length_2
            inside_width = abs(side) <= half_width

            mask[i] = inside_forward and inside_width

        return mask
    
    def compute_corridor_slope_from_gravity_grid(
        self,
        grid_gravity: dict,
        pos_gravity: np.ndarray,
        heading_dir_gravity: np.ndarray,
        corridor_width: float = 4.0,
        corridor_length_1: float = 3.0,
        corridor_length_2: float = 12.0,
    ) -> float:
        if "entities" not in grid_gravity or len(grid_gravity["entities"]) == 0:
            return 0.0

        pos_gravity = np.asarray(pos_gravity, dtype=np.float32).reshape(3,)
        heading_dir_gravity = np.asarray(heading_dir_gravity, dtype=np.float32).reshape(3,)

        heading_xy = heading_dir_gravity[:2]
        heading_norm = np.linalg.norm(heading_xy)
        if heading_norm < 1e-8:
            return 0.0

        heading_xy = heading_xy / heading_norm
        side_xy = np.array([-heading_xy[1], heading_xy[0]], dtype=np.float32)

        half_width = 0.5 * corridor_width
        selected_slopes = []

        for cell in grid_gravity["entities"]:
            center = np.asarray(cell["center_world"], dtype=np.float32).reshape(3,)
            rel_xy = center[:2] - pos_gravity[:2]

            forward = float(np.dot(rel_xy, heading_xy))
            side = float(np.dot(rel_xy, side_xy))

            inside_forward = corridor_length_1 <= forward <= corridor_length_2
            inside_width = abs(side) <= half_width

            if inside_forward and inside_width:
                slope_deg = float(cell["slope_deg"])
                if np.isfinite(slope_deg):
                    selected_slopes.append(slope_deg)

        if not selected_slopes:
            return 0.0
        # median robust gegen ausreiser
        return float(np.median(selected_slopes))

    def run_ground_segmentation_pipeline(self, points_local_yaw: np.ndarray):
        ground_points, _ = self.ground_segmentation(points_local_yaw)

        refined_ground_points = self.keep_lowest_ground_points_per_xy_cell(
            ground_points,
            cell_size=CELL_SIZE,
            height_tolerance=HEIGHT_TOLERANCE,
        )

        return refined_ground_points

    def show_three_stage_segmentation_viewer(
        self,
        all_points: np.ndarray,
        first_stage_mask: np.ndarray,
        final_stage_mask: np.ndarray,
        window_name: str = "Segmentation Stages",
        point_size: float = 1.0,
    ) -> None:
        if all_points is None or len(all_points) == 0:
            print("No points to visualize.")
            return

        points = np.asarray(all_points[:, :3], dtype=np.float64)
        first_stage_mask = np.asarray(first_stage_mask, dtype=bool)
        final_stage_mask = np.asarray(final_stage_mask, dtype=bool)

        if len(points) != len(first_stage_mask) or len(points) != len(final_stage_mask):
            raise ValueError("Point array and masks must have the same length.")

        removed_by_segmentation = ~first_stage_mask
        removed_by_cells = first_stage_mask & ~final_stage_mask
        kept_final = final_stage_mask

        colors = np.zeros((len(points), 3), dtype=np.float64)
        colors[removed_by_segmentation] = [1.0, 0.0, 0.0]
        colors[removed_by_cells] = [0.0, 0.0, 1.0]
        colors[kept_final] = [0.0, 1.0, 0.0]

        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points)
        pcd.colors = o3d.utility.Vector3dVector(colors)

        geometries = [pcd, o3d.geometry.TriangleMesh.create_coordinate_frame(size=1.0)]

        vis = o3d.visualization.Visualizer()
        vis.create_window(window_name=window_name, width=1280, height=720)

        for geom in geometries:
            vis.add_geometry(geom)

        render_option = vis.get_render_option()
        render_option.point_size = point_size
        render_option.background_color = np.array([0.0, 0.0, 0.0])

        vis.run()
        vis.destroy_window()