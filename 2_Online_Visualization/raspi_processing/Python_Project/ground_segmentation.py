# --------------------------------------------------
# IMPORTS
# --------------------------------------------------

import logging
import numpy as np
from fps_counter import FPS_Counter

# --------------------------------------------------
# SETUP
# --------------------------------------------------

logger = logging.getLogger(__name__)

# --------------------------------------------------
# GROUND SEGMENTATION
# --------------------------------------------------

class Ground_Segmentation:
    """
        Performs ground segmentation on 3D point clouds using a grid-based PCA approach.

        The point cloud is divided into two-dimensional grid cells. For each occupied
        cell, neighboring points are collected and analyzed using Principal Component
        Analysis (PCA) to estimate local surface properties.

        Ground classification is based on:
            - surface planarity,
            - surface variation,
            - estimated surface orientation,
            - minimum point density,
            - maximum allowed height.
    """

    def __init__(self, fps_counter: FPS_Counter):
        """
            Initializes the ground segmentation module.
        """

        self.fps_counter = fps_counter
        logger.info("Ground_Segmentation initialized")

    # --------------------------------------------------
        
    def segment_ground_fast_fast(
        self,
        points: np.ndarray,
        cell_size: float,
        max_slope_deg: float,
        min_planarity: float,
        min_points_per_cell: int,
        min_points_for_pca: int,
        max_allowed_z: float,
    ):

        # ------------------------------------------------------------
        # 1. PRE-FILTER
        # ------------------------------------------------------------

        points = points[points[:, 2] <= max_allowed_z]

        if len(points) == 0:
            return np.empty((0, 3), dtype=np.float32)

        # ------------------------------------------------------------
        # 2. GRID INDICES
        # ------------------------------------------------------------

        x = points[:, 0]
        y = points[:, 1]
        z = points[:, 2]

        min_x = x.min()
        min_y = y.min()

        ix = np.floor(
            (x - min_x) / cell_size
        ).astype(np.int32)

        iy = np.floor(
            (y - min_y) / cell_size
        ).astype(np.int32)

        nx = int(ix.max()) + 1
        ny = int(iy.max()) + 1

        cell_ids = ix * ny + iy

        number_of_grid_cells = nx * ny

        # ------------------------------------------------------------
        # 3. PER-CELL STATISTICS
        #
        # 0 = count
        # 1 = sum(x)
        # 2 = sum(y)
        # 3 = sum(z)
        # 4 = sum(x²)
        # 5 = sum(xy)
        # 6 = sum(xz)
        # 7 = sum(y²)
        # 8 = sum(yz)
        # 9 = sum(z²)
        # ------------------------------------------------------------

        stats = np.empty(
            (number_of_grid_cells, 10),
            dtype=np.float64,
        )

        stats[:, 0] = np.bincount(
            cell_ids,
            minlength=number_of_grid_cells,
        )

        stats[:, 1] = np.bincount(
            cell_ids,
            weights=x,
            minlength=number_of_grid_cells,
        )

        stats[:, 2] = np.bincount(
            cell_ids,
            weights=y,
            minlength=number_of_grid_cells,
        )

        stats[:, 3] = np.bincount(
            cell_ids,
            weights=z,
            minlength=number_of_grid_cells,
        )

        stats[:, 4] = np.bincount(
            cell_ids,
            weights=x * x,
            minlength=number_of_grid_cells,
        )

        stats[:, 5] = np.bincount(
            cell_ids,
            weights=x * y,
            minlength=number_of_grid_cells,
        )

        stats[:, 6] = np.bincount(
            cell_ids,
            weights=x * z,
            minlength=number_of_grid_cells,
        )

        stats[:, 7] = np.bincount(
            cell_ids,
            weights=y * y,
            minlength=number_of_grid_cells,
        )

        stats[:, 8] = np.bincount(
            cell_ids,
            weights=y * z,
            minlength=number_of_grid_cells,
        )

        stats[:, 9] = np.bincount(
            cell_ids,
            weights=z * z,
            minlength=number_of_grid_cells,
        )

        stats = stats.reshape(nx, ny, 10)

        counts_grid = stats[:, :, 0]

        # ------------------------------------------------------------
        # 4. FIXED 3x3 NEIGHBORHOOD
        # ------------------------------------------------------------
        #
        # neighbor_cells is always 1.
        #
        # Instead of:
        #
        #   pad
        #   cumsum
        #   cumsum
        #   integral-image calculation
        #
        # simply sum the 9 neighboring grid positions.
        # ------------------------------------------------------------

        padded = np.pad(
            stats,
            (
                (1, 1),
                (1, 1),
                (0, 0),
            ),
            mode="constant",
        )

        neighborhood_stats = np.zeros_like(stats)

        # top row
        neighborhood_stats += padded[0:nx,     0:ny]
        neighborhood_stats += padded[0:nx,     1:ny + 1]
        neighborhood_stats += padded[0:nx,     2:ny + 2]

        # middle row
        neighborhood_stats += padded[1:nx + 1, 0:ny]
        neighborhood_stats += padded[1:nx + 1, 1:ny + 1]
        neighborhood_stats += padded[1:nx + 1, 2:ny + 2]

        # bottom row
        neighborhood_stats += padded[2:nx + 2, 0:ny]
        neighborhood_stats += padded[2:nx + 2, 1:ny + 1]
        neighborhood_stats += padded[2:nx + 2, 2:ny + 2]

        # ------------------------------------------------------------
        # 5. CELLS THAT CAN ACTUALLY BE CLASSIFIED
        # ------------------------------------------------------------

        required_pca_points = max(
            3,
            min_points_for_pca,
        )

        neighborhood_count = neighborhood_stats[:, :, 0]

        valid_cells = (
            (counts_grid >= min_points_per_cell)
            & (neighborhood_count >= required_pca_points)
        )

        valid_cell_ids = np.flatnonzero(valid_cells)

        if len(valid_cell_ids) == 0:
            return np.empty((0, 3), dtype=np.float32)

        # ------------------------------------------------------------
        # 6. GET STATISTICS OF VALID CELLS
        # ------------------------------------------------------------

        neighborhood_flat = neighborhood_stats.reshape(
            number_of_grid_cells,
            10,
        )

        s = neighborhood_flat[valid_cell_ids]

        n = s[:, 0]

        sx = s[:, 1]
        sy = s[:, 2]
        sz = s[:, 3]

        sxx = s[:, 4]
        sxy = s[:, 5]
        sxz = s[:, 6]

        syy = s[:, 7]
        syz = s[:, 8]
        szz = s[:, 9]

        # ------------------------------------------------------------
        # 7. COVARIANCE FOR ALL VALID CELLS
        # ------------------------------------------------------------

        inv_n = 1.0 / n
        inv_n_minus_one = 1.0 / (n - 1.0)

        cov_xx = (
            sxx - sx * sx * inv_n
        ) * inv_n_minus_one

        cov_xy = (
            sxy - sx * sy * inv_n
        ) * inv_n_minus_one

        cov_xz = (
            sxz - sx * sz * inv_n
        ) * inv_n_minus_one

        cov_yy = (
            syy - sy * sy * inv_n
        ) * inv_n_minus_one

        cov_yz = (
            syz - sy * sz * inv_n
        ) * inv_n_minus_one

        cov_zz = (
            szz - sz * sz * inv_n
        ) * inv_n_minus_one

        number_of_valid_cells = len(valid_cell_ids)

        covariance = np.empty(
            (number_of_valid_cells, 3, 3),
            dtype=np.float64,
        )

        covariance[:, 0, 0] = cov_xx
        covariance[:, 0, 1] = cov_xy
        covariance[:, 0, 2] = cov_xz

        covariance[:, 1, 0] = cov_xy
        covariance[:, 1, 1] = cov_yy
        covariance[:, 1, 2] = cov_yz

        covariance[:, 2, 0] = cov_xz
        covariance[:, 2, 1] = cov_yz
        covariance[:, 2, 2] = cov_zz

        # ------------------------------------------------------------
        # 8. PCA FOR ALL CELLS AT ONCE
        # ------------------------------------------------------------

        eigenvalues, eigenvectors = np.linalg.eigh(
            covariance
        )

        lam0 = eigenvalues[:, 0]
        lam1 = eigenvalues[:, 1]
        lam2 = eigenvalues[:, 2]

        # Normal belongs to smallest eigenvalue.
        normal_z = np.abs(
            eigenvectors[:, 2, 0]
        )

        # ------------------------------------------------------------
        # 9. GROUND FEATURES
        # ------------------------------------------------------------

        planarity = (
            (lam1 - lam0)
            / (lam2 + 1e-12)
        )

   

        cos_max_slope = np.cos(
            np.deg2rad(max_slope_deg)
        )

        is_ground = (
            (planarity >= min_planarity)
            & (normal_z >= cos_max_slope)
        )

        # ------------------------------------------------------------
        # 10. GROUND CELL MASK
        # ------------------------------------------------------------

        ground_cells = np.zeros(
            number_of_grid_cells,
            dtype=bool,
        )

        ground_cells[
            valid_cell_ids[is_ground]
        ] = True

        # ------------------------------------------------------------
        # 11. RETURN GROUND POINTS
        # ------------------------------------------------------------

        return points[
            ground_cells[cell_ids]
        ]