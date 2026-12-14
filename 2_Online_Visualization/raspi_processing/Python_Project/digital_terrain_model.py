# --------------------------------------------------
# IMPORTS
# --------------------------------------------------

import logging
import numpy as np

# --------------------------------------------------
# SETUP
# --------------------------------------------------

logger = logging.getLogger(__name__)

# --------------------------------------------------
# LEAF NODE
# --------------------------------------------------

class LeafNode:
    """
        Represents one final leaf cell of the grid (either static grid oder dynamic e.g. quadtree).
    """

    def __init__(self, index: int, cell_id: str, center_x: float, center_y: float, 
                 center_z: float, size_x: float, size_y: float, depth: int):
        
        self.index = int(index)

        # only used for static grid, saves a unique identifier for each grid cell
        # needed to create a memory and used for smoothing visualization
        self.cell_id = cell_id 

        self.center_x = float(center_x)
        self.center_y = float(center_y)
        self.center_z = float(center_z)

        self.size_x = float(size_x)
        self.size_y = float(size_y)

        self.depth = int(depth)

        # Contains references to neighboring LeafNode objects
        self.neighbors = []

        # Terrain gradient values computed after neighbor construction
        # GRID BASED GRADIENT:
        # we take the neighbourhood to fit a plane
        self.gradient_x = 0.0     # dz / dx
        self.gradient_y = 0.0     # dz / dy


    # ----------------------------------------------

    @property
    def x0(self):
        return self.center_x - self.size_x * 0.5

    # ----------------------------------------------

    @property
    def x1(self):
        return self.center_x + self.size_x * 0.5

    # ----------------------------------------------

    @property
    def y0(self):
        return self.center_y - self.size_y * 0.5

    # ----------------------------------------------

    @property
    def y1(self):
        return self.center_y + self.size_y * 0.5

    # ----------------------------------------------

    def add_neighbor(self, other):
        """
            Adds another LeafNode as neighbor.
            Avoids duplicate entries.
        """

        if other is self:
            return

        if other not in self.neighbors:
            self.neighbors.append(other)

    # ----------------------------------------------

    def to_dict(self):
        """
            Converts this leaf to a dictionary. 
            Dictionary can be esily used to transform to json for udp/tcp communication.
        """

        return {
            "index": int(self.index),

            "center_x": float(self.center_x),
            "center_y": float(self.center_y),
            "center_z": float(self.center_z),

            "size_x": float(self.size_x),
            "size_y": float(self.size_y),

            "depth": int(self.depth),

            "gradient_x": float(self.gradient_x),
            "gradient_y": float(self.gradient_y),

            "neighbors": [int(neighbor.index) for neighbor in self.neighbors],
        }



# --------------------------------------------------
# DIGITAL TERRAIN MODEL
# --------------------------------------------------

class Digital_Terrain_Model:
    """
    Adaptive quadtree DTM with leaf cells stored as objects.

    The full quadtree hierarchy is not stored.
    Only the final leaf cells are stored as LeafNode objects.

    Main storage:
        self.leaves: list[LeafNode]

    Optional array exports are still available:
        extract_dtm_points()
        extract_leaf_arrays()
    """

    # ----------------------------------------------

    def __init__(self):
        self.leaves = []

        logger.info("Digital_Terrain_Model initialized")

    # ----------------------------------------------

    def build_static_grid(self, points_ground_segmented_world: np.ndarray, cell_size: float):

        points = points_ground_segmented_world

        if cell_size <= 0.0:
            raise ValueError("cell_size must be greater than 0")


        # each point is seperated in grid cell
        grid_x = np.floor(points[:, 0] / cell_size).astype(np.int64)
        grid_y = np.floor(points[:, 1] / cell_size).astype(np.int64)

        # tupel of grid cell per point
        grid_coordinates = np.column_stack((grid_x, grid_y))

        # unique grid cells
        unique_cells, inverse_indices = np.unique(grid_coordinates, axis=0, return_inverse=True)

        leaves = []

        for cell_index, (cell_x, cell_y) in enumerate(unique_cells):

            # get all points per grid cell
            point_mask = inverse_indices == cell_index
            cell_points = points[point_mask]

            if len(cell_points) == 0:
                continue

            # get mean height value of cell
            height = float(np.median(cell_points[:, 2]))

            # calculate pose of grid
            center_x = (float(cell_x) + 0.5) * cell_size
            center_y = (float(cell_y) + 0.5) * cell_size

            leaf = LeafNode(
                index=len(leaves),
                cell_id=f"{int(cell_x)}_{int(cell_y)}",
                center_x=center_x,
                center_y=center_y,
                center_z=height,
                size_x=cell_size,
                size_y=cell_size,
                depth=0
            )


            leaves.append(leaf)

        self.leaves = leaves

        if len(self.leaves) == 0:
            self.clear()
            return self.leaves

        # build neighbourhood to know which grid cells are around the current cell
        self.build_leaf_neighbors()

        # based on the neighbourhood calculate the gradient
        self.compute_leaf_gradients()

        return self.leaves

    # ----------------------------------------------

    def build_quadtree(self, points: np.ndarray, max_points_per_cell: int, min_cell_size: float, max_depth: int, max_z_range: float):
        """
            Builds an adaptive quadtree DTM from ground points.

            1.) Building init stack with large quad: stack: [([0,1,2,3,4,5], 0.0, 10.0, 0.0, 10.0, depth=0)]
            2.) Subdivide stack: [
                                    ([0,4],  0.0, 5.0, 0.0, 5.0, depth=1),   # BL
                                    ([3],    5.0,10.0, 0.0, 5.0, depth=1),   # BR
                                    ([2],    0.0, 5.0, 5.0,10.0, depth=1),   # TL
                                    ([1,5],  5.0,10.0, 5.0,10.0, depth=1),   # TR 
                                ]
        """

        n_points = len(points)

        x_all = points[:, 0]
        y_all = points[:, 1]

        min_x = float(np.min(x_all))
        max_x = float(np.max(x_all))
        min_y = float(np.min(y_all))
        max_y = float(np.max(y_all))

        root_size = max(max_x - min_x, max_y - min_y)

        if root_size <= 1e-6:
            self.clear()
            return self.leaves

        # Make root cell square.
        eps = 1e-6
        max_x = min_x + root_size + eps
        max_y = min_y + root_size + eps

        root_indices = np.arange(n_points, dtype=np.int32)

        # Stack entries:
        # (indices, x0, x1, y0, y1, depth)
       
        stack = [
            (root_indices, min_x, max_x, min_y, max_y, 0)
        ]

        leaves = []

        while stack:
            indices, x0, x1, y0, y1, depth = stack.pop()

            count = len(indices)

            if count == 0:
                continue

            z_values = points[indices, 2]

            z_min = float(np.min(z_values))
            z_max = float(np.max(z_values))
            z_range = z_max - z_min

            size_x = float(x1 - x0)
            size_y = float(y1 - y0)
            node_size = max(size_x, size_y)

            should_split = (
                count > max_points_per_cell
                and node_size > min_cell_size
                and depth < max_depth
                and z_range > max_z_range
            )

            # not divide again, found leave cell
            if not should_split:
                height = float(np.median(z_values))

                center_x = 0.5 * (x0 + x1)
                center_y = 0.5 * (y0 + y1)

                index = len(leaves)

                leaf = LeafNode(
                    index=index,
                    cell_id=None,
                    center_x=center_x,
                    center_y=center_y,
                    center_z=height,
                    size_x=size_x,
                    size_y=size_y,
                    depth=depth
                )

                leaves.append(leaf)

                continue

            # dividing the points into grids
            #  y1   +-------+-------+
            #       |       |       |
            #       |  TL   |  TR   |
            #       |       |       |
            # mid_y +-------+-------+
            #       |       |       |
            #       |  BL   |  BR   |
            #       |       |       |
            #  y0   +-------+-------+
            #       x0    mid_x     x1

            mid_x = 0.5 * (x0 + x1)
            mid_y = 0.5 * (y0 + y1)

            pts = points[indices]
            px = pts[:, 0]
            py = pts[:, 1]

            mask_left = px < mid_x
            mask_bottom = py < mid_y

            mask_bl = mask_left & mask_bottom
            mask_br = (~mask_left) & mask_bottom
            mask_tl = mask_left & (~mask_bottom)
            mask_tr = (~mask_left) & (~mask_bottom)

            # Stack is LIFO. Order is not important for correctness.
            if np.any(mask_tr):
                stack.append((
                    indices[mask_tr],
                    mid_x, x1,
                    mid_y, y1,
                    depth + 1
                ))

            if np.any(mask_tl):
                stack.append((
                    indices[mask_tl],
                    x0, mid_x,
                    mid_y, y1,
                    depth + 1
                ))

            if np.any(mask_br):
                stack.append((
                    indices[mask_br],
                    mid_x, x1,
                    y0, mid_y,
                    depth + 1
                ))

            if np.any(mask_bl):
                stack.append((
                    indices[mask_bl],
                    x0, mid_x,
                    y0, mid_y,
                    depth + 1
                ))

        self.leaves = leaves

        if len(self.leaves) == 0:
            self.clear()
            return self.leaves

        # build neighbourhood to know which grid cells are around the current cell
        self.build_leaf_neighbors()

        # based on the neighbourhood calculate the gradient
        self.compute_leaf_gradients()
        
        return self.leaves


    # ----------------------------------------------

    def build_leaf_neighbors(self, eps: float = 1e-5):
        """
            Builds 4-neighborhood between adaptive quadtree leaf cells.
            Neighbor data is stored directly inside each LeafNode: leaf.neighbors = [LeafNode, LeafNode, ...]

            Two leaves are neighbors if:
                - they touch along a vertical edge and overlap in y
                - they touch along a horizontal edge and overlap in x
                - Diagonal corner contacts are ignored.

        """

        n = len(self.leaves)

        if n == 0:
            return self.leaves

        for i in range(n):
            a = self.leaves[i]

            for j in range(i + 1, n):
                b = self.leaves[j]


                touch_vertical = abs(a.x1 - b.x0) <= eps or abs(b.x1 - a.x0) <= eps
                y_overlap = min(a.y1, b.y1) > max(a.y0, b.y0) + eps # latest start < earliest ending.

                touch_horizontal = abs(a.y1 - b.y0) <= eps or abs(b.y1 - a.y0) <= eps                
                x_overlap = min(a.x1, b.x1) > max(a.x0, b.x0) + eps

            
                are_neighbors = (touch_vertical and y_overlap) or (touch_horizontal and x_overlap)

                if are_neighbors:
                    a.add_neighbor(b)
                    b.add_neighbor(a)

        return self.leaves

    # ----------------------------------------------

    def compute_leaf_gradients(self):
        """
            Computes terrain gradient for each leaf using neighboring leaf centers.

            A local plane is fitted around each leaf:
                z = a*x + b*y + c
                dz = a*dx + b*dy

            Stored values:
                leaf.gradient_x = a = dz/dx
                leaf.gradient_y = b = dz/dy
        """

        for leaf in self.leaves:
            if len(leaf.neighbors) < 2:
                leaf.gradient_x = 0.0
                leaf.gradient_y = 0.0
                continue

            samples = [leaf] + leaf.neighbors

            xs = np.array([node.center_x for node in samples], dtype=np.float32)
            ys = np.array([node.center_y for node in samples], dtype=np.float32)
            zs = np.array([node.center_z for node in samples], dtype=np.float32)

            dx = xs - leaf.center_x
            dy = ys - leaf.center_y
            dz = zs - leaf.center_z

            A = np.column_stack((dx, dy))

            try:
                # dz=dx*gx+ dy*gy
                gradient, _, _, _ = np.linalg.lstsq(A, dz, rcond=None)
                gradient_x = float(gradient[0])
                gradient_y = float(gradient[1])
            except np.linalg.LinAlgError:
                gradient_x = 0.0
                gradient_y = 0.0

            if not np.isfinite(gradient_x) or not np.isfinite(gradient_y):
                gradient_x = 0.0
                gradient_y = 0.0


            leaf.gradient_x = gradient_x
            leaf.gradient_y = gradient_y
       

        return self.leaves


    # ----------------------------------------------

    def clear(self):
        """
            Clears all cached DTM data.
        """

        self.leaves = []