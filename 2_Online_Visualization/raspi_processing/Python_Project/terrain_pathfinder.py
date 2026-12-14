# --------------------------------------------------
# IMPORTS
# --------------------------------------------------

import heapq
import logging
import math
import numpy as np

# --------------------------------------------------
# SETUP
# --------------------------------------------------

logger = logging.getLogger(__name__)


# --------------------------------------------------
# TERRAIN PATHFINDER
# --------------------------------------------------

class Terrain_Pathfinder:
    """
    Terrain pathfinder for local 360-degree downhill path search.

    Meaning:
        - is_best:
            Blue path. Best path according to the cost function.

        - is_active:
            Green path. Candidate path closest to the current LiDAR/person position.

    Recompute logic:
        - Recompute if no locked candidate set exists.
        - Recompute if active path goal is reached.
        - Recompute if current position is too far away from active path.
        - Active path can change every frame without recomputing.
        - Best path remains the same until recompute.
    """

    def __init__(self):

        self.locked_path_leaves = []
        self.locked_start_leaf = None
        self.locked_goal_leaf = None
        self.locked_path_cost = float("inf")

        self.locked_start_position = None
        self.locked_goal_position = None

        self.locked_debug_candidates = []
        self.locked_recompute_reason = None

        self.locked_active_candidate_index = None
        self.locked_active_path_leaves = []
        self.locked_active_goal_leaf = None
        self.locked_active_goal_position = None
        self.locked_active_distance_to_path = float("inf")

        logger.info("Terrain_Pathfinder initialized")

    # --------------------------------------------------

    def find_best_path_around_start(
        self,
        leaves,
        start_leaf,
        start_position,
        search_radius: float = 10.0,
        candidate_angle_step_deg: float = 60.0,
        min_goal_drop: float = 0.10,

        uphill_weight: float = 12.0,
        downhill_weight: float = 10.0,

        max_downhill_slope_weight: float = 1500.0,
        avg_downhill_slope_weight: float = 2500.0,
        max_uphill_slope_weight: float = 1000.0,
        avg_uphill_slope_weight: float = 2000.0,
        distance_score_weight: float = 0.05,

        max_goal_snap_ratio: float = 0.5,
        min_path_leaf_count: int = 2,
        min_path_distance: float = 1.0,
    ):
        """
        Searches the best downhill path around the start position.
        """

        candidates = self.generate_goal_candidates_around_position(
            position=start_position,
            radius=search_radius,
            angle_step_deg=candidate_angle_step_deg,
        )

        best_goal_leaf = None
        best_goal_position = None
        best_path = []

        best_score = float("inf")
        best_path_cost = float("inf")
        best_debug_index = None

        debug_candidates = []
        tried_goal_indices = set()

        max_goal_snap_distance = (
            max_goal_snap_ratio
            * search_radius
        )

        # --------------------------------------------------
        # DIJKSTRA ONLY ONCE
        # --------------------------------------------------

        distances, previous = self.dijkstra_from_start(
            start_leaf=start_leaf,
            uphill_weight=uphill_weight,
            downhill_weight=downhill_weight,
        )

        start_z = float(start_leaf.center_z)

        # --------------------------------------------------
        # CHECK CANDIDATES
        # --------------------------------------------------

        for candidate_index, (
            candidate_position,
            angle_rad,
        ) in enumerate(candidates):

            goal_leaf = self.find_leaf_for_position(
                leaves,
                candidate_position,
            )

            # --------------------------------------------------
            # NO GOAL LEAF
            # --------------------------------------------------

            if goal_leaf is None:

                debug_candidates.append(
                    self.make_invalid_candidate_debug(
                        candidate_index,
                        None,
                        candidate_position,
                        "no goal leaf",
                        angle_rad,
                    )
                )

                continue

            # --------------------------------------------------
            # GOAL SNAP DISTANCE
            # --------------------------------------------------

            dx = (
                float(goal_leaf.center_x)
                - float(candidate_position[0])
            )

            dy = (
                float(goal_leaf.center_y)
                - float(candidate_position[1])
            )

            goal_snap_distance = math.hypot(
                dx,
                dy,
            )

            if goal_snap_distance > max_goal_snap_distance:

                debug_candidates.append(
                    self.make_invalid_candidate_debug(
                        candidate_index,
                        goal_leaf,
                        candidate_position,
                        f"goal snapped too far: {goal_snap_distance:.2f}m",
                        angle_rad,
                    )
                )

                continue

            # --------------------------------------------------
            # GOAL IS START
            # --------------------------------------------------

            if (
                goal_leaf is start_leaf
                or goal_leaf.index == start_leaf.index
            ):

                debug_candidates.append(
                    self.make_invalid_candidate_debug(
                        candidate_index,
                        goal_leaf,
                        candidate_position,
                        "goal leaf is start leaf",
                        angle_rad,
                    )
                )

                continue

            # --------------------------------------------------
            # DUPLICATE GOAL
            # --------------------------------------------------

            if goal_leaf.index in tried_goal_indices:

                debug_candidates.append(
                    self.make_invalid_candidate_debug(
                        candidate_index,
                        goal_leaf,
                        candidate_position,
                        f"duplicate goal leaf {goal_leaf.index}",
                        angle_rad,
                    )
                )

                continue

            tried_goal_indices.add(
                goal_leaf.index
            )

            # --------------------------------------------------
            # NOT REACHABLE
            # --------------------------------------------------

            if goal_leaf.index not in distances:

                debug_candidates.append(
                    self.make_invalid_candidate_debug(
                        candidate_index,
                        goal_leaf,
                        candidate_position,
                        "no path",
                        angle_rad,
                    )
                )

                continue

            # --------------------------------------------------
            # RECONSTRUCT PATH
            # --------------------------------------------------

            path_leaves = self.reconstruct_path(
                start_leaf,
                goal_leaf,
                previous,
            )

            if len(path_leaves) < max(
                2,
                int(min_path_leaf_count),
            ):

                debug_candidates.append(
                    self.make_invalid_candidate_debug(
                        candidate_index,
                        goal_leaf,
                        candidate_position,
                        f"degenerate path: {len(path_leaves)} leaves",
                        angle_rad,
                    )
                )

                continue

            path_cost = float(
                distances[goal_leaf.index]
            )

            # --------------------------------------------------
            # PATH INFORMATION
            # --------------------------------------------------

            cost_parts = self.calculate_path_cost_parts(
                path_leaves,
                uphill_weight,
                downhill_weight,
            )

            metrics = self.calculate_path_metrics(
                path_leaves
            )

            total_distance = float(
                metrics["total_distance"]
            )

            total_downhill_drop = float(
                metrics["total_downhill_drop"]
            )

            total_uphill_climb = float(
                metrics["total_uphill_climb"]
            )

            edge_count = int(
                metrics["edge_count"]
            )

            # --------------------------------------------------
            # PATH TOO SHORT
            # --------------------------------------------------

            if (
                edge_count == 0
                or total_distance < min_path_distance
            ):

                debug_candidates.append({
                    "index": candidate_index,

                    "goal_leaf": goal_leaf,
                    "goal_position": candidate_position,

                    "path_leaves": path_leaves,

                    "total_cost": float("inf"),
                    "score": float("inf"),
                    "path_cost": path_cost,

                    "cost_parts": cost_parts,
                    "metrics": metrics,

                    "is_best": False,
                    "is_active": False,

                    "active_distance_to_path": float("inf"),

                    "valid": False,

                    "reason": (
                        f"path too short: "
                        f"{total_distance:.2f}m"
                    ),

                    "angle_deg": math.degrees(angle_rad),

                    "total_downhill_drop": total_downhill_drop,
                    "total_uphill_climb": total_uphill_climb,
                })

                continue

            # --------------------------------------------------
            # GOAL DROP
            # --------------------------------------------------

            goal_z = float(
                goal_leaf.center_z
            )

            goal_drop = (
                start_z
                - goal_z
            )

            if goal_drop < min_goal_drop:

                debug_candidates.append({
                    "index": candidate_index,

                    "goal_leaf": goal_leaf,
                    "goal_position": candidate_position,

                    "path_leaves": path_leaves,

                    "total_cost": float("inf"),
                    "score": float("inf"),
                    "path_cost": path_cost,

                    "cost_parts": cost_parts,
                    "metrics": metrics,

                    "is_best": False,
                    "is_active": False,

                    "active_distance_to_path": float("inf"),

                    "valid": False,

                    "reason": (
                        f"goal not lower enough: "
                        f"drop={goal_drop:.2f}m"
                    ),

                    "angle_deg": math.degrees(angle_rad),

                    "goal_drop": goal_drop,

                    "total_downhill_drop": total_downhill_drop,
                    "total_uphill_climb": total_uphill_climb,
                })

                continue

            # --------------------------------------------------
            # METRIC SCORE
            # --------------------------------------------------

            metric_score, metric_cost_parts = (
                self.calculate_metric_score(
                    metrics,
                    max_downhill_slope_weight,
                    avg_downhill_slope_weight,
                    max_uphill_slope_weight,
                    avg_uphill_slope_weight,
                    distance_score_weight,
                )
            )

            if not math.isfinite(
                metric_score
            ):

                debug_candidates.append(
                    self.make_invalid_candidate_debug(
                        candidate_index,
                        goal_leaf,
                        candidate_position,
                        "non finite score",
                        angle_rad,
                    )
                )

                continue

            debug_cost_parts = dict(
                metric_cost_parts
            )

            debug_cost_parts["dijkstra_uphill"] = float(
                cost_parts["uphill"]
            )

            debug_cost_parts["dijkstra_downhill"] = float(
                cost_parts["downhill"]
            )

            debug_cost_parts["dijkstra_path_cost"] = (
                path_cost
            )

            # --------------------------------------------------
            # CACHE PATH POINTS
            # --------------------------------------------------
            #
            # These are reused every frame for active path selection.
            # --------------------------------------------------

            path_points_xy = np.asarray(
                [
                    [
                        float(leaf.center_x),
                        float(leaf.center_y),
                    ]
                    for leaf in path_leaves
                ],
                dtype=np.float32,
            )

            # --------------------------------------------------
            # VALID CANDIDATE
            # --------------------------------------------------

            debug_entry = {
                "index": candidate_index,

                "goal_leaf": goal_leaf,
                "goal_position": candidate_position,

                "path_leaves": path_leaves,
                "path_points_xy": path_points_xy,

                "total_cost": metric_score,
                "score": metric_score,
                "path_cost": path_cost,

                "cost_parts": debug_cost_parts,
                "metrics": metrics,

                "is_best": False,
                "is_active": False,

                "active_distance_to_path": float("inf"),

                "valid": True,
                "reason": "ok",

                "angle_deg": math.degrees(angle_rad),

                "goal_drop": goal_drop,
                "goal_snap_distance": goal_snap_distance,

                "total_downhill_drop": total_downhill_drop,
                "total_uphill_climb": total_uphill_climb,
            }

            debug_candidates.append(
                debug_entry
            )

            # --------------------------------------------------
            # BEST
            # --------------------------------------------------

            if metric_score < best_score:

                best_score = metric_score
                best_path_cost = path_cost

                best_goal_leaf = goal_leaf

                best_goal_position = np.asarray(
                    [
                        float(goal_leaf.center_x),
                        float(goal_leaf.center_y),
                    ],
                    dtype=np.float32,
                )

                best_path = path_leaves

                best_debug_index = (
                    len(debug_candidates)
                    - 1
                )

        # --------------------------------------------------
        # MARK BEST
        # --------------------------------------------------

        if best_debug_index is not None:

            debug_candidates[
                best_debug_index
            ]["is_best"] = True

        return (
            best_goal_leaf,
            best_goal_position,
            best_path,
            best_score,
            best_path_cost,
            debug_candidates,
        )

    # --------------------------------------------------

    def update_active_candidate_from_pose(
        self,
        debug_candidates,
        current_xy,
    ):
        """
        Selects the candidate path closest to the current position.
        """

        self.locked_active_candidate_index = None
        self.locked_active_path_leaves = []
        self.locked_active_goal_leaf = None
        self.locked_active_goal_position = None

        self.locked_active_distance_to_path = float(
            "inf"
        )

        if not debug_candidates:
            return None

        best_candidate = None
        best_distance = float("inf")

        # --------------------------------------------------
        # ONE LOOP ONLY
        # --------------------------------------------------

        for candidate in debug_candidates:

            candidate["is_active"] = False

            candidate[
                "active_distance_to_path"
            ] = float("inf")

            if not candidate.get(
                "valid",
                False,
            ):
                continue

            path_points_xy = candidate.get(
                "path_points_xy"
            )

            if (
                path_points_xy is None
                or len(path_points_xy) < 2
            ):
                continue

            distance = (
                self.distance_to_path_points_xy(
                    current_xy,
                    path_points_xy,
                )
            )

            candidate[
                "active_distance_to_path"
            ] = distance

            if distance < best_distance:

                best_distance = distance
                best_candidate = candidate

        # --------------------------------------------------
        # NO ACTIVE CANDIDATE
        # --------------------------------------------------

        if best_candidate is None:
            return None

        # --------------------------------------------------
        # SAVE ACTIVE CANDIDATE
        # --------------------------------------------------

        best_candidate["is_active"] = True

        goal_leaf = best_candidate[
            "goal_leaf"
        ]

        path_leaves = best_candidate[
            "path_leaves"
        ]

        self.locked_active_candidate_index = int(
            best_candidate["index"]
        )

        self.locked_active_path_leaves = (
            path_leaves
        )

        self.locked_active_goal_leaf = (
            goal_leaf
        )

        self.locked_active_distance_to_path = (
            best_distance
        )

        if goal_leaf is not None:

            self.locked_active_goal_position = np.asarray(
                [
                    float(goal_leaf.center_x),
                    float(goal_leaf.center_y),
                ],
                dtype=np.float32,
            )

        return best_candidate

    # --------------------------------------------------

    def best_goal_reached(
        self,
        current_xy,
        goal_refresh_distance,
    ):

        if self.locked_goal_position is None:
            return False, float("inf")

        dx = (
            float(self.locked_goal_position[0])
            - float(current_xy[0])
        )

        dy = (
            float(self.locked_goal_position[1])
            - float(current_xy[1])
        )

        distance = math.hypot(
            dx,
            dy,
        )

        return (
            distance <= goal_refresh_distance,
            distance,
        )

    # --------------------------------------------------

    def active_goal_reached(
        self,
        current_xy,
        goal_refresh_distance,
    ):

        if self.locked_active_goal_position is None:
            return False, float("inf")

        dx = (
            float(self.locked_active_goal_position[0])
            - float(current_xy[0])
        )

        dy = (
            float(self.locked_active_goal_position[1])
            - float(current_xy[1])
        )

        distance = math.hypot(
            dx,
            dy,
        )

        return (
            distance <= goal_refresh_distance,
            distance,
        )

    # --------------------------------------------------

    def generate_goal_candidates_around_position(
        self,
        position,
        radius=10.0,
        angle_step_deg=60.0,
    ):

        p = np.asarray(
            position,
            dtype=np.float32,
        ).reshape(-1)

        if len(p) < 2:
            raise ValueError(
                "position must contain at least x and y"
            )

        if radius <= 0.0:
            radius = 1.0

        if angle_step_deg <= 0.0:
            angle_step_deg = 60.0

        x = float(p[0])
        y = float(p[1])

        candidates = []

        angle_deg = 0.0

        while angle_deg < 360.0:

            angle_rad = math.radians(
                angle_deg
            )

            candidate_position = np.asarray(
                [
                    x + math.cos(angle_rad) * radius,
                    y + math.sin(angle_rad) * radius,
                ],
                dtype=np.float32,
            )

            candidates.append(
                (
                    candidate_position,
                    angle_rad,
                )
            )

            angle_deg += angle_step_deg

        return candidates

    # --------------------------------------------------

    def dijkstra_from_start(
        self,
        start_leaf,
        uphill_weight=12.0,
        downhill_weight=10.0,
    ):

        if start_leaf is None:
            return {}, {}

        distances = {
            start_leaf.index: 0.0
        }

        previous = {}
        visited = set()

        heap = [
            (
                0.0,
                start_leaf.index,
                start_leaf,
            )
        ]

        while heap:

            current_cost, _, current = (
                heapq.heappop(heap)
            )

            if current.index in visited:
                continue

            visited.add(
                current.index
            )

            for neighbor in current.neighbors:

                if neighbor.index in visited:
                    continue

                edge_cost = self.transition_cost(
                    current,
                    neighbor,
                    uphill_weight,
                    downhill_weight,
                )

                if not math.isfinite(
                    edge_cost
                ):
                    continue

                new_cost = (
                    current_cost
                    + edge_cost
                )

                old_cost = distances.get(
                    neighbor.index,
                    float("inf"),
                )

                if new_cost < old_cost:

                    distances[
                        neighbor.index
                    ] = new_cost

                    previous[
                        neighbor.index
                    ] = current

                    heapq.heappush(
                        heap,
                        (
                            new_cost,
                            neighbor.index,
                            neighbor,
                        ),
                    )

        return (
            distances,
            previous,
        )

    # --------------------------------------------------

    def transition_cost(
        self,
        a,
        b,
        uphill_weight=12.0,
        downhill_weight=10.0,
    ):
        """
        Calculates transition cost directly without creating a dictionary.
        """

        dx = (
            float(b.center_x)
            - float(a.center_x)
        )

        dy = (
            float(b.center_y)
            - float(a.center_y)
        )

        horizontal_distance = math.hypot(
            dx,
            dy,
        )

        if horizontal_distance <= 1e-6:
            return float("inf")

        dz = (
            float(b.center_z)
            - float(a.center_z)
        )

        signed_slope = (
            dz
            / horizontal_distance
        )

        if signed_slope >= 0.0:

            return (
                uphill_weight
                * signed_slope
            )

        return (
            downhill_weight
            * (-signed_slope)
        )

    # --------------------------------------------------

    def transition_cost_parts(
        self,
        a,
        b,
        uphill_weight=12.0,
        downhill_weight=10.0,
    ):

        dx = (
            float(b.center_x)
            - float(a.center_x)
        )

        dy = (
            float(b.center_y)
            - float(a.center_y)
        )

        horizontal_distance = math.hypot(
            dx,
            dy,
        )

        if horizontal_distance <= 1e-6:

            return {
                "uphill": float("inf"),
                "downhill": float("inf"),
            }

        dz = (
            float(b.center_z)
            - float(a.center_z)
        )

        signed_slope = (
            dz
            / horizontal_distance
        )

        uphill_slope = max(
            signed_slope,
            0.0,
        )

        downhill_slope = max(
            -signed_slope,
            0.0,
        )

        return {
            "uphill": uphill_weight * uphill_slope,
            "downhill": downhill_weight * downhill_slope,
        }

    # --------------------------------------------------

    def calculate_path_cost_parts(
        self,
        path,
        uphill_weight=12.0,
        downhill_weight=10.0,
    ):

        total_parts = {
            "uphill": 0.0,
            "downhill": 0.0,
        }

        if path is None or len(path) < 2:
            return total_parts

        for i in range(
            len(path) - 1
        ):

            parts = self.transition_cost_parts(
                path[i],
                path[i + 1],
                uphill_weight,
                downhill_weight,
            )

            total_parts["uphill"] += (
                parts["uphill"]
            )

            total_parts["downhill"] += (
                parts["downhill"]
            )

        return total_parts

    # --------------------------------------------------

    def calculate_path_metrics(
        self,
        path,
    ):

        metrics = {
            "total_distance": 0.0,

            "max_abs_slope": 0.0,
            "avg_abs_slope": 0.0,

            "max_downhill_slope": 0.0,
            "avg_downhill_slope": 0.0,

            "max_uphill_slope": 0.0,
            "avg_uphill_slope": 0.0,

            "total_downhill_drop": 0.0,
            "total_uphill_climb": 0.0,

            "edge_count": 0,
        }

        if path is None or len(path) < 2:
            return metrics

        total_distance = 0.0

        abs_slope_distance_sum = 0.0
        downhill_slope_distance_sum = 0.0
        uphill_slope_distance_sum = 0.0

        max_abs_slope = 0.0
        max_downhill_slope = 0.0
        max_uphill_slope = 0.0

        total_downhill_drop = 0.0
        total_uphill_climb = 0.0

        edge_count = 0

        for i in range(
            len(path) - 1
        ):

            a = path[i]
            b = path[i + 1]

            dx = (
                float(b.center_x)
                - float(a.center_x)
            )

            dy = (
                float(b.center_y)
                - float(a.center_y)
            )

            horizontal_distance = math.hypot(
                dx,
                dy,
            )

            if horizontal_distance <= 1e-6:
                continue

            dz = (
                float(b.center_z)
                - float(a.center_z)
            )

            signed_slope = (
                dz
                / horizontal_distance
            )

            abs_slope = abs(
                signed_slope
            )

            uphill_slope = max(
                signed_slope,
                0.0,
            )

            downhill_slope = max(
                -signed_slope,
                0.0,
            )

            total_distance += horizontal_distance

            abs_slope_distance_sum += (
                abs_slope
                * horizontal_distance
            )

            uphill_slope_distance_sum += (
                uphill_slope
                * horizontal_distance
            )

            downhill_slope_distance_sum += (
                downhill_slope
                * horizontal_distance
            )

            max_abs_slope = max(
                max_abs_slope,
                abs_slope,
            )

            max_uphill_slope = max(
                max_uphill_slope,
                uphill_slope,
            )

            max_downhill_slope = max(
                max_downhill_slope,
                downhill_slope,
            )

            if dz > 0.0:
                total_uphill_climb += dz

            else:
                total_downhill_drop += -dz

            edge_count += 1

        if total_distance > 1e-6:

            avg_abs_slope = (
                abs_slope_distance_sum
                / total_distance
            )

            avg_uphill_slope = (
                uphill_slope_distance_sum
                / total_distance
            )

            avg_downhill_slope = (
                downhill_slope_distance_sum
                / total_distance
            )

        else:

            avg_abs_slope = 0.0
            avg_uphill_slope = 0.0
            avg_downhill_slope = 0.0

        metrics["total_distance"] = total_distance

        metrics["max_abs_slope"] = max_abs_slope
        metrics["avg_abs_slope"] = avg_abs_slope

        metrics["max_downhill_slope"] = (
            max_downhill_slope
        )

        metrics["avg_downhill_slope"] = (
            avg_downhill_slope
        )

        metrics["max_uphill_slope"] = (
            max_uphill_slope
        )

        metrics["avg_uphill_slope"] = (
            avg_uphill_slope
        )

        metrics["total_downhill_drop"] = (
            total_downhill_drop
        )

        metrics["total_uphill_climb"] = (
            total_uphill_climb
        )

        metrics["edge_count"] = edge_count

        return metrics

    # --------------------------------------------------

    def calculate_metric_score(
        self,
        metrics,
        max_downhill_slope_weight=1500.0,
        avg_downhill_slope_weight=2500.0,
        max_uphill_slope_weight=1000.0,
        avg_uphill_slope_weight=2000.0,
        distance_score_weight=0.05,
    ):

        cost_parts = {
            "max_downhill":
                max_downhill_slope_weight
                * metrics["max_downhill_slope"],

            "avg_downhill":
                avg_downhill_slope_weight
                * metrics["avg_downhill_slope"],

            "max_uphill":
                max_uphill_slope_weight
                * metrics["max_uphill_slope"],

            "avg_uphill":
                avg_uphill_slope_weight
                * metrics["avg_uphill_slope"],

            "distance":
                distance_score_weight
                * metrics["total_distance"],
        }

        score = sum(
            cost_parts.values()
        )

        return (
            float(score),
            cost_parts,
        )

    # --------------------------------------------------

    def make_invalid_candidate_debug(
        self,
        candidate_index,
        goal_leaf,
        candidate_position,
        reason,
        angle_rad,
    ):

        return {
            "index": candidate_index,

            "goal_leaf": goal_leaf,
            "goal_position": candidate_position,

            "path_leaves": [],

            "total_cost": float("inf"),
            "score": float("inf"),
            "path_cost": float("inf"),

            "cost_parts": {},
            "metrics": {},

            "is_best": False,
            "is_active": False,

            "active_distance_to_path": float("inf"),

            "valid": False,
            "reason": reason,

            "angle_deg": math.degrees(
                angle_rad
            ),
        }

    # --------------------------------------------------

    def find_start_position(
        self,
        pose,
        orientation=None,
        forward_distance=0.0,
    ):

        pose = np.asarray(
            pose,
            dtype=np.float32,
        ).reshape(-1)

        if len(pose) < 2:
            raise ValueError(
                "pose must contain at least x and y"
            )

        if (
            orientation is None
            or forward_distance <= 0.0
        ):

            return np.asarray(
                [
                    float(pose[0]),
                    float(pose[1]),
                ],
                dtype=np.float32,
            )

        forward = (
            self.quaternion_to_forward_vector_xy(
                orientation
            )
        )

        return np.asarray(
            [
                float(pose[0])
                + float(forward[0])
                * forward_distance,

                float(pose[1])
                + float(forward[1])
                * forward_distance,
            ],
            dtype=np.float32,
        )

    # --------------------------------------------------

    def find_leaf_for_position(
        self,
        leaves,
        position,
    ):

        if not leaves:
            return None

        x = float(
            position[0]
        )

        y = float(
            position[1]
        )

        for leaf in leaves:

            if (
                leaf.x0 <= x <= leaf.x1
                and leaf.y0 <= y <= leaf.y1
            ):
                return leaf

        return self.find_closest_leaf_to_position(
            leaves,
            position,
        )

    # --------------------------------------------------

    def find_closest_leaf_to_position(
        self,
        leaves,
        position,
    ):

        if not leaves:
            return None

        x = float(
            position[0]
        )

        y = float(
            position[1]
        )

        best_leaf = None
        best_dist_sq = float("inf")

        for leaf in leaves:

            dx = (
                float(leaf.center_x)
                - x
            )

            dy = (
                float(leaf.center_y)
                - y
            )

            dist_sq = (
                dx * dx
                + dy * dy
            )

            if dist_sq < best_dist_sq:

                best_dist_sq = dist_sq
                best_leaf = leaf

        return best_leaf

    # --------------------------------------------------

    def reconstruct_path(
        self,
        start_leaf,
        goal_leaf,
        previous,
    ):

        path = []
        current = goal_leaf

        while current is not None:

            path.append(
                current
            )

            if current is start_leaf:
                break

            current = previous.get(
                current.index
            )

        path.reverse()

        if (
            len(path) == 0
            or path[0] is not start_leaf
        ):
            return []

        return path

    # --------------------------------------------------
    # FAST DISTANCE TO CACHED PATH POINTS
    # --------------------------------------------------

    def distance_to_path_points_xy(
        self,
        position_xy,
        path_points,
    ):

        if (
            path_points is None
            or len(path_points) == 0
        ):
            return float("inf")

        px = float(
            position_xy[0]
        )

        py = float(
            position_xy[1]
        )

        best_dist_sq = float("inf")

        for i in range(
            len(path_points) - 1
        ):

            ax = float(
                path_points[i, 0]
            )

            ay = float(
                path_points[i, 1]
            )

            bx = float(
                path_points[i + 1, 0]
            )

            by = float(
                path_points[i + 1, 1]
            )

            ab_x = bx - ax
            ab_y = by - ay

            ab_len_sq = (
                ab_x * ab_x
                + ab_y * ab_y
            )

            if ab_len_sq <= 1e-8:

                dx = px - ax
                dy = py - ay

                dist_sq = (
                    dx * dx
                    + dy * dy
                )

            else:

                t = (
                    (px - ax) * ab_x
                    + (py - ay) * ab_y
                ) / ab_len_sq

                t = max(
                    0.0,
                    min(
                        1.0,
                        t,
                    ),
                )

                projection_x = (
                    ax
                    + t * ab_x
                )

                projection_y = (
                    ay
                    + t * ab_y
                )

                dx = (
                    px
                    - projection_x
                )

                dy = (
                    py
                    - projection_y
                )

                dist_sq = (
                    dx * dx
                    + dy * dy
                )

            if dist_sq < best_dist_sq:
                best_dist_sq = dist_sq

        return math.sqrt(
            best_dist_sq
        )

    # --------------------------------------------------

    def distance_to_path_xy(
        self,
        position_xy,
        path_leaves,
    ):

        if not path_leaves:
            return float("inf")

        path_points = np.asarray(
            [
                [
                    float(leaf.center_x),
                    float(leaf.center_y),
                ]
                for leaf in path_leaves
            ],
            dtype=np.float32,
        )

        if len(path_points) == 1:

            return math.hypot(
                float(position_xy[0])
                - float(path_points[0, 0]),

                float(position_xy[1])
                - float(path_points[0, 1]),
            )

        return self.distance_to_path_points_xy(
            position_xy,
            path_points,
        )

    # --------------------------------------------------

    def quaternion_to_forward_vector_xy(
        self,
        orientation,
    ):

        yaw = self.quaternion_xyzw_to_yaw(
            orientation
        )

        return np.asarray(
            [
                math.cos(yaw),
                math.sin(yaw),
            ],
            dtype=np.float32,
        )

    # --------------------------------------------------

    def quaternion_xyzw_to_yaw(
        self,
        orientation,
    ):

        q = np.asarray(
            orientation,
            dtype=np.float32,
        ).reshape(-1)

        if len(q) != 4:
            raise ValueError(
                "orientation must be quaternion [x, y, z, w]"
            )

        qx = float(q[0])
        qy = float(q[1])
        qz = float(q[2])
        qw = float(q[3])

        siny_cosp = 2.0 * (
            qw * qz
            + qx * qy
        )

        cosy_cosp = 1.0 - 2.0 * (
            qy * qy
            + qz * qz
        )

        return math.atan2(
            siny_cosp,
            cosy_cosp,
        )

    # --------------------------------------------------
    # STABLE PATH
    # --------------------------------------------------

    def get_stable_path(
        self,
        leaves,
        pose,
        orientation,
        start_forward_distance,
        search_radius,
        candidate_angle_step_deg,
        goal_refresh_distance,
        path_deviation_threshold,
        min_goal_drop,

        uphill_weight,
        downhill_weight,

        max_downhill_slope_weight,
        avg_downhill_slope_weight,
        max_uphill_slope_weight,
        avg_uphill_slope_weight,
        distance_score_weight,
    ):

        current_xy = pose[:2]

        should_recompute = False
        recompute_reason = None
        next_start_position = None

        # --------------------------------------------------
        # NEED INITIAL RECOMPUTE
        # --------------------------------------------------

        if not self.locked_debug_candidates:

            should_recompute = True
            recompute_reason = "no locked candidates"

        elif (
            self.locked_start_leaf is None
            or self.locked_goal_leaf is None
        ):

            should_recompute = True
            recompute_reason = "no locked best start/goal"

        elif len(self.locked_path_leaves) < 2:

            should_recompute = True
            recompute_reason = "no locked best path"

        # --------------------------------------------------
        # BEST GOAL REACHED
        # --------------------------------------------------

        if not should_recompute:

            reached, distance = (
                self.best_goal_reached(
                    current_xy,
                    goal_refresh_distance,
                )
            )

            if reached:

                should_recompute = True

                recompute_reason = (
                    f"best goal reached: "
                    f"{distance:.2f}m"
                )

                next_start_position = (
                    self.locked_goal_position
                )

        # --------------------------------------------------
        # TOO FAR FROM BEST PATH
        # --------------------------------------------------

        if not should_recompute:

            distance = self.distance_to_path_xy(
                current_xy,
                self.locked_path_leaves,
            )

            if distance >= path_deviation_threshold:

                should_recompute = True

                recompute_reason = (
                    f"too far from best path: "
                    f"{distance:.2f}m"
                )

        # --------------------------------------------------
        # UPDATE ACTIVE PATH
        # --------------------------------------------------

        if not should_recompute:

            active_candidate = (
                self.update_active_candidate_from_pose(
                    self.locked_debug_candidates,
                    current_xy,
                )
            )

            if active_candidate is None:

                should_recompute = True
                recompute_reason = (
                    "no active candidate found"
                )

        # --------------------------------------------------
        # ACTIVE GOAL REACHED
        # --------------------------------------------------

        if not should_recompute:

            reached, distance = (
                self.active_goal_reached(
                    current_xy,
                    goal_refresh_distance,
                )
            )

            if reached:

                should_recompute = True

                recompute_reason = (
                    f"active goal reached: "
                    f"{distance:.2f}m"
                )

                next_start_position = (
                    self.locked_active_goal_position
                )

        # --------------------------------------------------
        # TOO FAR FROM ACTIVE PATH
        # --------------------------------------------------

        if not should_recompute:

            if (
                self.locked_active_distance_to_path
                >= path_deviation_threshold
            ):

                should_recompute = True

                recompute_reason = (
                    f"too far from active path: "
                    f"{self.locked_active_distance_to_path:.2f}m"
                )

        # --------------------------------------------------
        # REUSE
        # --------------------------------------------------

        if not should_recompute:

            return (
                self.locked_start_leaf,
                self.locked_goal_leaf,
                self.locked_path_leaves,
                self.locked_path_cost,
                self.locked_debug_candidates,
            )

        # --------------------------------------------------
        # NEW START
        # --------------------------------------------------

        start_leaf = None
        start_position = None

        if next_start_position is not None:

            start_position = np.asarray(
                next_start_position,
                dtype=np.float32,
            )[:2]

            start_leaf = self.find_leaf_for_position(
                leaves,
                start_position,
            )

        if start_leaf is None:

            start_position = self.find_start_position(
                pose,
                orientation,
                start_forward_distance,
            )

            start_leaf = self.find_leaf_for_position(
                leaves,
                start_position,
            )

        if start_leaf is None:

            return (
                self.locked_start_leaf,
                self.locked_goal_leaf,
                self.locked_path_leaves,
                self.locked_path_cost,
                self.locked_debug_candidates,
            )

        # --------------------------------------------------
        # RECOMPUTE
        # --------------------------------------------------

        (
            best_goal_leaf,
            best_goal_position,
            best_path,
            best_score,
            best_path_cost,
            debug_candidates,
        ) = self.find_best_path_around_start(
            leaves,
            start_leaf,
            start_position,
            search_radius,
            candidate_angle_step_deg,
            min_goal_drop,
            uphill_weight,
            downhill_weight,
            max_downhill_slope_weight,
            avg_downhill_slope_weight,
            max_uphill_slope_weight,
            avg_uphill_slope_weight,
            distance_score_weight,
        )

        if (
            best_goal_leaf is None
            or len(best_path) < 2
        ):

            return (
                self.locked_start_leaf,
                self.locked_goal_leaf,
                self.locked_path_leaves,
                self.locked_path_cost,
                self.locked_debug_candidates,
            )

        # --------------------------------------------------
        # LOCK NEW BEST PATH
        # --------------------------------------------------

        self.locked_start_leaf = start_leaf
        self.locked_goal_leaf = best_goal_leaf

        self.locked_path_leaves = best_path
        self.locked_path_cost = best_path_cost

        self.locked_start_position = np.asarray(
            [
                float(start_leaf.center_x),
                float(start_leaf.center_y),
            ],
            dtype=np.float32,
        )

        self.locked_goal_position = np.asarray(
            [
                float(best_goal_leaf.center_x),
                float(best_goal_leaf.center_y),
            ],
            dtype=np.float32,
        )

        # --------------------------------------------------
        # STORE RECOMPUTE INFORMATION
        # --------------------------------------------------

        for candidate in debug_candidates:

            candidate["locked_debug"] = True
            candidate["recompute_reason"] = recompute_reason

            candidate[
                "used_active_goal_as_start"
            ] = bool(
                next_start_position is not None
            )

            candidate["is_active"] = False

            candidate[
                "active_distance_to_path"
            ] = float("inf")

        self.locked_debug_candidates = (
            debug_candidates
        )

        self.locked_recompute_reason = (
            recompute_reason
        )

        # --------------------------------------------------
        # SELECT INITIAL ACTIVE PATH
        # --------------------------------------------------

        self.update_active_candidate_from_pose(
            self.locked_debug_candidates,
            current_xy,
        )

        return (
            self.locked_start_leaf,
            self.locked_goal_leaf,
            self.locked_path_leaves,
            self.locked_path_cost,
            self.locked_debug_candidates,
        )