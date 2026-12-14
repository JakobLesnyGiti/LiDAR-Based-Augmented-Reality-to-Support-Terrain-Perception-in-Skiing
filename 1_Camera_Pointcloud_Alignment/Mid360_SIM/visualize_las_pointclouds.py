"""
This script is used to visualize the registered Pointclouds 

1. Prerequisites: 
    - Pointclouds in las format in the folder './Mid360_SIM/OUTPUT_Pointclouds'
    - CREATE THE Pointcloud:
        - See: "./Mid360_SIM/README.md" for more information or run the script 'create_automated_pointclouds.py'
    - adjust paths in the script

2. Run:
    cd "/home/jakoblesny/Documents/Bachelorarbeit/outdoar/ar-visualization-pipeline/1_Camera_Pointcloud_Alignment/Mid360_SIM"
    python3 visualize_las_pointclouds.py

"""

from __future__ import annotations

from pathlib import Path
import re

import laspy
import numpy as np
import open3d as o3d


# ============================================================
# KONFIGURATION
# ============================================================

OUTPUT_DIR = Path(
    "/home/jakoblesny/Documents/Bachelorarbeit/outdoar/ar-visualization-pipeline/1_Camera_Pointcloud_Alignment/Mid360_SIM/OUTPUT_Pointclouds"
)


# ============================================================
# HELPERS
# ============================================================

def natural_sort_key(path: Path):
    parts = re.split(r"(\d+)", path.name)
    return [int(p) if p.isdigit() else p.lower() for p in parts]


def main():
    if not OUTPUT_DIR.exists():
        raise FileNotFoundError(f"Output folder not found: {OUTPUT_DIR}")

    las_files = sorted(OUTPUT_DIR.glob("*.las"), key=natural_sort_key)

    if not las_files:
        print(f"No .las files found in: {OUTPUT_DIR}")
        return

    print(f"Found {len(las_files)} LAS files.\n")

    for i, las_file in enumerate(las_files, start=1):
        print(f"[{i}/{len(las_files)}] Opening: {las_file.name}")

        las = laspy.read(las_file)
        points = np.column_stack((las.x, las.y, las.z)).astype(np.float64)

        if len(points) == 0:
            print(f"[WARNING] No points in {las_file.name}")
            continue

        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points)

        coordinate_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=1.0)

        o3d.visualization.draw_geometries(
            [pcd, coordinate_frame],
            window_name=f"{i}/{len(las_files)} - {las_file.name}",
            width=1280,
            height=720
        )

        print(f"[INFO] Closed: {las_file.name}\n")


if __name__ == "__main__":
    main()