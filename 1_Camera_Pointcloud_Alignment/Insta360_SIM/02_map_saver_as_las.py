"""
MapSaver – ROS2 Laser Map Export zu LAS
= einfacher Subscriber auf ein ROS2 Topic

Beschreibung:
-------------
Dieses Script abonniert das ROS2 Topic `/Laser_map`, welches von FastLIO
veröffentlicht wird, und speichert beim Beenden die zuletzt empfangene
vollständige Punktwolke als .las-Datei.

Zusätzlich wird nach dem Beenden ein Open3D-Viewer geöffnet, um die zuletzt
empfangene Map direkt zu visualisieren.

Wichtige Eigenschaft:
FastLIO publiziert bei jeder Nachricht die komplette Karte (nicht nur Updates).
Daher wird intern immer nur die zuletzt empfangene Map gespeichert.

Ablauf:
-------
1. Script starten
2. FastLIO + RViz starten
3. ROS2 Bag (IMU + PointCloud) starten der reg Punktwolke -> (./Mid360_SIM/mid360_bag), wenn nicht dort erstellen laut README.md
4. Map wird kontinuierlich aktualisiert
5. Beim Beenden (Ctrl+C) wird:
   - die Map als .las gespeichert
   - anschließend die Punktwolke in einem Viewer angezeigt
"""

import numpy as np
import laspy
import open3d as o3d
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2


# ==============================
# KONFIGURATION
# ==============================

# ROS2 Topic, auf dem die Map veröffentlicht wird
LASER_MAP_TOPIC = "/Laser_map"

# Zielpfad für die gespeicherte LAS-Datei
OUTPUT_MAP_PATH = "/home/jakoblesny/Documents/Bachelorarbeit/outdoar/ar-visualization-pipeline/1_Camera_Pointcloud_Alignment/Insta360_SIM/OUTPUT/laser_map.las"


# ==============================
# HILFSFUNKTIONEN
# ==============================

def read_xyz_points_from_cloud(msg: PointCloud2) -> np.ndarray:
    """
    Extrahiert XYZ-Punkte aus einer ROS2 PointCloud2 Nachricht.

    Parameter:
    ----------
    msg : PointCloud2
        Eingehende ROS2 Punktwolke.

    Rückgabe:
    ---------
    np.ndarray
        Array der Form (N, 3) mit XYZ-Koordinaten.

    Details:
    --------
    - Entfernt automatisch NaN-Werte
    - Unterstützt unterschiedliche interne Datenformate:
        * strukturierte Arrays (p["x"])
        * Tuple-Zugriff (p[0])
    """

    points_iter = pc2.read_points(
        msg,
        field_names=("x", "y", "z"),
        skip_nans=True
    )

    # Iterator in Liste umwandeln, damit die Punkte mehrfach verarbeitet werden können
    points_list = list(points_iter)

    # Falls keine Punkte vorhanden sind, leeres Array zurückgeben
    if len(points_list) == 0:
        return np.empty((0, 3), dtype=np.float32)

    first = points_list[0]

    # Strukturierte Punktdaten
    if hasattr(first, "dtype") and getattr(first.dtype, "names", None) is not None:
        points = np.array(
            [[p["x"], p["y"], p["z"]] for p in points_list],
            dtype=np.float32
        )
    else:
        # Normale Tuple-/Listenstruktur
        points = np.array(
            [(p[0], p[1], p[2]) for p in points_list],
            dtype=np.float32
        )

    return points


def show_pointcloud_viewer(points: np.ndarray):
    """
    Zeigt eine Punktwolke mit Open3D an.

    Parameter:
    ----------
    points : np.ndarray
        Array der Form (N, 3) mit XYZ-Koordinaten.
    """

    if len(points) == 0:
        print("Keine Punkte vorhanden – Viewer wird nicht geöffnet.")
        return

    # Open3D erwartet float64
    points = points.astype(np.float64)

    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points)

    print(f"Viewer startet mit {len(points)} Punkten ...")

    # Optional: Koordinatensystem zur Orientierung hinzufügen
    coordinate_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=1.0)

    o3d.visualization.draw_geometries(
        [pcd, coordinate_frame],
        window_name="Laser Map Viewer",
        width=1280,
        height=720
    )


# ==============================
# ROS2 NODE
# ==============================

class MapSaver(Node):
    """
    ROS2 Node zum Empfangen und Speichern einer Punktwolken-Map.
    """

    def __init__(self):
        """
        Initialisiert den Node und erstellt die Subscription.
        """
        super().__init__("map_saver")

        # Speichert immer die zuletzt empfangene Punktwolke
        self.latest_points = np.empty((0, 3), dtype=np.float32)

        # Subscription auf das Laser Map Topic
        self.subscription = self.create_subscription(
            PointCloud2,
            LASER_MAP_TOPIC,
            self.callback,
            10
        )

        self.get_logger().info(f"Warte auf Topic: {LASER_MAP_TOPIC}")

    def callback(self, msg: PointCloud2):
        """
        Callback-Funktion für eingehende PointCloud2 Nachrichten.

        Wird bei jeder neuen Map aufgerufen.
        Da FastLIO immer die vollständige Map publiziert, wird die alte Map
        komplett durch die neue ersetzt.
        """

        points = read_xyz_points_from_cloud(msg)

        # Falls keine gültigen Punkte vorhanden sind, ignorieren
        if len(points) == 0:
            return

        # Immer die letzte vollständige Map speichern
        self.latest_points = points

        self.get_logger().info(
            f"Map Update empfangen: {len(points)} Punkte"
        )

    def save_map(self):
        """
        Speichert die zuletzt empfangene Map als .las Datei.

        Rückgabe:
        ---------
        bool
            True, wenn erfolgreich gespeichert wurde, sonst False.
        """

        if len(self.latest_points) == 0:
            self.get_logger().warn("Keine Map empfangen – nichts gespeichert.")
            return False

        points = self.latest_points.astype(np.float64)

        # LAS Header konfigurieren
        header = laspy.LasHeader(point_format=3, version="1.2")

        # Maßstab: 1 Einheit = 1 mm
        header.x_scale = 0.001
        header.y_scale = 0.001
        header.z_scale = 0.001

        # LAS-Daten anlegen
        las = laspy.LasData(header)
        las.x = points[:, 0]
        las.y = points[:, 1]
        las.z = points[:, 2]

        # Datei schreiben
        las.write(OUTPUT_MAP_PATH)

        self.get_logger().info(
            f"Map gespeichert: {OUTPUT_MAP_PATH} ({len(points)} Punkte)"
        )

        return True


# ==============================
# MAIN
# ==============================

def main():
    """
    Einstiegspunkt des Programms.
    Initialisiert ROS2, startet den Subscriber und öffnet beim Beenden
    zusätzlich einen Viewer für die zuletzt empfangene Punktwolke.
    """

    rclpy.init()
    node = MapSaver()

    try:
        # ROS2 Event Loop
        rclpy.spin(node)

    except KeyboardInterrupt:
        print("\nCtrl+C erkannt – beende und speichere letzte Map ...")

    finally:
        # Kopie der Punkte sichern, bevor der Node zerstört wird
        final_points = node.latest_points.copy()

        # Map speichern
        node.save_map()

        # ROS2 sauber beenden
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

        # Nach dem Shutdown Viewer öffnen
        if len(final_points) > 0:
            show_pointcloud_viewer(final_points)
        else:
            print("Keine empfangene Map vorhanden – Viewer wird nicht geöffnet.")


# ==============================
# SCRIPT START
# ==============================

if __name__ == "__main__":
    main()