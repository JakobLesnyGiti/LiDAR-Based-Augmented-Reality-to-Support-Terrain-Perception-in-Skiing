# Gradient Visualization on Perspective-Projected Point Clouds
This document describes the workflow for transforming the point cloud captured by the Mid360 into a perspective view derived from the Insta360 footage and subsequent defishing process. Based on this perspective projection, different types of gradient visualizations can be applied, including 2D gradient overlays directly on the image plane as well as 3D gradient arrows.

![Coordinate System Transformation](images_results/fusion.png)


# Table of Contents
- [Gradient Visualization on Perspective-Projected Point Clouds](#gradient-visualization-on-perspective-projected-point-clouds)
- [Table of Contents](#table-of-contents)
- [1 Pointcloud and Videoframe Fusion Pipeline](#1-pointcloud-and-videoframe-fusion-pipeline)
  - [1.1 Extrinsic Calibration between LiDAR and Camera](#11-extrinsic-calibration-between-lidar-and-camera)
    - [1.1.1 Visualization](#111-visualization)
    - [1.1.2 Constructing the Transformation Matrix \[R|t\]L→C](#112-constructing-the-transformation-matrix-rtlc)
        - [1.1.2.1 Translation \[t\]L→C](#1121-translation-tlc)
        - [1.1.2.2 Rotation \[R\]L→C](#1122-rotation-rlc)
        - [1.1.2.3 Final Transformation Matrix: Rotation + Translation](#1123-final-transformation-matrix-rotation--translation)
  - [1.2 Temporal Synchronization of LiDAR and Video Recordings](#12-temporal-synchronization-of-lidar-and-video-recordings)
    - [1.2.1 Required Data](#121-required-data)
    - [1.2.2 Synchronization of the Recordings](#122-synchronization-of-the-recordings)
    - [1.2.3 Results of Sync](#123-results-of-sync)
  - [1.3 Pose and Orientation Estimation](#13-pose-and-orientation-estimation)
    - [Required Data / Topic Messages in the Bag](#required-data--topic-messages-in-the-bag)
    - [Procedure](#procedure)
  - [1.4 Transformation Fusion](#14-transformation-fusion)
    - [1.4.1 Setup](#141-setup)
    - [1.4.2 Transformation World to Lidar with previously computed Pose Estimation](#142-transformation-world-to-lidar-with-previously-computed-pose-estimation)
    - [1.4.3  Transformationchain from LiDAR to Camera](#143--transformationchain-from-lidar-to-camera)
    - [1.4.4 Projection of the Registered Points in the Camera Frame onto the Equirectangular Video](#144-projection-of-the-registered-points-in-the-camera-frame-onto-the-equirectangular-video)
  - [1.5 Rendering and Perspective Video Export](#15-rendering-and-perspective-video-export)
    - [1.5.1 First Option when using `pose_transform_project_v1.py`](#151-first-option-when-using-pose_transform_project_v1py)
    - [1.5.2 Second Option  when using `pose_transform_project_v2.py`](#152-second-option--when-using-pose_transform_project_v2py)
  - [1.6 Results of the Fusion Pipeline](#16-results-of-the-fusion-pipeline)
    - [1.6.1 Point Cloud Not Dense Enough in the Viewing Direction](#161-point-cloud-not-dense-enough-in-the-viewing-direction)
    - [1.6.2 Pose Estimation and Thus Fast-LIO Odometry Estimation Too Slow](#162-pose-estimation-and-thus-fast-lio-odometry-estimation-too-slow)


---

# 1 Pointcloud and Videoframe Fusion Pipeline

This section describes the workflow used to transform the LiDAR point cloud captured by the Mid360 into a perspective video, using the recorded 360° video from the Insta360. The process involves projecting the point cloud into the camera coordinate frame and aligning it with the corresponding video frames, enabling a consistent perspective rendering of the scene.

## 1.1 Extrinsic Calibration between LiDAR and Camera

To project the LiDAR points into the camera image, a transformation matrix [R|t]L→C from the LiDAR frame to the camera frame is required, consisting of rotation and translation. This is necessary because both the Mid360 and the Insta360 have their own coordinate systems.

- The axis convention of the coordinate system of the Insta360 is not officially known and is based on assumptions that are later validated and further used.
- The axis convention of the coordinate system of the LiDAR is based on the official datasheet of the sensor. Points are stored in meters [m].
- Livox Mid-360 datasheet: https://terra-1-g.djicdn.com/851d20f7b9f64838a34cd02351370894/Livox/Livox_Mid-360_User_Manual_EN.pdf, page 12: axis orientation

### 1.1.1 Visualization

![Coordinate System Transformation](images_results/transformation_coordinate_systems.png)

Parameters measured from CAD drawings:

- a ~ 0.057200 m
- b ~ 0.060153 m (taking into account the position of the LiDAR origin, page 9: origin coordinate system)

### 1.1.2 Constructing the Transformation Matrix [R|t]L→C

With the help of this matrix, all LiDAR points can be transformed into the camera frame.

##### 1.1.2.1 Translation [t]L→C

t = [tx, ty, tz] = [-b, a, 0] = [-0.060153, 0.057200, 0]

##### 1.1.2.2 Rotation [R]L→C

R =
[
  [  0,  0,  1],
  [ -1,  0,  0],
  [  0, -1,  0]
]

##### 1.1.2.3 Final Transformation Matrix: Rotation + Translation

[R | t]L→C =
[
  [  0,  0,  1, -0.060153],
  [ -1,  0,  0,  0.057200],
  [  0, -1,  0,  0],
  [  0,  0,  0,  1]
]

## 1.2 Temporal Synchronization of LiDAR and Video Recordings

The LiDAR/IMU data and the video were not started at exactly the same time, which introduces a temporal offset between the two recordings. Although the LiDAR recordings contain absolute timestamps, the Insta360 video does not. Instead, the video only provides relative timing information based on frame order and FPS. As a result, there is no direct way to determine when one recording started relative to the other. Ideally, both recordings should share a common synchronization trigger, such as an automated simultaneous start, or an easily recognizable head movement visible in both recordings. For the recording `2026_02_28_Petzen_run2` — which was the main sequence used in this project — no such shared event was available. Because of this, the temporal offset had to be adjusted manually through **trial and error**. If the offset is incorrect, the pose estimation no longer matches the current video frame. This means the wrong transformation matrix is applied, and the point cloud is visibly projected at the wrong position in the image.

**Note: Effect of Poor Synchronization**: Each video frame is assigned an artificial **timestamp** during synchronization, based on the video FPS and the selected time offset. During pose estimation, these **frame timestamps** are matched against the corresponding **odometry/IMU timestamps**. If the synchronization is inaccurate, the video frames receive incorrect timestamps. As a consequence, the computed pose does not correspond to the actual video frame, which leads to misalignment between the projected point cloud and the image.

### 1.2.1 Required Data

- `ROS2 bag`: The **LiDAR data** must be available as `mid360_bag` in the directory `../MID360_SIM/mid360_bag` (therefore, this setup has to be executed beforehand).
- `mp4 panoramic video`: The **equirectangular video** must be placed in the `INPUT` working directory.  
  Video source: `https://tuwienacat-my.sharepoint.com/:f:/g/personal/e12322027_student_tuwien_ac_at/IgDg2203jr8HRKUekcpWbMiNAcUEqiaSRHBQPxb3RGItcoo?e=sxRTE1`

### 1.2.2 Synchronization of the Recordings

The script `sync_lidar_with_video.py` performs the temporal synchronization between the video and the LiDAR data. A defined offset is applied, and both data sources are written into a shared ROS2 bag. The video is assigned artificial timestamps while taking the selected time offset into account.

- The constant `JPEG_QUALITY` may be scaled down and should be adjusted if higher image quality is required.
- The constant `VIDEO_DELAY` defines the temporal offset used for synchronization. (is for each pair of recording different)

                +----------------------+
                |   Input ROS2 Bag     |
                | (LiDAR + IMU Daten)  |
                +----------+-----------+
                           |
                           v
                +----------------------+
                |  Bag Reader (ROS2)   |
                +----------+-----------+
                           |
                           |                +----------------------+
                           |                |      Video File      |
                           |                |   (MP4 / OpenCV)     |
                           |                +----------+-----------+
                           |                           |
                           |                           v
                           |                +----------------------+
                           |                | Frame Extraction     |
                           |                | + JPEG Encoding      |
                           |                +----------+-----------+
                           |                           |
                           |                           v
                           |                +----------------------+
                           |                | Timestamp Assignment |
                           |                | (Offset + FPS)       |
                           |                +----------+-----------+
                           |                           |
                           +-----------+---------------+
                                       |
                                       v
                          +---------------------------+
                          |   Time-Ordered Merge      |
                          | (Bag msgs + Video frames) |
                          +-------------+-------------+
                                        |
                                        v
                          +---------------------------+
                          |   Output ROS2 Bag         |
                          | mid360_with_video_bag     |
                          +---------------------------+

The generated ROS2 bag can be replayed with the following commands in order to visually verify the temporal offset:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_livox/install/setup.bash
source ~/fastlio_ws/install/setup.bash
ros2 launch fast_lio mapping.launch.py
```

```bash
source /opt/ros/humble/setup.bash
source ~/ws_livox/install/setup.bash
source ~/fastlio_ws/install/setup.bash
ros2 bag play ./OUTPUT/synced_lidar_with_video_bag
```

### 1.2.3 Results of Sync

Through iterative testing and the visual comparison of distinctive landmarks between the video and LiDAR recordings, the optimal temporal offset was determined. The video has to be started with a delay of x_offset relative to the LiDAR recording in order to ensure correct synchronization.

- 2026_02_28_Petzen_run2: x_offset = 1.85 seconds

As a result, a new bag named `synced_lidar_with_video_bag` is created in the `OUTPUT` working directory with the synced recording. The resulting ROS2 bag contains the following topics:
- /livox/imu
- /livox/lidar
- /video/image/compressed

![Synchroinisiertes ROSbag mit IMU/LIDAR/VIDEOFRAME-Topics](images_results/IMU-LIDAR-VIDEOFRAME-Topics.png)


## 1.3 Pose and Orientation Estimation 

For the transformation of points from the world frame into the camera frame, the pose of the LiDAR sensor in space is required first, so T(world → lidar) is still missing. Once this is available, the transformation T(lidar → camera) determined in Section 1 can be applied. At the moment, the pose estimation — and therefore the transformation from world to LiDAR — is computed only in real time by **Fast-LIO**. For further processing, however, it is useful to store these poses together with their timestamps in a ROS bag. This makes it possible to reuse the data later, synchronize it again if needed, and continue processing it independently of the live computation.

### Required Data / Topic Messages in the Bag

- `/video/image/compressed` – video frames ✅
- `/livox/lidar` – LiDAR point data, required for odometry ✅
- `/livox/imu` – IMU data from the LiDAR sensor, required for odometry ✅
- `/Odometry` – pose & orientation estimation ❌ currently not included in the existing recordings. It is only generated at runtime by **Fast-LIO** (`ros2 launch fast_lio mapping.launch.py`).

### Procedure

1. Start the ROS recording and record all required topics in terminal 1:
```bash
source /opt/ros/humble/setup.bash
source ~/ws_livox/install/setup.bash
source ~/fastlio_ws/install/setup.bash
ros2 bag record -o /home/jakoblesny/Documents/Bachelorarbeit/outdoar/ar-visualization-pipeline/1_Camera_Pointcloud_Alignment/Insta360_SIM/OUTPUT/total_bag -a
```

2. Start FastLio in terminal 2:
```bash
source /opt/ros/humble/setup.bash
source ~/ws_livox/install/setup.bash
source ~/fastlio_ws/install/setup.bash
ros2 launch fast_lio mapping.launch.py
```

3. Start bag of step 2 in terminal 3:
```bash
source /opt/ros/humble/setup.bash
source ~/ws_livox/install/setup.bash
source ~/fastlio_ws/install/setup.bash
ros2 bag play /home/jakoblesny/Documents/Bachelorarbeit/outdoar/ar-visualization-pipeline/1_Camera_Pointcloud_Alignment/Insta360_SIM/OUTPUT/synced_lidar_with_video_bag
```

note: check result with:
```bash
rviz2
ros2 bag play /home/jakoblesny/Dokumente/Bachelorarbeit/outdoar/ar-visualization-pipeline/1_Camera_Pointcloud_Alignment/Insta360_SIM/OUTPUT/total_bag
```

## 1.4 Transformation Fusion
Now all of this knowledge is brought together. The script `pose_transform_project_v1/v2.py` performs the point transformation from the world frame into the camera frame, projects these points into the equirectangular view of the video. 

### 1.4.1 Setup
Before the transformation chain can be applied, the complete registered point cloud is required. To obtain it, the following script must be started. It listens to the Laser_map topic and, once the previously created rosbag is played back, captures all registered points and saves them into a .las file.

- Terminal 1: start the script `./Mid360_SIM/map_saver_as_las.py`

- Terminal 2: play the bag containing the registered point cloud
  ```bash
  source /opt/ros/humble/setup.bash
  source ~/ws_livox/install/setup.bash
  source ~/fastlio_ws/install/setup.bash
  ros2 bag play /home/jakoblesny/Documents/Bachelorarbeit/outdoar/ar-visualization-pipeline/1_Camera_Pointcloud_Alignment/Insta360_SIM/OUTPUT/total_bag
  ```
- Make sure that that all paths are correctly set in `pose_transform_project.py` 

### 1.4.2 Transformation World to Lidar with previously computed Pose Estimation

As a next step, the transformation from the world frame to the LiDAR frame is determined for each video frame. Since the LiDAR sensor moves while driving, the current position and orientation must first be determined for every frame from `/video/image/compressed` using the data from `/Odometry`.

In **V1**, this was done by selecting the odometry sample whose timestamp was closest to the timestamp of the video frame:

`t_odom* = argmin |t_odom - t_frame|`

- `t_frame`: timestamp of the video frame
- `t_odom`: timestamp of an odometry sample from `/Odometry`
- `t_odom*`: odometry sample with the smallest temporal deviation
- A not entirely accurate correspondence between the video frame and the pose in the current setup

In **V2**, this was improved using interpolation and **SLERP**, which significantly reduced visible jitter. Instead of simply taking the nearest odometry sample, the position and orientation are now interpolated for each frame timestamp. This results in an effective mapping such as:

- `(Frame1, (Position1, Orientation1))`
- `(Frame2, (Position2, Orientation2))`
- `(Frame3, (Position3, Orientation3))`

More precisely: The position is interpolated component-wise over the three spatial axes `(x, y, z)`, while the orientation is interpolated using SLERP, since quaternions should not be interpolated linearly but along the unit sphere of the rotation space.

- **Frame timestamp + (odometry timestamps, odometry positions)**  
  → **1D linear interpolation**  
  → yields a suitable **position** for each frame timestamp

- **Frame timestamp + (odometry timestamps, odometry orientations)**  
  → **Spherical Linear Interpolation (SLERP)**  
  → yields a suitable **orientation** for each frame timestamp

The points stored in the `.las` file are loaded into a `cKDTree`, a data structure that allows fast spatial queries for all points within a given radius. The method get_relevant_points() returns all points within a radius around a pose. All points from the registered point cloud (`./OUTPUT/laser_map.las`) within a certain radius around this pose are then used to transformed into the LiDAR frame with the method world_to_lidar().

### 1.4.3  Transformationchain from LiDAR to Camera

This yields the following transformation chain for each frame: world → LiDAR (Section 1.4.2, method: world_to_lidar()) → camera (this subsection, Section 1.4.3, method: lidar_to_camera())
	•	world → LiDAR: dynamic, estimated per frame from pose estimation
	•	LiDAR → camera: static, transformation matrix from Section 1

### 1.4.4 Projection of the Registered Points in the Camera Frame onto the Equirectangular Video

Once the points are available in the camera-frame mapping, they can be projected onto the equirectangular video. For this, the method project_points_equirectangular() is called.

![projection](images_results/projection.png)

Referenz: https://isprs-archives.copernicus.org/articles/XLVIII-1-W4-2025/13/2025/isprs-archives-XLVIII-1-W4-2025-13-2025.pdf


## 1.5 Rendering and Perspective Video Export

### 1.5.1 First Option when using `pose_transform_project_v1.py`
Finally, the previously generated equirectangular MP4 video is imported into Insta360 Studio. There, the desired virtual camera view can be configured, including the appropriate FOV. If needed, keyframes can also be added to adjust the viewing direction or camera motion over time. The result is the perspective-view video, in which the projected point data is visible. (Thus, the virtual reframing is delegated to Insta360.)

![export_insta360_perspective](images_results/export_insta360_perspective.gif)

### 1.5.2 Second Option  when using `pose_transform_project_v2.py`
V2 directly converts the equirectangular video into a perspective-view video. For this purpose, I asked ChatGPT to generate a method that maps each pixel in the equirectangular view to its corresponding pixel in the perspective view. The yaw and pitch angles, which define where the virtual camera is looking on the 360° sphere, are derived from the orientation estimated for each frame. The stabilizer is needed to make the perspective view not jittering around. It is based on a simple exponential smoothing. reference: https://de.wikipedia.org/wiki/Exponentielle_Glättung. The main problem is that the effects of IMU drift become more pronounced over time.


## 1.6 Results of the Fusion Pipeline

### 1.6.1 Point Cloud Not Dense Enough in the Viewing Direction
The figure clearly shows that only relatively few points were captured in the viewing direction (on the left side next to the path in the image, only black areas are visible and no points can be seen, reason might be because piste was descending to the right). But sill not dense in viewing direction. One possible reason for this is the helmet-mounted placement of the Mid360. Due to the sensor’s field of view (FOV), and possibly also the LiDAR’s motion during skiing together with the resulting data acquisition speed being too low, the ground in front of the person is only captured to a limited extent or in some cases not at all. Repositioning the sensor was not considered, since this would make it too uncomfortable to wear but if then mount the lidar to the back. Another possible explanation is that laser beams are not reflected well by snow when hitting it at shallow angles.
  
![Punktwolke](images_results/pointcloud.png)
![Punktwolke Top view](images_results/map_top_view.png)
![pointcloud_sparse1](images_results/pointcloud_sparse1.png)
![FOV LIDAR](images_results/FOV-LIDAR.png)

### 1.6.2 Pose Estimation and Thus Fast-LIO Odometry Estimation Too Slow
In principle, it would of course be preferable if the pose estimation were computed or published more frequently. This would reduce the temporal deviation between the pose and the camera perspective, allowing a more suitable pose to be assigned or interpolated for each video frame. In practice, however, the odometry published by Fast-LIO is coupled to the processing rate of the sensor data, in particular the LiDAR and IMU data. As a result, there is not automatically a dedicated pose available for every video frame. Extrapolation solved the problem.


