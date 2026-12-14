
# Overview register Pointcloud – with FAST-LIO2 Pipeline 
This part of the repository converts Livox MID360 `.lrec` rawlogs into ROS2 bags and replays them as ROS topics compatible with FAST-LIO2. The registered Pointcloud can be then saved in a las file or visualized with a script that you can find in this part of the project. 

### Features 
- [create ROSbags and visualize the Pointclouds:](#step-by-step-guide-to-create-the-rosbag) `create_rosbag.py` (works with **DOCKER**)
- [create Pointclouds as las File:](#step-by-step-guide-to-create-the-pointcloud) `create_automated_pointclouds.py` 
- [visualize Pointclouds:](#step-by-step-guide-to-visualize-the-pointcloud) `visualize_las_pointclouds.py`
 
### Tech Stack

- ROS 2 Jazzy
- Ubuntu 24.04
- FAST-LIO2: https://github.com/hku-mars/FAST_LIO/tree/ROS2

### Native Ubuntu Setup
If you want to run all scripts on your OS, make sure to follow the Techstack. Step by Step Guide how to install it on your laptop can be found here: 
`./Mid360_SIM/setup_ubuntu/setup_fastLio_ubuntu_22.04.txt`. 


## Step by Step Guide to CREATE THE ROSBAG 
Ignore the Steps with Docker if you want to run the scripts and commands native on your laptop. For the native approach a full guide is at the beginning of the script `create_rosbag.py`. Make sure you install the Teckstack before running the scripts.

### Dataflow

```
    Data Preparation Pipeline                              SLAM Processing Pipeline
────────────────────────────────────────           ────────────────────────────────────────

┌───────────────────────────────────────┐          ┌───────────────────────────────────────┐
│ Livox MID360 records Raw Logs (.lrec) │ (0)      │  install libraries and dependencies   │ (1) Docker handles this in the 
│ binary file with sequential UDP data  │          └───────────────────────────────────────┘        [Step-by-Step Guide]
└───────────────────────────────────────┘                          │
                │                                                  │
                ▼                                                  │
                                                                   │   
┌───────────────────────────────────────┐                          │
│               Parser                  │                          ▼
│   Extract sensor data from raw logs   │          ┌───────────────────────────────────────┐
│    IMU measurements as objects        │ (3)      │ start FAST-LIO2 & RViz2 visualization │ (2)
│      LiDAR points as objects          │          │   (waiting for point and IMU data)    │
│       (parser_points_imu.py)          │          └───────────────────────────────────────┘
└───────────────────────────────────────┘                          │
                │                                                  │
                ▼                                                  │
┌───────────────────────────────────────┐                          │
│        ROS Message Builder            │                          │
│ Convert sensor data to ROS messages   │ (4)                      │
│     used by the SLAM pipeline         │                          │
│   (create_rosbag.py → mid360_bag)     │                          │
└───────────────────────────────────────┘                          │
                │                                                  │
                ▼                                                  │
┌───────────────────────────────────────┐                          │
│      ROS2 Bag Playback (mid360_bag)   │ (5)         ┌────────────┘
└───────────────────────────────────────┘             │
                │                                     │
                ▼                                     ▼
┌──────────────────────────────────────────────────────────────────┐
│                        ✨ Magic Happens ✨                       │ (6)
│                 FAST-LIO2 processes the data stream              │
│                   and the map appears in RViz2                   │
└──────────────────────────────────────────────────────────────────┘
```

Note: I just ported the parser (https://vapor.cg.tuwien.ac.at/index.php/apps/files/files/2553965?dir=/Lidar/2026_02_28_Petzen&editing=false&openfile=true) from C# to Python using chat gpt. The result can be seen in the `parser_points_imu.py` script. 

### Topics ROS

IMU und point data are published on the following topics. 

|  Nr  |      Topic     |             Message Typ           |    Description        |
| ---- | -------------- | --------------------------------- | --------------------  |
|  1   | `/livox/imu`   |          `sensor_msgs/Imu`        | IMU measurements      |
|  2   | `/livox/lidar` | `livox_ros_driver2/msg/CustomMsg` | LiDAR scan data       |
|  3   | `/Laser_map`   |      `sensor_msgs/PointCloud2`    | Registered Pointcloud |



### 1. Prerequisites [(1) in dataflow]

- Make sure **Docker** software is installed on your system. 
- Clone the git repo and move into the git folder in the host terminal:

```bash
cd outdoar
```

### 2. Download the rawlogs & place them in the right folder [(0) in dataflow]
!!!! Important has to be done before moving on with the next steps !!!!

2.1 Download the dataset from: https://vapor.cg.tuwien.ac.at/index.php/apps/files/files/2553964?dir=/Lidar
**Basically, only the runs in the folder `2026_02_26_Petzen` are usable !!!!**

```bash
2026_02_28_Petzen/2026_02_26_Petzen_run1/rawlog.tar.xz
2026_02_28_Petzen/2026_02_26_Petzen_run2/rawlog.tar.xz
```

2.2 Place the downloaded file inside the project at:
**See the README.md file there to get the structure of the folder**

```bash
./ar-visualization-pipeline/1_Camera_Pointcloud_Alignment/Mid360_SIM/INPUT_rawlog
```

note: If you try to extract the data on windows, use 7-Zip (https://www.7-zip.org).

### 3. Build the Docker Image [(1) in dataflow]

3.1 Navigate to the project directory in the fit folder:

```bash
cd ./ar-visualization-pipeline
```

3.2 Build the Docker image:

```bash
sudo docker build -f Dockerfile -t fastlio-humble .
```

### 4. Start the Docker Container [(1) in dataflow]

4.1 To allow GUI (RViz2) applications from the container to access your display, run:

```bash
xhost +local:docker (works ubuntu, other OS might need different command) 
```

note: If you try to visualize the data on windows, use and establish Xlaunch with vcxsrv before executing the command.

4.2 Run the container with the following command (!! only works on linux!!):

```bash
sudo docker run -it \
--name fastlio \
--net=host \
--privileged \
-e DISPLAY=$DISPLAY \
-v /tmp/.X11-unix:/tmp/.X11-unix \
fastlio-humble
```

note: If you try to run the container on windows, use this äquivalent command:

```bash
docker run -it `
--name fastlio `
--network=host `
--privileged `
-e DISPLAY=host.docker.internal:0 `
-v /tmp/.X11-unix:/tmp/.X11-unix `
fastlio-humble
```


### 5. Open a Second Terminal on your host system and parse the data [(3), (4) in dataflow] 

5.1 Enter the running container fastlio:

```bash
sudo docker exec -it fastlio bash
```

5.2 You are now inside the container. Now you create the rosbag:

```bash
cd ..
cd ./1_Camera_Pointcloud_Alignment
source /opt/ros/humble/setup.bash
source ~/ws_livox/install/setup.bash
source ~/fastlio_ws/install/setup.bash
python3 "./Mid360_SIM/create_rosbag.py"
```

### 6. Run the rosbag [(5) in dataflow] & visualize with FastLio2/Rviz [(2) in dataflow] 

6.1 Start RViz & FastLio2 in one of previous created host terminals (terminal 1):

```bash
source /opt/ros/humble/setup.bash
source ~/ws_livox/install/setup.bash
source ~/fastlio_ws/install/setup.bash
ros2 launch fast_lio mapping.launch.py
```

6.2 Play the Rosbag in the second previous created host terminals (terminal 2):

```bash
ros2 bag play ./Mid360_SIM/mid360_bag --start-offset 5
```

### 7. Different Data Set
To test another data set, you have to build the docker image in step 3 again. To be able to use the same namespace, delete the image and container with the following command (in the host system terminal): 

```bash
sudo docker system prune -a
```

## Step by Step Guide to CREATE THE POINTCLOUD 
This part does not work in docker. A full guide how to run this part of the project can be found at the beginning of the script `create_automated_pointclouds.py`. Make sure you install the Teckstack before running the scripts.


## Step by Step Guide to VISUALIZE THE POINTCLOUD 
This part does not work in docker. A full guide how to run this part of the project can be found at the beginning of the script `visualize_las_pointclouds.py`. Make sure you install the Teckstack before running the scripts.


## Results of recorded Lidar Data Skiing

- For some runs I recorded the registration of the ski slope and uploaded the videos to this playlist for viewing: https://www.youtube.com/playlist?list=PL-_rg1Zf8RTvTL_TlDKBBDmJKHu3kwMBk
- Raw Data can be found here: https://vapor.cg.tuwien.ac.at/index.php/apps/files/files/2556745?dir=/Lidar
- 2026_02_26_Petzen_run2 has a working set (video + lidar) ✅


    ### Result Analysis Petzen

    * Test data **2026_02_28_Petzen_run1** lead to a huge drift. Something might went wrong while recording (Link to Recording: https://youtu.be/LR5QtLZJLMg, IMU drift becomes visible in minute 2:05).

        ![2026_02_28_Petzen_run1](images_results/2026_02_28_Petzen_run1.png)

    * Test data **2026_02_28_Petzen_run2** lead to a good registered point cloud. Startpoint ~ Endpoint. However, you can see that fewer points were recorded on the right side of the slope. One possible explanation is that the slope descends toward the right, which may have caused this issue (Link to Recording: https://youtu.be/4uvhl_QbATU).

        ![2026_02_28_Petzen_run2](images_results/2026_02_28_Petzen_run2.png)
    
    ### Result Analysis Reiteralm

    * Test data **2026_04_06_Reiteralm_run2** could confirm that the absence of registered points on the right side was caused by a geolocation issue specific to that piste, rather than being a general problem. In some areas, especially when skiing at higher speed, larger dark regions may be detected, but this should not pose a major problem. IMU drift, however, could not be assessed based on the map registration alone, since this run did not contain a loop, making it difficult to determine whether any drift occurred (Link to Recording: https://youtu.be/BuaTiUKoZfs).

        ![2026_04_06_Reiteralm_run2](images_results/2026_04_06_Reiteralm_run2.png)







